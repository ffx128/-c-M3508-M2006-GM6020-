/**
  * @file    motor_speed.c
  * @brief   速度闭环：目标转速 -> PID -> 电流指令
  *          M3508+C620 / M2006+C610 / GM6020（电流模式）
  */
#include "motor_speed.h"
#include "can_motor.h"
#include "motor_config.h"
#include "main.h"

#include <stddef.h>

#define GM6020_ENCODER_COUNTS          8192
#define GM6020_CURRENT_SLEW_RAW_PER_S  8000.0f
#define GM6020_CURRENT_SIGN_MIN_RAW    250
#define GM6020_CURRENT_SIGN_TIMEOUT_S  0.040f
#define GM6020_OVERSPEED_MARGIN_RPM    60.0f
#define GM6020_OVERSPEED_LIMIT_RPM     330.0f
#define GM6020_OVERSPEED_RELEASE_RPM_S 150.0f

typedef struct
{
  float kp;
  float ki;
  float kd;
  float target_rpm;
  float ramp_rpm;
  float measured_rpm;
  float prev_measured_rpm;
  float integral;
  float output_raw;
  int16_t applied_raw;
  int8_t direction;
  uint8_t enabled;
  int16_t last_speed_ecd;
  uint32_t last_speed_tick;
  float encoder_rpm;
  float speed_limit_rpm;
  float current_mismatch_s;
  uint8_t fault_latched;
  MotorSpeedFault_t fault;
} SpeedLoop_t;

static SpeedLoop_t s_loop[MOTOR_MAX_COUNT];
static uint32_t s_last_tick = 0U;

static float MotorSpeed_Clamp(float value, float min_value, float max_value)
{
  if (value > max_value)
  {
    return max_value;
  }
  if (value < min_value)
  {
    return min_value;
  }
  return value;
}

static float MotorSpeed_Ramp(float reference, float target,
                             const MotorModelParam_t *param, float dt)
{
  float reference_abs = (reference < 0.0f) ? -reference : reference;
  float target_abs;
  float step;

  /* 换向时先沿减速斜坡到零，下一周期才能反向加速。 */
  if (((reference > 0.0f) && (target < 0.0f)) ||
      ((reference < 0.0f) && (target > 0.0f)))
  {
    target = 0.0f;
  }
  target_abs = (target < 0.0f) ? -target : target;
  step = ((target_abs > reference_abs) ? param->accel_rpm_per_s : param->decel_rpm_per_s) * dt;
  return MotorSpeed_Clamp(target, reference - step, reference + step);
}

static uint8_t MotorSpeed_ValidId(uint8_t id)
{
  return (uint8_t)((id >= 1U) && (id <= MOTOR_MAX_COUNT));
}

static SpeedLoop_t *MotorSpeed_GetLoop(uint8_t id)
{
  return &s_loop[id - 1U];
}

static float MotorSpeed_Gm6020EncoderRpm(SpeedLoop_t *loop,
                                        const CanMotor_Measure_t *measure)
{
  uint32_t elapsed = measure->last_update_tick - loop->last_speed_tick;
  int32_t delta;

  if (measure->online == 0U)
  {
    loop->last_speed_ecd = -1;
    loop->encoder_rpm = 0.0f;
    return 0.0f;
  }
  if (loop->last_speed_ecd < 0 || elapsed > MOTOR_FEEDBACK_TIMEOUT_MS)
  {
    loop->encoder_rpm = 0.0f;
  }
  else if (elapsed != 0U)
  {
    delta = (int32_t)measure->ecd - loop->last_speed_ecd;
    delta = (delta + GM6020_ENCODER_COUNTS * 3 / 2) % GM6020_ENCODER_COUNTS
          - GM6020_ENCODER_COUNTS / 2;
    loop->encoder_rpm = (float)delta * (60000.0f / GM6020_ENCODER_COUNTS) / (float)elapsed;
  }
  if (loop->last_speed_ecd < 0 || elapsed != 0U)
  {
    loop->last_speed_ecd = (int16_t)measure->ecd;
    loop->last_speed_tick = measure->last_update_tick;
  }
  return loop->encoder_rpm;
}

static MotorSpeedFault_t MotorSpeed_CheckGm6020(SpeedLoop_t *loop,
                                                int16_t current, float dt)
{
  float target_abs = (loop->target_rpm < 0.0f) ? -loop->target_rpm : loop->target_rpm;
  float reference_abs = (loop->ramp_rpm < 0.0f) ? -loop->ramp_rpm : loop->ramp_rpm;
  float measured_abs = (loop->measured_rpm < 0.0f) ? -loop->measured_rpm : loop->measured_rpm;
  float limit_min = ((target_abs > reference_abs) ? target_abs : reference_abs)
                    + GM6020_OVERSPEED_MARGIN_RPM;

  /* 降速或换向时，允许原有转速随斜坡和机械惯量逐步下降。 */
  loop->speed_limit_rpm -= GM6020_OVERSPEED_RELEASE_RPM_S * dt;
  if (loop->speed_limit_rpm < limit_min)
  {
    loop->speed_limit_rpm = limit_min;
  }
  if (measured_abs > GM6020_OVERSPEED_LIMIT_RPM || measured_abs > loop->speed_limit_rpm)
  {
    return MOTOR_SPEED_FAULT_OVERSPEED;
  }

  if (((loop->applied_raw >= GM6020_CURRENT_SIGN_MIN_RAW) &&
       (current <= -GM6020_CURRENT_SIGN_MIN_RAW)) ||
      ((loop->applied_raw <= -GM6020_CURRENT_SIGN_MIN_RAW) &&
       (current >= GM6020_CURRENT_SIGN_MIN_RAW)))
  {
    loop->current_mismatch_s += dt;
    if (loop->current_mismatch_s >= GM6020_CURRENT_SIGN_TIMEOUT_S)
    {
      return MOTOR_SPEED_FAULT_CURRENT_DIRECTION;
    }
  }
  else
  {
    loop->current_mismatch_s = 0.0f;
  }
  return MOTOR_SPEED_FAULT_NONE;
}

void MotorSpeed_Init(void)
{
  uint8_t i;

  MotorConfig_Init(); /* 开机全部 ID 未分配，等待上位机 $CFG */
  CanMotor_Init();

  for (i = 0U; i < MOTOR_MAX_COUNT; i++)
  {
    s_loop[i].kp = 0.0f;
    s_loop[i].ki = 0.0f;
    s_loop[i].kd = 0.0f;
    s_loop[i].target_rpm = 0.0f;
    s_loop[i].ramp_rpm = 0.0f;
    s_loop[i].measured_rpm = 0.0f;
    s_loop[i].prev_measured_rpm = 0.0f;
    s_loop[i].integral = 0.0f;
    s_loop[i].output_raw = 0.0f;
    s_loop[i].applied_raw = 0;
    s_loop[i].direction = 1;
    s_loop[i].enabled = 0U;
    s_loop[i].last_speed_ecd = -1;
    s_loop[i].last_speed_tick = 0U;
    s_loop[i].encoder_rpm = 0.0f;
    s_loop[i].speed_limit_rpm = 0.0f;
    s_loop[i].current_mismatch_s = 0.0f;
    s_loop[i].fault_latched = 0U;
    s_loop[i].fault = MOTOR_SPEED_FAULT_NONE;
    CanMotor_SetCurrentRaw((uint8_t)(i + 1U), 0);
  }

  s_last_tick = HAL_GetTick();
  CanMotor_Send();
}

void MotorSpeed_ResetId(uint8_t id)
{
  SpeedLoop_t *loop;
  const MotorModelParam_t *param;

  if (!MotorSpeed_ValidId(id))
  {
    return;
  }

  loop = MotorSpeed_GetLoop(id);
  param = MotorParam_Get(id);

  /* 换型号后按新型号恢复默认增益；未分配则全部清零 */
  loop->kp = (param != NULL) ? param->kp : 0.0f;
  loop->ki = (param != NULL) ? param->ki : 0.0f;
  loop->kd = (param != NULL) ? param->kd : 0.0f;
  loop->target_rpm = 0.0f;
  loop->ramp_rpm = 0.0f;
  loop->measured_rpm = 0.0f;
  loop->prev_measured_rpm = 0.0f;
  loop->integral = 0.0f;
  loop->output_raw = 0.0f;
  loop->applied_raw = 0;
  loop->direction = 1;
  loop->enabled = 0U;
  loop->last_speed_ecd = -1;
  loop->last_speed_tick = 0U;
  loop->encoder_rpm = 0.0f;
  loop->speed_limit_rpm = 0.0f;
  loop->current_mismatch_s = 0.0f;
  loop->fault_latched = 0U;
  loop->fault = MOTOR_SPEED_FAULT_NONE;

  /* 立即清零并发送，避免换型号后残留上一帧电流 */
  CanMotor_SetCurrentRaw(id, 0);
  CanMotor_Send();
}

void MotorSpeed_SetTargetRpm(uint8_t id, float target_rpm)
{
  SpeedLoop_t *loop;
  CanMotor_Measure_t measure;
  const MotorModelParam_t *param;

  if (!MotorSpeed_ValidId(id))
  {
    return;
  }

  param = MotorParam_Get(id);
  if (param == NULL)
  {
    return;
  }

  loop = MotorSpeed_GetLoop(id);
  if (loop->fault_latched != 0U)
  {
    return;
  }
  target_rpm = MotorSpeed_Clamp(target_rpm,
                                -param->max_rotor_rpm,
                                param->max_rotor_rpm);

  if (loop->enabled == 0U)
  {
    if (CanMotor_GetMeasure(id, &measure) != 0U)
    {
      loop->measured_rpm = (MotorConfig_GetModel(id) == MOTOR_MODEL_GM6020_CURRENT)
                           ? MotorSpeed_Gm6020EncoderRpm(loop, &measure)
                           : (float)measure.speed_rpm;
    }
    else
    {
      loop->measured_rpm = 0.0f;
    }
    loop->ramp_rpm = loop->measured_rpm;
    loop->prev_measured_rpm = loop->measured_rpm;
    loop->integral = 0.0f;
    loop->output_raw = 0.0f;
    loop->applied_raw = 0;
    loop->speed_limit_rpm = ((loop->measured_rpm < 0.0f) ? -loop->measured_rpm
                                                          : loop->measured_rpm)
                          + GM6020_OVERSPEED_MARGIN_RPM;
    loop->current_mismatch_s = 0.0f;
    loop->fault = MOTOR_SPEED_FAULT_NONE;
    loop->enabled = 1U;
  }

  loop->target_rpm = target_rpm;
}

void MotorSpeed_SetTargetOutputRpm(uint8_t id, float output_rpm)
{
  const MotorModelParam_t *param;
  float max_output_rpm;

  if (!MotorSpeed_ValidId(id))
  {
    return;
  }

  param = MotorParam_Get(id);
  if (param == NULL)
  {
    return;
  }

  max_output_rpm = param->max_rotor_rpm / param->gear_ratio;
  output_rpm = MotorSpeed_Clamp(output_rpm, -max_output_rpm, max_output_rpm);
  MotorSpeed_SetTargetRpm(id, output_rpm * param->gear_ratio);
}

void MotorSpeed_StopAll(void)
{
  uint8_t i;

  for (i = 0U; i < MOTOR_MAX_COUNT; i++)
  {
    s_loop[i].enabled = 0U;
    s_loop[i].target_rpm = 0.0f;
    s_loop[i].ramp_rpm = 0.0f;
    s_loop[i].integral = 0.0f;
    s_loop[i].output_raw = 0.0f;
    s_loop[i].applied_raw = 0;
    CanMotor_SetCurrentRaw((uint8_t)(i + 1U), 0);
  }

  CanMotor_Send();
}

void MotorSpeed_AcknowledgeFaults(void)
{
  uint8_t i;

  for (i = 0U; i < MOTOR_MAX_COUNT; i++)
  {
    s_loop[i].fault_latched = 0U;
  }
}

MotorSpeedFault_t MotorSpeed_GetFault(uint8_t id)
{
  return MotorSpeed_ValidId(id) ? MotorSpeed_GetLoop(id)->fault : MOTOR_SPEED_FAULT_NONE;
}

void MotorSpeed_SetGains(uint8_t id, float kp, float ki, float kd)
{
  SpeedLoop_t *loop;

  if ((!MotorSpeed_ValidId(id)) || (MotorParam_Get(id) == NULL))
  {
    return;
  }

  if (kp < 0.0f)
  {
    kp = 0.0f;
  }
  else if (kp > SPEED_PID_KP_MAX)
  {
    kp = SPEED_PID_KP_MAX;
  }

  if (ki < 0.0f)
  {
    ki = 0.0f;
  }
  else if (ki > SPEED_PID_KI_MAX)
  {
    ki = SPEED_PID_KI_MAX;
  }

  if (kd < 0.0f)
  {
    kd = 0.0f;
  }
  else if (kd > SPEED_PID_KD_MAX)
  {
    kd = SPEED_PID_KD_MAX;
  }

  loop = MotorSpeed_GetLoop(id);
  loop->kp = kp;
  loop->ki = ki;
  loop->kd = kd;
  loop->integral = 0.0f; /* 改参数时清积分，避免旧积分造成冲击 */
}

void MotorSpeed_GetGains(uint8_t id, float *kp, float *ki, float *kd)
{
  const SpeedLoop_t *loop = MotorSpeed_ValidId(id) ? MotorSpeed_GetLoop(id) : NULL;

  *kp = (loop != NULL) ? loop->kp : 0.0f;
  *ki = (loop != NULL) ? loop->ki : 0.0f;
  *kd = (loop != NULL) ? loop->kd : 0.0f;
}

void MotorSpeed_SetDirection(uint8_t id, int8_t direction)
{
  if ((!MotorSpeed_ValidId(id)) || (MotorParam_Get(id) == NULL))
  {
    return;
  }
  MotorSpeed_GetLoop(id)->direction = (direction < 0) ? (int8_t)-1 : (int8_t)1;
}

float MotorSpeed_GetTargetRpm(uint8_t id)
{
  if (!MotorSpeed_ValidId(id))
  {
    return 0.0f;
  }
  return MotorSpeed_GetLoop(id)->target_rpm;
}

float MotorSpeed_GetSpeedRpm(uint8_t id)
{
  if (!MotorSpeed_ValidId(id))
  {
    return 0.0f;
  }
  return MotorSpeed_GetLoop(id)->measured_rpm;
}

float MotorSpeed_GetTargetOutputRpm(uint8_t id)
{
  const MotorModelParam_t *param = MotorParam_Get(id);

  if (param == NULL)
  {
    return 0.0f;
  }
  return MotorSpeed_GetLoop(id)->target_rpm / param->gear_ratio;
}

float MotorSpeed_GetOutputRpm(uint8_t id)
{
  const MotorModelParam_t *param = MotorParam_Get(id);

  if (param == NULL)
  {
    return 0.0f;
  }
  return MotorSpeed_GetLoop(id)->measured_rpm / param->gear_ratio;
}

int16_t MotorSpeed_GetOutputCurrentRaw(uint8_t id)
{
  if (!MotorSpeed_ValidId(id))
  {
    return 0;
  }
  return MotorSpeed_GetLoop(id)->applied_raw;
}

uint8_t MotorSpeed_IsOnline(uint8_t id)
{
  return CanMotor_IsOnline(id);
}

void MotorSpeed_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed = now - s_last_tick;
  float dt;
  uint8_t id;

  if (elapsed < SPEED_LOOP_PERIOD_MS)
  {
    return;
  }

  s_last_tick = now;
  dt = (float)elapsed / 1000.0f;
  if (dt > 0.1f)
  {
    dt = 0.1f;
  }

  CanMotor_Task();

  for (id = 1U; id <= MOTOR_MAX_COUNT; id++)
  {
    SpeedLoop_t *loop = MotorSpeed_GetLoop(id);
    const MotorModelParam_t *param = MotorParam_Get(id);
    uint8_t gm6020 = (MotorConfig_GetModel(id) == MOTOR_MODEL_GM6020_CURRENT);
    CanMotor_Measure_t measure;
    float measured;
    float error;
    float integral_new;
    float integral_limit;
    float derivative;
    float output;
    float step;
    float max_raw;
    float output_min;
    float output_max;

    if ((param == NULL) || (CanMotor_GetMeasure(id, &measure) == 0U))
    {
      CanMotor_SetCurrentRaw(id, 0);
      continue;
    }

    max_raw = (float)param->max_current_raw;

    measured = gm6020 ? MotorSpeed_Gm6020EncoderRpm(loop, &measure) : (float)measure.speed_rpm;

    if (loop->enabled == 0U)
    {
      loop->measured_rpm = measured;
      loop->ramp_rpm = measured;
      loop->prev_measured_rpm = measured;
      loop->integral = 0.0f;
      loop->output_raw = 0.0f;
      loop->applied_raw = 0;
      CanMotor_SetCurrentRaw(id, 0);
      continue;
    }

    loop->measured_rpm += SPEED_FILTER_ALPHA * (measured - loop->measured_rpm);

    /* 反馈丢失、CAN 未启动、错误码、过温：立即清零电流
     * C610 没有温度反馈、GM6020 没有错误码，对应判断按型号跳过 */
    if ((loop->fault_latched != 0U) || (CanMotor_IsReady() == 0U) ||
        (measure.online == 0U) ||
        ((param->has_error_code != 0U) && (measure.error_code != 0U)) ||
        ((param->has_temperature != 0U) &&
         (measure.temperature >= MOTOR_TEMP_LIMIT_C)))
    {
      loop->integral = 0.0f;
      loop->output_raw = 0.0f;
      loop->applied_raw = 0;
      loop->current_mismatch_s = 0.0f;
      loop->ramp_rpm = loop->measured_rpm;
      loop->prev_measured_rpm = loop->measured_rpm;
      CanMotor_SetCurrentRaw(id, 0);
      continue;
    }

    if (gm6020)
    {
      MotorSpeedFault_t fault = MotorSpeed_CheckGm6020(loop, measure.given_current, dt);
      if (fault != MOTOR_SPEED_FAULT_NONE)
      {
        loop->fault = fault;
        loop->fault_latched = 1U;
        loop->output_raw = 0.0f;
        loop->applied_raw = 0;
        CanMotor_SetCurrentRaw(id, 0);
        continue;
      }
    }

    loop->ramp_rpm = MotorSpeed_Ramp(loop->ramp_rpm, loop->target_rpm, param, dt);

    error = loop->ramp_rpm - loop->measured_rpm;

    integral_new = loop->integral + error * dt;
    if (loop->ki > 0.0001f)
    {
      integral_limit = max_raw / loop->ki;
      integral_new = MotorSpeed_Clamp(integral_new, -integral_limit, integral_limit);
    }
    else
    {
      integral_new = 0.0f;
    }

    /* 微分作用在测量值上，避免目标突变时的微分冲击 */
    derivative = -(loop->measured_rpm - loop->prev_measured_rpm) / dt;

    output = loop->kp * error
           + loop->ki * integral_new
           + loop->kd * derivative;

    output_min = -max_raw;
    output_max = max_raw;
    if (gm6020)
    {
      step = GM6020_CURRENT_SLEW_RAW_PER_S * dt;
      output_min = MotorSpeed_Clamp(loop->output_raw - step, -max_raw, max_raw);
      output_max = MotorSpeed_Clamp(loop->output_raw + step, -max_raw, max_raw);
    }

    /* 抗积分饱和：输出已经饱和且误差继续增大时，不更新积分 */
    if (((output > output_max) && (error > 0.0f)) ||
        ((output < output_min) && (error < 0.0f)))
    {
      output = loop->kp * error
             + loop->ki * loop->integral
             + loop->kd * derivative;
    }
    else
    {
      loop->integral = integral_new;
    }

    output = MotorSpeed_Clamp(output, output_min, output_max);

    loop->prev_measured_rpm = loop->measured_rpm;
    loop->output_raw = output;
    loop->applied_raw = (int16_t)(output * (float)loop->direction);

    CanMotor_SetCurrentRaw(id, loop->applied_raw);
  }

  CanMotor_Send();
}
