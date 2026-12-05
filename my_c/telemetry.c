/**
  * @file    telemetry.c
  * @brief   上位机遥测：通过 USART6 发送 $M 文本行
  *
  * 协议：$M,<id>,<ecd>,<rpm>,<current_raw>,<temp>,<err>[,诊断字段]\r\n
  *
  * 用中断发送（HAL_UART_Transmit_IT），不阻塞主循环：
  * 速度环每 5 ms 运行一次，阻塞发送会把 200 Hz 的节奏打乱，
  * 下发给 C620 的电流帧间隔不均匀，稳态转速会出现肉眼可见的抖动。
  */
#include "telemetry.h"
#include "motor_config.h"

#if TELEMETRY_ENABLE

#include <stdio.h>
#include <stdlib.h>
#include "main.h"
#include "usart.h"
#include "can_motor.h"
#include "command.h"
#include "motor_speed.h"

/* 包含最多 3 台 GM6020 的扩展诊断，仍可在 50 ms 内发送完。 */
#define TELEMETRY_BUF_SIZE   560U

static uint32_t s_last_tick = 0U;
static uint8_t s_tx_buf[TELEMETRY_BUF_SIZE];
static volatile uint8_t s_tx_busy = 0U;

/* 发送完成回调：清忙标志，允许下一帧 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6)
  {
    s_tx_busy = 0U;
  }
}

void Telemetry_Init(void)
{
  s_last_tick = HAL_GetTick();
  s_tx_busy = 0U;
}

#ifdef GM6020_AUTO_TEST
static uint8_t s_stop_reason;

int Telemetry_AutoTestFinished(void)
{
  return s_stop_reason != 0U;
}

void Telemetry_Task(void)
{
  static uint32_t start_tick;
  static uint32_t stall_tick;
  static uint8_t started;
  static uint8_t stalling;
  uint32_t now = HAL_GetTick();
  CanMotor_Measure_t measure;
  CanMotor_TxTrace_t tx;
  int target;
  int filtered;
  int current;
  unsigned int fault;
  int len;

  if ((now - s_last_tick) < 10U || MotorConfig_GetModel(5U) != MOTOR_MODEL_GM6020_CURRENT)
  {
    return;
  }
  s_last_tick = now;
  CanMotor_GetMeasure(5U, &measure);
  tx = CanMotor_GetGm6020TxTrace();
  target = (int)MotorSpeed_GetTargetRpm(5U);
  filtered = (int)MotorSpeed_GetSpeedRpm(5U);
  current = MotorSpeed_GetOutputCurrentRaw(5U);
  fault = (unsigned int)MotorSpeed_GetFault(5U);

  if (target != 0 && s_stop_reason == 0U)
  {
    if (!started)
    {
      started = 1U;
      start_tick = now;
    }
    if (fault != 0U)
    {
      s_stop_reason = 2U;
    }
    else if (!measure.online || measure.temperature >= MOTOR_TEMP_LIMIT_C)
    {
      s_stop_reason = 3U;
    }
    else if ((now - start_tick) >= 65000U)
    {
      s_stop_reason = 4U;
    }
    else if (abs(filtered) <= 5 && abs(current) >= 350 && abs(measure.given_current) <= 60)
    {
      if (!stalling)
      {
        stalling = 1U;
        stall_tick = now;
      }
      else if ((now - stall_tick) >= 80U)
      {
        s_stop_reason = 1U;
      }
    }
    else
    {
      stalling = 0U;
    }
  }
  else if (started && s_stop_reason == 0U)
  {
    s_stop_reason = 5U;
  }

  if (s_stop_reason != 0U && target != 0)
  {
    MotorSpeed_StopAll();
  }
  if (s_tx_busy != 0U)
  {
    return;
  }
  len = snprintf((char *)s_tx_buf, sizeof(s_tx_buf),
                 "$D,%lu,%d,%d,%d,%u,%d,%d,%u,%u,%u,%u,%lu,%lu,%lu,%lu,%lx,%lu,%lu\r\n",
                 (unsigned long)now, target, filtered, (int)measure.speed_rpm,
                 (unsigned int)measure.ecd, current, (int)measure.given_current,
                 (unsigned int)measure.temperature, (unsigned int)measure.online, fault,
                 (unsigned int)s_stop_reason, (unsigned long)tx.ok, (unsigned long)tx.failed,
                 (unsigned long)tx.unobserved, (unsigned long)CanMotor_GetGm6020TxRejects(),
                 (unsigned long)tx.error_status, (unsigned long)tx.arbitration_lost,
                 (unsigned long)tx.transmit_errors);
  if (len > 0 && (size_t)len < sizeof(s_tx_buf))
  {
    s_tx_busy = 1U;
    if (HAL_UART_Transmit_IT(&huart6, s_tx_buf, (uint16_t)len) != HAL_OK)
    {
      s_tx_busy = 0U;
    }
  }
}
#else
void Telemetry_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t stop_tick;
  CommandStopReason_t stop_reason;
  uint16_t len = 0U;
  uint8_t id;

  if ((now - s_last_tick) < TELEMETRY_PERIOD_MS)
  {
    return;
  }

  /* 上一帧还没发完就跳过本周期，绝不阻塞主循环 */
  if (s_tx_busy != 0U)
  {
    return;
  }
  s_last_tick = now;
  stop_reason = Command_GetLastStop(&stop_tick);

  for (id = 1U; id <= MOTOR_MAX_COUNT; id++)
  {
    CanMotor_Measure_t measure;
    MotorModel_t model = MotorConfig_GetModel(id);
    uint16_t row_end;
    int written;

    /* 只上报已分配型号的 ID */
    if (model == MOTOR_MODEL_NONE)
    {
      continue;
    }
    /* GM6020 离线时也保留诊断，反馈为最后收到的值。 */
    if ((CanMotor_GetMeasure(id, &measure) == 0U) ||
        ((measure.online == 0U) && (model != MOTOR_MODEL_GM6020_CURRENT)))
    {
      continue;
    }

    written = snprintf((char *)s_tx_buf + len,
                       (size_t)(TELEMETRY_BUF_SIZE - len),
                       "$M,%u,%u,%d,%d,%u,%u",
                       (unsigned int)id,
                       (unsigned int)measure.ecd,
                       (int)measure.speed_rpm,
                       (int)measure.given_current,
                       (unsigned int)measure.temperature,
                       (unsigned int)measure.error_code);
    if ((written <= 0) || (written >= (int)(TELEMETRY_BUF_SIZE - len)))
    {
      break;
    }
    row_end = (uint16_t)(len + (uint16_t)written);

    if (model == MOTOR_MODEL_GM6020_CURRENT)
    {
      float kp;
      float ki;
      float kd;

      MotorSpeed_GetGains(id, &kp, &ki, &kd);
      written = snprintf((char *)s_tx_buf + row_end,
                         (size_t)(TELEMETRY_BUF_SIZE - row_end),
                         ",%lu,%d,%d,%u,%lu,%lu,%lu,%u,%ld,%ld,%ld,%d,%u",
                         (unsigned long)now,
                         (int)MotorSpeed_GetTargetRpm(id),
                         (int)MotorSpeed_GetOutputCurrentRaw(id),
                         (unsigned int)measure.online,
                         (unsigned long)measure.feedback_timeouts,
                         (unsigned long)CanMotor_GetGm6020TxRejects(),
                         (unsigned long)stop_tick,
                         (unsigned int)stop_reason,
                         (long)(kp * 1000.0f + 0.5f),
                         (long)(ki * 1000.0f + 0.5f),
                         (long)(kd * 1000.0f + 0.5f),
                         (int)MotorSpeed_GetSpeedRpm(id),
                         (unsigned int)MotorSpeed_GetFault(id));
      if ((written <= 0) || (written >= (int)(TELEMETRY_BUF_SIZE - row_end)))
      {
        break;
      }
      row_end = (uint16_t)(row_end + (uint16_t)written);
    }

    if ((row_end + 2U) > TELEMETRY_BUF_SIZE)
    {
      break;
    }
    s_tx_buf[row_end++] = '\r';
    s_tx_buf[row_end++] = '\n';
    len = row_end;
  }

  if (len == 0U)
  {
    return;
  }

  s_tx_busy = 1U;
  if (HAL_UART_Transmit_IT(&huart6, s_tx_buf, len) != HAL_OK)
  {
    s_tx_busy = 0U;
  }
}

#endif /* GM6020_AUTO_TEST */
#else

void Telemetry_Init(void)
{
}

void Telemetry_Task(void)
{
}

#endif /* TELEMETRY_ENABLE */
