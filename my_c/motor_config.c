/**
  * @file    motor_config.c
  * @brief   电机型号参数表 + 每个 ID 的型号分配
  *
  * 型号参数来源：
  *   M3508 + C620：19:1，空载 9400 rpm，16384 = 20 A，额定 10 A；
  *   M2006 + C610：36:1，空载 500 rpm 输出 (转子 18000 rpm)，10000 = 10 A，
  *                 额定输入 3 A，这里先按 4 A 转矩电流限幅；
  *   GM6020（电流模式）：直驱 1:1，空载 320 rpm，16384 = 3 A，
  *                 额定 1.62 A，这里先按 8000 raw ≈1.46 A 限幅。
  *
  * GM6020 只允许使用 ID5~7，由 MotorConfig_SetModel() 强制校验。
  * 开机全部 ID 未分配，由上位机 $CFG 下发映射；映射只存 RAM，掉电丢失。
  */
#include "motor_config.h"

#include <stddef.h>

static const MotorModelParam_t s_model_param[MOTOR_MODEL_COUNT] =
{
  /* NONE：不参与控制，字段全 0 */
  { 0.0f, 0.0f, 0, 0.0f, 0.0f, 0.0f, 0U, 0U, 0.0f, 0.0f },
  /* 最后两列分别是加速率和减速率，单位为转子 rpm/s。 */
  /* M3508 + C620：8192 raw = 10 A */
  { 19.0f, 9000.0f, 8192, 2.5f, 3.0f, 0.0f, 1U, 1U, 1600.0f, 1200.0f },
  /* M2006 + C610：4000 raw = 4 A */
  { 36.0f, 15000.0f, 4000, 1.5f, 2.0f, 0.0f, 0U, 1U, 1600.0f, 1200.0f },
  /* GM6020 电流模式：1:1，300 rpm，8000 raw ≈1.46 A */
  { 1.0f, 300.0f, 8000, 8.0f, 2.0f, 0.0f, 1U, 0U, 160.0f, 120.0f },
};

/* 下标 = 电调 ID - 1 */
static MotorModel_t s_model[MOTOR_MAX_COUNT];

void MotorConfig_Init(void)
{
  uint8_t i;

  for (i = 0U; i < MOTOR_MAX_COUNT; i++)
  {
    s_model[i] = MOTOR_MODEL_NONE;
  }
}

uint8_t MotorConfig_SetModel(uint8_t id, MotorModel_t model)
{
  if ((id < 1U) || (id > MOTOR_MAX_COUNT) ||
      ((uint8_t)model >= (uint8_t)MOTOR_MODEL_COUNT))
  {
    return 0U;
  }

  /* GM6020 只允许 ID5~7：0x1FF 与 C620/C610 ID5~8 控制帧冲突，
     0x205~0x208 与它们的反馈帧冲突 */
  if ((model == MOTOR_MODEL_GM6020_CURRENT) &&
      ((id < MOTOR_GM6020_ID_MIN) || (id > MOTOR_GM6020_ID_MAX)))
  {
    return 0U;
  }

  s_model[id - 1U] = model;
  return 1U;
}

MotorModel_t MotorConfig_GetModel(uint8_t id)
{
  if ((id < 1U) || (id > MOTOR_MAX_COUNT))
  {
    return MOTOR_MODEL_NONE;
  }
  return s_model[id - 1U];
}

const MotorModelParam_t *MotorConfig_GetModelParam(MotorModel_t model)
{
  if ((model == MOTOR_MODEL_NONE) ||
      ((uint8_t)model >= (uint8_t)MOTOR_MODEL_COUNT))
  {
    return NULL;
  }
  return &s_model_param[(uint8_t)model];
}

const MotorModelParam_t *MotorParam_Get(uint8_t id)
{
  if ((id < 1U) || (id > MOTOR_MAX_COUNT))
  {
    return NULL;
  }
  return MotorConfig_GetModelParam(s_model[id - 1U]);
}
