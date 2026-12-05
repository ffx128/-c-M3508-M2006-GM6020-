/**
  * @file    can_motor.c
  * @brief   C620/C610 电调 + GM6020 电流模式 CAN1 收发驱动
  *
  * 帧分配：
  *   0x200  C620/C610 ID1~4 电流
  *   0x1FF  C620/C610 ID5~8 电流
  *   0x2FE  GM6020   ID5~7 电流（电流控制模式）
  *   0x201~0x208  C620/C610 反馈（0x200+ID）
  *   0x205~0x20B  GM6020 反馈（0x204+ID；只使用 0x209~0x20B）
  *
  * GM6020 只允许 ID5~7，避免与 C620/C610 的 0x1FF 控制帧、
  * 0x205~0x208 反馈帧冲突。
  */
#include "can_motor.h"
#include "can.h"
#include "main.h"
#include "motor_config.h"

#include <stddef.h>

#define CAN_MOTOR_CMD_ID_1_4      0x200U
#define CAN_MOTOR_CMD_ID_5_8      0x1FFU
#define CAN_GM6020_CMD_ID_5_7     0x2FEU
#define CAN_MOTOR_FEEDBACK_MIN    0x201U
#define CAN_MOTOR_FEEDBACK_MAX    0x208U
#define CAN_GM6020_FEEDBACK_MIN   0x209U
#define CAN_GM6020_FEEDBACK_MAX   0x20BU
#define CAN_GM6020_FEEDBACK_OFFSET 0x204U
#define CAN_MOTOR_ECD_MASK        0x1FFFU
#define CAN_MOTOR_ECD_HALF        4096
#define CAN_MOTOR_ECD_PER_ROUND   8192

/* 发送帧类型：决定哪些型号的 ID 填进这一帧 */
typedef enum
{
  CAN_MOTOR_FRAME_C620 = 0,
  CAN_MOTOR_FRAME_GM6020 = 1
} CanMotorFrameKind_t;

static CanMotor_Measure_t s_measure[MOTOR_MAX_COUNT];
static int16_t s_current_raw[MOTOR_MAX_COUNT];
static uint8_t s_ready = 0U;
static uint32_t s_gm6020_tx_rejects;
static uint32_t s_command_mailboxes[3];

#ifdef GM6020_AUTO_TEST
static CanMotor_TxTrace_t s_tx_trace;
static uint32_t s_tx_pending;
static uint32_t s_gm6020_pending;

static void CanMotor_CollectTxResults(void)
{
  uint32_t status = hcan1.Instance->TSR;
  uint32_t completed = status & (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2);

  for (uint32_t index = 0U; index < 3U; index++)
  {
    uint32_t mailbox = 1UL << index;
    uint32_t shift = 8U * index;
    if (!(completed & (CAN_TSR_RQCP0 << shift)))
    {
      continue;
    }
    if (s_gm6020_pending & mailbox)
    {
      if (status & (CAN_TSR_TXOK0 << shift))
      {
        s_tx_trace.ok++;
      }
      else
      {
        s_tx_trace.failed++;
        if (status & (CAN_TSR_ALST0 << shift))
        {
          s_tx_trace.arbitration_lost++;
        }
        if (status & (CAN_TSR_TERR0 << shift))
        {
          s_tx_trace.transmit_errors++;
        }
      }
      s_gm6020_pending &= ~mailbox;
    }
    s_tx_pending &= ~mailbox;
  }
  if (completed != 0U)
  {
    hcan1.Instance->TSR = completed;
  }
}

CanMotor_TxTrace_t CanMotor_GetGm6020TxTrace(void)
{
  CanMotor_CollectTxResults();
  s_tx_trace.error_status = hcan1.Instance->ESR;
  return s_tx_trace;
}
#endif
/* 上一周期是否有 ID5~8 的 C620/C610 在用；撤销后补发一帧 0x1FF 清零 */
static uint8_t s_last_need_high = 0U;
/* 上一周期是否有 GM6020 在用；撤销后补发一帧 0x2FE 清零 */
static uint8_t s_last_need_gm = 0U;

/**
  * @brief  id 转数组下标
  */
static uint8_t CanMotor_Index(uint8_t id)
{
  return (uint8_t)(id - 1U);
}

/**
  * @brief  id 是否在 1~8 范围内
  */
static uint8_t CanMotor_ValidId(uint8_t id)
{
  return (uint8_t)((id >= 1U) && (id <= MOTOR_MAX_COUNT));
}

/**
  * @brief  型号是否属于 C620/C610 系列（使用 0x200/0x1FF 电流帧）
  */
static uint8_t CanMotor_IsC620Model(MotorModel_t model)
{
  return (uint8_t)((model == MOTOR_MODEL_M3508_C620) ||
                   (model == MOTOR_MODEL_M2006_C610));
}

/**
  * @brief  型号是否属于 GM6020 电流模式（使用 0x2FE 电流帧）
  */
static uint8_t CanMotor_IsGm6020Model(MotorModel_t model)
{
  return (uint8_t)(model == MOTOR_MODEL_GM6020_CURRENT);
}

/**
  * @brief  是否有 ID5~8 的 C620/C610 已分配
  */
static uint8_t CanMotor_AnyC620HighAssigned(void)
{
  uint8_t id;

  for (id = 5U; id <= MOTOR_MAX_COUNT; id++)
  {
    if (CanMotor_IsC620Model(MotorConfig_GetModel(id)) != 0U)
    {
      return 1U;
    }
  }
  return 0U;
}

/**
  * @brief  是否有 GM6020 已分配（只可能在 ID5~7）
  */
static uint8_t CanMotor_AnyGm6020Assigned(void)
{
  uint8_t id;

  for (id = MOTOR_GM6020_ID_MIN; id <= MOTOR_GM6020_ID_MAX; id++)
  {
    if (CanMotor_IsGm6020Model(MotorConfig_GetModel(id)) != 0U)
    {
      return 1U;
    }
  }
  return 0U;
}

void CanMotor_Init(void)
{
  CAN_FilterTypeDef filter = {0};
  uint8_t i;

  s_ready = 0U;
  s_gm6020_tx_rejects = 0U;
  for (i = 0U; i < 3U; i++)
  {
    s_command_mailboxes[i] = 0U;
  }

  /* CAN arbitration loss must leave a command eligible to transmit. */
  hcan1.Init.AutoRetransmission = ENABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    return;
  }

  for (i = 0U; i < MOTOR_MAX_COUNT; i++)
  {
    s_current_raw[i] = 0;
    s_measure[i].ecd = 0U;
    s_measure[i].speed_rpm = 0;
    s_measure[i].given_current = 0;
    s_measure[i].temperature = 0U;
    s_measure[i].error_code = 0U;
    s_measure[i].last_ecd = -1;
    s_measure[i].round_cnt = 0;
    s_measure[i].total_ecd = 0;
    s_measure[i].last_update_tick = 0U;
    s_measure[i].feedback_timeouts = 0U;
    s_measure[i].online = 0U;
  }

  /* 过滤器：bank 0，32 位掩码模式，先全收，软件里再按 ID 分发 */
  filter.FilterBank = 0U;
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterIdHigh = 0x0000U;
  filter.FilterIdLow = 0x0000U;
  filter.FilterMaskIdHigh = 0x0000U;
  filter.FilterMaskIdLow = 0x0000U;
  filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  filter.FilterActivation = ENABLE;
  filter.SlaveStartFilterBank = 14U;

  if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
  {
    return;
  }
  if (HAL_CAN_Start(&hcan1) != HAL_OK)
  {
    return;
  }
  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    return;
  }

  /* 上电先补发 0x1FF / 0x2FE 清零帧，防止 MCU 复位后电机保持复位前的指令 */
  s_last_need_high = 1U;
  s_last_need_gm = 1U;
  s_ready = 1U;
}

uint8_t CanMotor_IsReady(void)
{
  return s_ready;
}

void CanMotor_SetCurrentRaw(uint8_t id, int16_t current_raw)
{
  const MotorModelParam_t *param;
  int32_t value;
  int32_t limit;

  if (!CanMotor_ValidId(id))
  {
    return;
  }

  /* 电流限幅按型号区分：C620 8192 raw=10A，C610 4000 raw=4A，
     GM6020 8000 raw≈1.46A */
  param = MotorParam_Get(id);
  if (param == NULL)
  {
    /* 未分配的 ID 必须保持 0 输出 */
    s_current_raw[CanMotor_Index(id)] = 0;
    return;
  }

  limit = (int32_t)param->max_current_raw;
  value = (int32_t)current_raw;
  if (value > limit)
  {
    value = limit;
  }
  else if (value < -limit)
  {
    value = -limit;
  }

  s_current_raw[CanMotor_Index(id)] = (int16_t)value;
}

/**
  * @brief  按型号过滤后发送一帧 4 台电机的指令
  * @param  std_id   帧 ID
  * @param  first_id 该帧第一个槽位对应的 ID（0x200 为 1，0x1FF/0x2FE 为 5）
  * @param  kind     帧类型：只填对应型号的槽位，其余槽位填 0
  */
static HAL_StatusTypeDef CanMotor_SendFrame(uint32_t std_id, uint8_t first_id,
                                            CanMotorFrameKind_t kind)
{
  CAN_TxHeaderTypeDef header;
  HAL_StatusTypeDef result;
  uint8_t data[8];
  uint32_t mailbox;
  uint8_t i;
  uint8_t id;
  uint8_t group = (kind == CAN_MOTOR_FRAME_GM6020) ? 2U : ((first_id == 1U) ? 0U : 1U);
  uint32_t previous_mailbox = s_command_mailboxes[group];
  MotorModel_t model;
  int16_t value;
  uint16_t raw;

#ifdef GM6020_AUTO_TEST
  CanMotor_CollectTxResults();
#endif
  if (previous_mailbox != 0U && HAL_CAN_IsTxMessagePending(&hcan1, previous_mailbox))
  {
    /* Abort an expired command before the next cycle can queue its replacement. */
    hcan1.Instance->TSR = (previous_mailbox == CAN_TX_MAILBOX0) ? CAN_TSR_ABRQ0 :
                          (previous_mailbox == CAN_TX_MAILBOX1) ? CAN_TSR_ABRQ1 : CAN_TSR_ABRQ2;
    return HAL_BUSY;
  }

  header.StdId = std_id;
  header.ExtId = 0U;
  header.IDE = CAN_ID_STD;
  header.RTR = CAN_RTR_DATA;
  header.DLC = 8U;
  header.TransmitGlobalTime = DISABLE;

  for (i = 0U; i < 4U; i++)
  {
    id = (uint8_t)(first_id + i);
    value = 0;

    if (id <= MOTOR_MAX_COUNT)
    {
      model = MotorConfig_GetModel(id);
      if (((kind == CAN_MOTOR_FRAME_C620) &&
           (CanMotor_IsC620Model(model) != 0U)) ||
          ((kind == CAN_MOTOR_FRAME_GM6020) &&
           (CanMotor_IsGm6020Model(model) != 0U)))
      {
        value = s_current_raw[CanMotor_Index(id)];
      }
    }

    raw = (uint16_t)value;
    data[2U * i] = (uint8_t)(raw >> 8);
    data[2U * i + 1U] = (uint8_t)(raw & 0x00FFU);
  }

  result = HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox);
  if (result == HAL_OK)
  {
    for (i = 0U; i < 3U; i++)
    {
      if (s_command_mailboxes[i] == mailbox)
      {
        s_command_mailboxes[i] = 0U;
      }
    }
    s_command_mailboxes[group] = mailbox;
  }
#ifdef GM6020_AUTO_TEST
  if (result == HAL_OK)
  {
    /* Keep a separate count if a mailbox was reused before its result was read. */
    if (s_tx_pending & mailbox)
    {
      if (s_gm6020_pending & mailbox)
      {
        s_tx_trace.unobserved++;
        s_gm6020_pending &= ~mailbox;
      }
      if (kind == CAN_MOTOR_FRAME_GM6020)
      {
        s_tx_trace.unobserved++;
      }
    }
    else if (kind == CAN_MOTOR_FRAME_GM6020)
    {
      s_gm6020_pending |= mailbox;
    }
    s_tx_pending |= mailbox;
  }
#endif
  return result;
}

void CanMotor_Send(void)
{
  uint8_t need_high;
  uint8_t need_gm;

  if (s_ready == 0U)
  {
    return;
  }

  /* ID1~4 的 C620/C610 每周期都发 */
  (void)CanMotor_SendFrame(CAN_MOTOR_CMD_ID_1_4, 1U, CAN_MOTOR_FRAME_C620);

  /* ID5~8 的 C620/C610：有分配就发，撤销后补发一帧清零 */
  need_high = CanMotor_AnyC620HighAssigned();
  if ((need_high != 0U) || (s_last_need_high != 0U))
  {
    if (CanMotor_SendFrame(CAN_MOTOR_CMD_ID_5_8, 5U, CAN_MOTOR_FRAME_C620) == HAL_OK)
    {
      s_last_need_high = need_high;
    }
  }

  /* GM6020 电流模式：ID5~7，0x2FE；撤销后补发一帧清零 */
  need_gm = CanMotor_AnyGm6020Assigned();
  if ((need_gm != 0U) || (s_last_need_gm != 0U))
  {
    if (CanMotor_SendFrame(CAN_GM6020_CMD_ID_5_7, 5U, CAN_MOTOR_FRAME_GM6020) != HAL_OK)
    {
      s_gm6020_tx_rejects++;
    }
    else
    {
      s_last_need_gm = need_gm;
    }
  }
}

uint32_t CanMotor_GetGm6020TxRejects(void)
{
  return s_gm6020_tx_rejects;
}

void CanMotor_Task(void)
{
  uint32_t primask = __get_PRIMASK();
  uint32_t now;
  uint8_t i;

  /* 时间、反馈和离线判定必须在同一个临界区，避免与 CAN 接收中断竞争。 */
  __disable_irq();
  now = HAL_GetTick();
  for (i = 0U; i < MOTOR_MAX_COUNT; i++)
  {
    if ((s_measure[i].online != 0U) &&
        ((now - s_measure[i].last_update_tick) > MOTOR_FEEDBACK_TIMEOUT_MS))
    {
      s_measure[i].online = 0U;
      s_measure[i].feedback_timeouts++;
      s_current_raw[i] = 0;
    }
  }
  __set_PRIMASK(primask);
}

uint8_t CanMotor_GetMeasure(uint8_t id, CanMotor_Measure_t *out)
{
  uint32_t primask;

  if ((out == NULL) || !CanMotor_ValidId(id))
  {
    return 0U;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  *out = s_measure[CanMotor_Index(id)];
  __set_PRIMASK(primask);

  return 1U;
}

uint8_t CanMotor_IsOnline(uint8_t id)
{
  if (!CanMotor_ValidId(id))
  {
    return 0U;
  }
  return s_measure[CanMotor_Index(id)].online;
}

/**
  * @brief  C620/C610 + GM6020 反馈帧回调
  * @note   0x201~0x208 为 C620/C610（0x200+ID），
  *         0x209~0x20B 为 GM6020 ID5~7（0x204+ID）。
  *         只在中断里做解码和状态更新，不做业务处理。
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef header;
  uint8_t data[8];
  const MotorModelParam_t *param;
  CanMotor_Measure_t *measure;
  uint16_t ecd;
  int16_t rpm;
  int16_t current;
  uint8_t id;
  int32_t delta;

  if (hcan->Instance != CAN1)
  {
    return;
  }
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK)
  {
    return;
  }
  if ((header.IDE != CAN_ID_STD) || (header.RTR != CAN_RTR_DATA) || (header.DLC != 8U))
  {
    return;
  }
  if ((header.StdId < CAN_MOTOR_FEEDBACK_MIN) ||
      (header.StdId > CAN_GM6020_FEEDBACK_MAX))
  {
    return;
  }

  if (header.StdId <= CAN_MOTOR_FEEDBACK_MAX)
  {
    /* 0x201~0x208：C620/C610，ID = 1~8 */
    id = (uint8_t)(header.StdId - CAN_MOTOR_CMD_ID_1_4);
    if (CanMotor_IsC620Model(MotorConfig_GetModel(id)) == 0U)
    {
      return; /* 该 ID 配的不是 C620/C610，丢弃 */
    }
  }
  else
  {
    /* 0x209~0x20B：GM6020 电流模式，ID = 5~7 */
    id = (uint8_t)(header.StdId - CAN_GM6020_FEEDBACK_OFFSET);
    if (CanMotor_IsGm6020Model(MotorConfig_GetModel(id)) == 0U)
    {
      return; /* 该 ID 配的不是 GM6020，丢弃 */
    }
  }

  param = MotorParam_Get(id);
  if (param == NULL)
  {
    return;
  }
  measure = &s_measure[CanMotor_Index(id)];

  ecd = (uint16_t)((((uint16_t)data[0] << 8) | (uint16_t)data[1]) & CAN_MOTOR_ECD_MASK);
  rpm = (int16_t)(((uint16_t)data[2] << 8) | (uint16_t)data[3]);
  current = (int16_t)(((uint16_t)data[4] << 8) | (uint16_t)data[5]);

  measure->ecd = ecd;
  measure->speed_rpm = rpm;
  measure->given_current = current;
  /* C620 与 GM6020 的 DATA[6] 是温度；C610 该字节为空，固定记 0 */
  measure->temperature = (param->has_temperature != 0U) ? data[6] : 0U;
  /* C620/C610 的 DATA[7] 是错误码；GM6020 为 Null，固定记 0 */
  measure->error_code = (param->has_error_code != 0U) ? data[7] : 0U;

  if (measure->last_ecd < 0)
  {
    measure->round_cnt = 0;
    measure->total_ecd = (int32_t)ecd;
  }
  else
  {
    delta = (int32_t)ecd - (int32_t)measure->last_ecd;
    if (delta > CAN_MOTOR_ECD_HALF)
    {
      measure->round_cnt--;
    }
    else if (delta < -CAN_MOTOR_ECD_HALF)
    {
      measure->round_cnt++;
    }
    measure->total_ecd = measure->round_cnt * CAN_MOTOR_ECD_PER_ROUND + (int32_t)ecd;
  }

  measure->last_ecd = (int16_t)ecd;
  measure->last_update_tick = HAL_GetTick();
  measure->online = 1U;
}
