/**
  * @file    command.c
  * @brief   USART6 上位机命令接收与解析
  *
  * 硬件：C 板 3-pin UART 口（外壳丝印 UART1），实际接 STM32 的 USART6：
  *       PG14 = USART6_TX，PG9 = USART6_RX，115200 8N1；
  *       3-pin 线序：pin1 = GND，pin2 = TXD，pin3 = RXD。
  *
  * 命令（开机全部 ID 未分配，先发 $CFG 建立映射，再发 $S/$P）：
  *   $CFG,<id>,<model>   型号：0=未使用，1=M3508+C620，2=M2006+C610，
  *                       3=GM6020 电流模式（仅 ID5~7）
  *   $S,<id>,<output_rpm>\r\n   目标为输出轴转速（固件按各电机减速比换算到转子）
  *   $P,<id>,<kp_x1000>,<ki_x1000>,<kd_x1000>\r\n
  *   $STOP\r\n
  *
  * 注意：USART6 的 NVIC 和 IRQHandler 由 CubeMX 生成
  * （stm32f4xx_it.c 中的 USART6_IRQHandler），本文件只处理 HAL 回调。
  */
#include "command.h"
#include "motor_speed.h"
#include "motor_config.h"
#include "usart.h"
#include "main.h"
#include "telemetry.h"

#include <stdio.h>
#include <string.h>

#define CMD_RX_BUF_SIZE   128U
#define CMD_LINE_SIZE     64U

static uint8_t s_rx_byte;
static volatile uint8_t s_rx_buf[CMD_RX_BUF_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;

static uint8_t s_armed = 0U;
static uint32_t s_last_command_tick = 0U;
static uint32_t s_last_stop_tick;
static CommandStopReason_t s_last_stop_reason;

static void Command_Stop(CommandStopReason_t reason)
{
  s_armed = 0U;
  s_last_stop_tick = HAL_GetTick();
  s_last_stop_reason = reason;
  MotorSpeed_StopAll();
}

CommandStopReason_t Command_GetLastStop(uint32_t *tick)
{
  *tick = s_last_stop_tick;
  return s_last_stop_reason;
}

/**
  * @brief  解析一行完整命令
  */
static void Command_Parse(char *line)
{
  unsigned int id;
  unsigned int model;
  int rpm;
  int kp_milli;
  int ki_milli;
  int kd_milli;

  if (strcmp(line, "$STOP") == 0)
  {
    Command_Stop(COMMAND_STOP_REQUESTED);
    MotorSpeed_AcknowledgeFaults();
    return;
  }

  /* 型号分配：$CFG,<id>,<model>
     model 0=未使用 1=3508 2=2006 3=GM6020 电流模式（仅 ID5~7） */
  if (sscanf(line, "$CFG,%u,%u", &id, &model) == 2)
  {
#ifdef GM6020_AUTO_TEST
    if (id != 5U || model != MOTOR_MODEL_GM6020_CURRENT)
    {
      return;
    }
#endif
    if ((id >= 1U) && (id <= MOTOR_MAX_COUNT) &&
        (model < (unsigned int)MOTOR_MODEL_COUNT))
    {
      if (MotorConfig_SetModel((uint8_t)id, (MotorModel_t)model) != 0U)
      {
        MotorSpeed_ResetId((uint8_t)id);
      }
    }
    return;
  }

  /* 用整数解析，避免 newlib-nano 的浮点 scanf 支持问题 */
  if (sscanf(line, "$S,%u,%d", &id, &rpm) == 2)
  {
#ifdef GM6020_AUTO_TEST
    if (id != 5U || (rpm != 0 && (rpm != 100 || Telemetry_AutoTestFinished())))
    {
      return;
    }
#endif
    if ((id >= 1U) && (id <= MOTOR_MAX_COUNT) &&
        (MotorParam_Get((uint8_t)id) != NULL))
    {
      MotorSpeed_SetTargetOutputRpm((uint8_t)id, (float)rpm);
      s_last_command_tick = HAL_GetTick();
      s_armed = 1U;
    }
    return;
  }

  /* PID：$P,<id>,<kp*1000>,<ki*1000>,<kd*1000> */
  if (sscanf(line, "$P,%u,%d,%d,%d",
             &id, &kp_milli, &ki_milli, &kd_milli) == 4)
  {
    if ((id >= 1U) && (id <= MOTOR_MAX_COUNT) &&
        (MotorParam_Get((uint8_t)id) != NULL))
    {
      MotorSpeed_SetGains((uint8_t)id,
                          (float)kp_milli / 1000.0f,
                          (float)ki_milli / 1000.0f,
                          (float)kd_milli / 1000.0f);
    }
  }
}

void Command_Init(void)
{
  s_armed = 0U;
  s_last_command_tick = HAL_GetTick();
  s_last_stop_tick = 0U;
  s_last_stop_reason = COMMAND_STOP_NONE;

  /* USART6 的 NVIC 已在 MX_USART6_UART_Init() 的 MspInit 中使能，
     这里只启动 1 字节中断接收 */
  (void)HAL_UART_Receive_IT(&huart6, &s_rx_byte, 1U);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  uint16_t next;

  if (huart->Instance != USART6)
  {
    return;
  }

  next = (uint16_t)((s_rx_head + 1U) % CMD_RX_BUF_SIZE);
  if (next != s_rx_tail)
  {
    s_rx_buf[s_rx_head] = s_rx_byte;
    s_rx_head = next;
  }

  (void)HAL_UART_Receive_IT(huart, &s_rx_byte, 1U);
}

/**
  * @brief  串口错误回调：清错误标志并重新挂接收
  * @note   ORE 会触发 HAL 的 UART_EndRxTransfer()，关闭 RXNE 中断，
  *         不重新挂接收的话串口会永久停收。
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART6)
  {
    return;
  }

  __HAL_UART_CLEAR_OREFLAG(huart);
  (void)HAL_UART_Receive_IT(huart, &s_rx_byte, 1U);
}

void Command_Task(void)
{
  static char line[CMD_LINE_SIZE];
  static uint16_t len = 0U;
  char c;

  /* PC 命令看门狗：上位机关闭或串口断开后自动停车 */
  if ((s_armed != 0U) &&
      ((HAL_GetTick() - s_last_command_tick) > COMMAND_TIMEOUT_MS))
  {
    Command_Stop(COMMAND_STOP_TIMEOUT);
  }

  while (s_rx_tail != s_rx_head)
  {
    c = (char)s_rx_buf[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1U) % CMD_RX_BUF_SIZE);

    if (c == '\n')
    {
      line[len] = '\0';
      Command_Parse(line);
      len = 0U;
    }
    else if (c != '\r')
    {
      if (len < (CMD_LINE_SIZE - 1U))
      {
        line[len++] = c;
      }
      else
      {
        len = 0U; /* 溢出丢弃本行 */
      }
    }
  }
}
