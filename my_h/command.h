#ifndef MY_COMMAND_H
#define MY_COMMAND_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 上位机命令（USART6，C 板 3-pin UART 口/壳印 UART1，PG14/PG9，115200 8N1）：
 *   $CFG,<id>,<model>\r\n
 *       给 ID 分配型号：0=未使用，1=M3508+C620，2=M2006+C610；
 *       映射只存 RAM，开机全部未分配，连接后必须先下发
 *   $S,<id>,<output_rpm>\r\n
 *       设置某台电机输出轴目标转速（按该 ID 型号的减速比换算到转子），
 *       id = 1~8，且该 ID 必须已分配型号
 *   $P,<id>,<kp_x1000>,<ki_x1000>,<kd_x1000>\r\n
 *       设置速度环 PID，参数放大 1000 倍用整数传输
 *   $STOP\r\n
 *       停止全部电机（目标清零、PID 复位、电流清零）
 */
void Command_Init(void);
void Command_Task(void);

typedef enum
{
  COMMAND_STOP_NONE = 0,
  COMMAND_STOP_REQUESTED = 1,
  COMMAND_STOP_TIMEOUT = 2
} CommandStopReason_t;

/* 最近一次 $STOP 或命令看门狗停机及其板端时间。 */
CommandStopReason_t Command_GetLastStop(uint32_t *tick);

#ifdef __cplusplus
}
#endif

#endif /* MY_COMMAND_H */
