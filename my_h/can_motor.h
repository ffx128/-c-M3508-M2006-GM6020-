#ifndef MY_CAN_MOTOR_H
#define MY_CAN_MOTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* C620/C610/GM6020 反馈解码结果（ID 1~8，型号由 motor_config 决定） */
typedef struct
{
  uint16_t ecd;              /* 机械角度 0~8191（GM6020 为输出轴角度） */
  int16_t  speed_rpm;        /* 转速，rpm（3508/2006 为转子，GM6020 为输出轴） */
  int16_t  given_current;    /* 实际转矩电流：C620 16384=20A，C610 10000=10A，
                                GM6020 16384=3A */
  uint8_t  temperature;      /* 电机温度℃；C620/GM6020 有效，C610 恒为 0 */
  uint8_t  error_code;       /* 0 正常；GM6020 无错误码，恒为 0 */
  int16_t  last_ecd;         /* 上一帧角度，内部多圈计算用 */
  int32_t  round_cnt;        /* 圈数 */
  int32_t  total_ecd;        /* 累计角度，8192/圈 */
  uint32_t last_update_tick; /* 最近一帧时间 */
  uint32_t feedback_timeouts; /* 反馈超时次数（每次从在线变离线计一次） */
  uint8_t  online;           /* 1 = 反馈正常 */
} CanMotor_Measure_t;

/* 初始化 CAN1 过滤器、启动 CAN、开启 FIFO0 接收通知 */
void CanMotor_Init(void);

/* CAN 是否成功启动 */
uint8_t CanMotor_IsReady(void);

/* 设置某台电调的电流指令（原始值，按该 ID 型号限幅；未分配强制 0） */
void CanMotor_SetCurrentRaw(uint8_t id, int16_t current_raw);

/* 发送控制帧：0x200（ID1~4）；
   有 ID5~8 的 C620/C610 时发 0x1FF；
   有 GM6020 时发 0x2FE（ID5~7 电流模式） */
void CanMotor_Send(void);

/* 0x2FE 电流帧未能提交到 CAN 发送邮箱的累计次数 */
uint32_t CanMotor_GetGm6020TxRejects(void);

#ifdef GM6020_AUTO_TEST
typedef struct
{
  uint32_t ok;
  uint32_t failed;
  uint32_t arbitration_lost;
  uint32_t transmit_errors;
  uint32_t unobserved;
  uint32_t error_status;
} CanMotor_TxTrace_t;

CanMotor_TxTrace_t CanMotor_GetGm6020TxTrace(void);
#endif

/* 周期任务：反馈超时检测，超时自动清零该电机电流 */
void CanMotor_Task(void);

/* 读取反馈快照；返回 1 表示 id 合法 */
uint8_t CanMotor_GetMeasure(uint8_t id, CanMotor_Measure_t *out);

/* 反馈是否在线 */
uint8_t CanMotor_IsOnline(uint8_t id);

#ifdef __cplusplus
}
#endif

#endif /* MY_CAN_MOTOR_H */
