#ifndef MY_MOTOR_CONFIG_H
#define MY_MOTOR_CONFIG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 电机型号参数表 + 每个 ID 的型号分配
 *
 * C610 与 C620 的 CAN 帧格式完全相同（0x200 控制 ID1~4，0x1FF 控制 ID5~8，
 * 0x201~0x208 反馈），只要电调 ID 不重复，不同型号可以挂在同一根 CAN1 上同时驱动。
 *
 * GM6020 是内置驱动器的直驱电机，CAN 协议与 C620/C610 不同：
 *   电流模式控制帧为 0x1FE（ID1~4）/ 0x2FE（ID5~7），反馈为 0x204+ID。
 *   0x1FF 与 C620/C610 的 ID5~8 控制帧冲突，0x205~0x208 与它们反馈冲突，
 *   因此 GM6020 只允许使用 ID5~7；3508/2006 继续使用 ID1~4 和 8。
 *
 * 开机默认全部 ID 未分配（最安全），由上位机通过 $CFG 下发映射。
 */

/* 支持的 ID 数量：1~8 */
#define MOTOR_MAX_COUNT                 8U

/* GM6020 只允许使用 ID5~7，避免与 3508/2006 的 CAN 帧冲突 */
#define MOTOR_GM6020_ID_MIN             5U
#define MOTOR_GM6020_ID_MAX             7U

/* 型号编号：与上位机协议一致，不要改数值 */
typedef enum
{
  MOTOR_MODEL_NONE = 0,          /* 未分配：该 ID 不输出 */
  MOTOR_MODEL_M3508_C620 = 1,    /* M3508 + C620 */
  MOTOR_MODEL_M2006_C610 = 2,    /* M2006 + C610 */
  MOTOR_MODEL_GM6020_CURRENT = 3, /* GM6020 内置驱动器，电流控制模式 */
  MOTOR_MODEL_COUNT
} MotorModel_t;

/* 型号参数：限幅、换算、反馈含义都按型号来 */
typedef struct
{
  float   gear_ratio;        /* 减速比：转子转速 / 输出轴转速 */
  float   max_rotor_rpm;     /* 转子目标转速限幅 */
  int16_t max_current_raw;   /* 电流指令限幅（电调/驱动器原始值） */
  float   kp;                /* 速度环默认值，$P 可在线修改 */
  float   ki;
  float   kd;
  uint8_t has_temperature;   /* 1 = 反馈 DATA[6] 是温度（C620/GM6020） */
  uint8_t has_error_code;    /* 1 = 反馈 DATA[7] 是错误码（C620/C610），GM6020 为 0 */
  float   accel_rpm_per_s;   /* 目标转速幅值增加速率（转子 rpm/s） */
  float   decel_rpm_per_s;   /* 目标转速幅值降低速率（转子 rpm/s） */
} MotorModelParam_t;

/* 开机复位：全部 ID 置为未分配 */
void MotorConfig_Init(void);

/* 给 id（1~8）分配型号；返回 1 成功，0 参数非法 */
uint8_t MotorConfig_SetModel(uint8_t id, MotorModel_t model);

/* 查询 id 的型号；id 非法返回 MOTOR_MODEL_NONE */
MotorModel_t MotorConfig_GetModel(uint8_t id);

/* 查询型号参数；模型为 NONE 或非法返回 NULL */
const MotorModelParam_t *MotorConfig_GetModelParam(MotorModel_t model);

/* 查询 id 对应型号参数；未分配或 id 非法返回 NULL */
const MotorModelParam_t *MotorParam_Get(uint8_t id);

/* ---------------- 与型号无关的通用参数 ---------------- */

/* 速度环周期：5 ms = 200 Hz */
#define SPEED_LOOP_PERIOD_MS            5U

/* 反馈转速一阶低通系数：0~1，越小越平滑但延迟越大
 * 200 Hz 速度环下 alpha=0.5 约等于 16 Hz 截止，延迟约 10 ms */
#define SPEED_FILTER_ALPHA              0.5f

/* PID 可调上限，防止上位机误输入过大参数 */
#define SPEED_PID_KP_MAX                30.0f
#define SPEED_PID_KI_MAX                100.0f
#define SPEED_PID_KD_MAX                20.0f

/* 反馈超时：超过该时间没有收到 CAN 反馈就清零电流 */
#define MOTOR_FEEDBACK_TIMEOUT_MS       100U

/* PC 命令看门狗：超过该时间没有收到上位机命令就 StopAll */
#define COMMAND_TIMEOUT_MS              1000U

/* 温度保护：手册绕组最高 125℃，提前在 110℃ 清零电流
 * C620 与 GM6020 有温度反馈；C610（M2006）没有，只能靠限流 */
#define MOTOR_TEMP_LIMIT_C              110U

/* 上位机遥测：USART6 已配置为 PG14/PG9（C 板 3-pin UART 口，壳印 UART1）、115200 8N1 */
#define TELEMETRY_ENABLE                1U
#define TELEMETRY_PERIOD_MS             50U

#ifdef __cplusplus
}
#endif

#endif /* MY_MOTOR_CONFIG_H */
