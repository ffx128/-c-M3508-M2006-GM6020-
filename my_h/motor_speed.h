#ifndef MY_MOTOR_SPEED_H
#define MY_MOTOR_SPEED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 速度闭环对外接口（M3508+C620、M2006+C610 共用）
 *
 * 用法：
 *   setup() 中调用 MotorSpeed_Init();
 *   loop()  中持续调用 MotorSpeed_Task();
 *
 *   开机全部 ID 未分配，上位机先发 $CFG 建立 ID→型号映射（固件内部调用
 *   MotorConfig_SetModel + MotorSpeed_ResetId），再下发目标转速。
 *
 *   设置目标转速（推荐用输出轴 rpm，固件按该 ID 型号减速比换算到转子）：
 *     MotorSpeed_SetTargetOutputRpm(1U, 200.0f);   // 已分配 3508，19:1
 *     MotorSpeed_SetTargetOutputRpm(3U, 100.0f);   // 已分配 2006，36:1
 *
 *   如果需要直接给转子 rpm，用 MotorSpeed_SetTargetRpm()。
 *
 *   停止输出：
 *     MotorSpeed_StopAll();
 */

void MotorSpeed_Init(void);

/* 型号分配/撤销后复位该 ID：清目标、积分、电流，并按新型号恢复默认 PID */
void MotorSpeed_ResetId(uint8_t id);

/* 目标转速：转子 rpm（高级接口）；按该电机参数限幅 */
void MotorSpeed_SetTargetRpm(uint8_t id, float target_rpm);

/* 目标转速：输出轴 rpm（推荐）；内部乘以该电机减速比 */
void MotorSpeed_SetTargetOutputRpm(uint8_t id, float output_rpm);

/* 立即停止所有电机：目标清零、PID 复位、电流清零 */
void MotorSpeed_StopAll(void);

typedef enum
{
  MOTOR_SPEED_FAULT_NONE = 0,
  MOTOR_SPEED_FAULT_OVERSPEED = 1,
  MOTOR_SPEED_FAULT_CURRENT_DIRECTION = 2
} MotorSpeedFault_t;

/* 手动停止后允许接受新目标，保留故障原因直到下一次启动。 */
void MotorSpeed_AcknowledgeFaults(void);
MotorSpeedFault_t MotorSpeed_GetFault(uint8_t id);

/* 运行时调整 PID（id 非法或未分配时忽略） */
void MotorSpeed_SetGains(uint8_t id, float kp, float ki, float kd);
void MotorSpeed_GetGains(uint8_t id, float *kp, float *ki, float *kd);

/* 方向校正：-1 表示反转输出；默认 +1 */
void MotorSpeed_SetDirection(uint8_t id, int8_t direction);

/* 查询：带 Rpm 的是转子 rpm；带 OutputRpm 的是输出轴 rpm */
float MotorSpeed_GetTargetRpm(uint8_t id);
float MotorSpeed_GetSpeedRpm(uint8_t id);
float MotorSpeed_GetTargetOutputRpm(uint8_t id);
float MotorSpeed_GetOutputRpm(uint8_t id);
int16_t MotorSpeed_GetOutputCurrentRaw(uint8_t id);
uint8_t MotorSpeed_IsOnline(uint8_t id);

/* 周期任务，内部按 SPEED_LOOP_PERIOD_MS 调度 */
void MotorSpeed_Task(void);

#ifdef __cplusplus
}
#endif

#endif /* MY_MOTOR_SPEED_H */
