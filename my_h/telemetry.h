#ifndef MY_TELEMETRY_H
#define MY_TELEMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

/* 上位机遥测：USART6 文本行输出 */
void Telemetry_Init(void);
void Telemetry_Task(void);

#ifdef GM6020_AUTO_TEST
int Telemetry_AutoTestFinished(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* MY_TELEMETRY_H */
