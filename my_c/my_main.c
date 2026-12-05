/**
  ******************************************************************************
  * @file    my_main.c
  * @brief   用户项目入口：setup() 做初始化，loop() 在主循环中周期执行
  ******************************************************************************
  * 约定：
  *   1. 本项目自己的代码统一写在 my_c / my_h 目录下，不改动 CubeMX 生成区。
  *   2. 每个外设/模块单独成对创建 .c/.h 文件，接口在 .h 中声明并封装好。
  *   3. 完整规范见工程根目录 CLAUDE.md。
  ******************************************************************************
  */

#include "my_main.h"
#include "main.h"
#include "command.h"
#include "motor_speed.h"
#include "telemetry.h"

/**
  * @brief  用户初始化，在 HAL 与外设初始化完成后、进入主循环之前调用一次
  * @retval None
  */
void setup(void)
{
  MotorSpeed_Init();
  Telemetry_Init();
  Command_Init();

  /* 开机所有 ID 未分配，上位机连接后先下发 $CFG 建立映射，例如：
       $CFG,1,1   -> ID1 = M3508 + C620
       $CFG,3,2   -> ID3 = M2006 + C610
       $CFG,4,0   -> ID4 未使用
     然后再发目标转速（按该 ID 型号的减速比换算到转子）：
       $S,1,200   -> 3508 输出轴 200 rpm ≈ 转子 3800 rpm
       $S,3,100   -> 2006 输出轴 100 rpm ≈ 转子 3600 rpm

     如果要直接在固件里设置目标（需先建立映射）：
     MotorSpeed_SetTargetOutputRpm(1U, 200.0f);

     停止所有电机：
     MotorSpeed_StopAll();
  */
}

/**
  * @brief  用户主循环，在 main 的 while(1) 中反复调用
  
  * @note   禁止死循环与阻塞延时，定时统一用 HAL_GetTick()。
  * @retval None
  */
void loop(void)
{
  Command_Task();
  MotorSpeed_Task();
  Telemetry_Task();
}
