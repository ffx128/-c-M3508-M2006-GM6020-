# STM32 嵌入式工程开发规范

> 适用工程：基于 STM32CubeMX + CMake + HAL 的 STM32 工程
> 适用范围：工程内所有新增与修改的代码
> 最后更新：2026-11-30

本文件只定义代码组织与开发规范，不绑定具体芯片型号、外设分配或硬件接线。芯片选型、引脚复用、时钟与外设参数，以各工程自己的 `.ioc` 配置和 CubeMX 生成代码为准。

## 关键要求

- 业务代码只写在 `my_c/` 和 `my_h/`。
- 除自有 `.c/.h` 外，生成文件（`Core/` 下）只允许在 `/* USER CODE BEGIN ... */` 与 `/* USER CODE END ... */` 之间修改。
- 每个驱动独立成对创建 `.c/.h` 文件，函数封装好，HAL 句柄与内部细节不外露。
- 项目入口为 `my_c/my_main.c` 中的 `setup()`（初始化一次）和 `loop()`（主循环周期执行）。
- 新增 `.c` 需加入根 `CMakeLists.txt` 的 `target_sources`；头文件放在 `my_h/`，并确保该目录已加入 `target_include_directories`。
- 禁止修改 `Drivers/`、`cmake/stm32cubemx/`、启动文件和链接脚本。

---

## 1. 总则

1. **生成代码与用户代码严格分离**：CubeMX / HAL 生成的代码只允许在规定区域内修改，用户业务代码全部写在自有文件中。
2. **驱动必须封装**：每个外设/模块独立成对创建 `.c` / `.h` 文件，对外只暴露必要接口，内部实现细节（HAL 句柄、状态变量、辅助函数）一律隐藏。
3. **入口统一**：项目逻辑只通过 `setup()` 和 `loop()` 进入，不直接改写 `main()` 的生成逻辑。
4. **可重新生成**：任何时候用 CubeMX 重新生成代码，用户代码都不能丢失、不能编译失败。

---

## 2. 目录职责

| 目录 | 归属 | 是否允许修改 |
|---|---|---|
| `Core/Inc`、`Core/Src` | CubeMX 生成 | 仅允许在 `USER CODE BEGIN/END` 之间修改 |
| `Drivers/` | ST HAL / CMSIS | **禁止修改** |
| `cmake/stm32cubemx/` | CubeMX 生成的构建脚本 | **禁止修改**（新增外设由 CubeMX 重新生成） |
| `startup_*.s`、`*.ld` | 启动/链接脚本 | 禁止修改 |
| `my_c/` | 用户源文件 | 允许，项目代码默认写在这里 |
| `my_h/` | 用户头文件 | 允许 |
| `build/` | 编译输出 | 禁止手工修改 |
| 根 `CMakeLists.txt` | 用户可编辑的构建入口 | 允许（按文件内注释位置添加） |

---

## 3. 生成文件的修改规则（强制）

### 3.1 只写在 USER CODE 区间内

除 `my_c/`、`my_h/` 下自己创建的文件外，**所有对生成文件的修改都必须写在成对的标记之间**：

```c
/* USER CODE BEGIN <标签> */
// 只允许在这里写代码
/* USER CODE END <标签> */
```

区间外的任何内容都视为 CubeMX 的"领地"：不修改、不删除、不重排、不改格式，也不要删除标记本身。

### 3.2 `main.c` 常用区间及用途

| 标记 | 位置/时机 | 用途 |
|---|---|---|
| `USER CODE BEGIN Includes` | 头文件包含区 | 添加自有头文件，如 `#include "my_main.h"` |
| `USER CODE BEGIN PTD` / `PD` / `PM` / `PV` | 文件头部 | 私有类型、宏、变量定义 |
| `USER CODE BEGIN PFP` | 函数声明区 | 私有函数原型 |
| `USER CODE BEGIN 0` | 用户代码区 | 文件内辅助函数实现 |
| `USER CODE BEGIN 1` | `main()` 开头 | `HAL_Init()` 之前的一次性代码 |
| `USER CODE BEGIN Init` | `HAL_Init()` 之后 | HAL 初始化后的代码 |
| `USER CODE BEGIN SysInit` | 时钟配置之后 | 系统时钟配置后的代码 |
| `USER CODE BEGIN 2` | 外设初始化完成、进入主循环前 | 调用 `setup()` |
| `USER CODE BEGIN 3` | `while (1)` 循环体内部 | 调用 `loop()` / 周期任务 |
| `USER CODE BEGIN 4` | `main()` 之后 | 用户函数实现 |
| `USER CODE BEGIN Error_Handler_Debug` | `Error_Handler()` 内 | 错误处理 |
| `USER CODE BEGIN 6` | `assert_failed()` 内 | 断言失败处理 |

> 注意：`USER CODE BEGIN WHILE` 与 `USER CODE END WHILE` 之间的代码位于 `while (1)` **之前**，只会执行一次，不要把手动周期任务写在这里；循环任务必须写在 `USER CODE BEGIN 3` 中。

### 3.3 其他生成文件

- `gpio.c` / `usart.c` 等外设文件：只在对应 `USER CODE BEGIN/END` 内补充代码；外设参数优先通过 `.ioc` + CubeMX 配置，不手改初始化函数。
- `*_it.c`（中断服务文件）：中断服务函数内的用户代码写在 `USER CODE BEGIN <IRQn> 0/1` 等区间；ISR 保持简短，业务逻辑转交驱动模块处理。
- `*_hal_msp.c`：底层引脚/时钟等 MSP 配置，只在 `USER CODE` 区间补充。

### 3.4 禁止事项

- ❌ 修改 `USER CODE BEGIN/END` 之外生成代码的任何字符。
- ❌ 修改 `Drivers/`、`cmake/stm32cubemx/`、启动文件、链接脚本。
- ❌ 在 `main.c` 中直接写业务逻辑或硬件操作（应通过 `setup()` / `loop()` 调用模块接口）。
- ❌ 删除或移动 `USER CODE` 标记。
- ❌ 手工修改 `build/` 内的文件或产物。

---

## 4. 自有代码组织

### 4.1 程序入口

```c
/* main.c（生成区之外的逻辑不写在这里） */
MX_GPIO_Init();
MX_xxx_Init();    /* CubeMX 生成的其他外设初始化 */
/* USER CODE BEGIN 2 */
setup();          // 初始化一次
/* USER CODE END 2 */

while (1)
{
  /* USER CODE BEGIN 3 */
  loop();         // 周期执行
  /* USER CODE END 3 */
}
```

- `setup()`：只在启动时调用一次，负责各模块初始化，**不允许死循环、尽量不阻塞**。
- `loop()`：主循环，负责周期任务调度，**不允许死循环、不允许长时间 `HAL_Delay()`**。

### 4.2 文件与目录

- 用户代码目录：`my_c/`（源文件）、`my_h/`（头文件）。
- 文件名小写下划线：`led.c` / `led.h`、`motor.c` / `motor.h`、`encoder.c` / `encoder.h`。
- 一个模块 = 一对同名 `.c/.h`；禁止把多个不相关驱动塞进一个文件。
- 头文件保护宏统一为 `MY_<模块名大写>_H`，例如 `MY_LED_H`、`MY_MOTOR_H`。

### 4.3 头文件规范

```c
#ifndef MY_LED_H
#define MY_LED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 只放对外公开的接口声明 */
void Led_Init(void);
void Led_On(void);
void Led_Off(void);
void Led_Toggle(void);

#ifdef __cplusplus
}
#endif

#endif /* MY_LED_H */
```

规则：

- 头文件中**只放声明**，不放函数实现、不放变量定义。
- 对外接口尽量避免出现 HAL 类型（`GPIO_TypeDef`、`UART_HandleTypeDef` 等），用 `uint8_t`、`uint16_t`、`float` 等通用类型；HAL 句柄只保留在 `.c` 内部。
- 必须包含的头文件最小化，能放在 `.c` 的 `#include` 就不要放到 `.h`。
- 需要跨模块共享的全局变量用 `extern` 声明，并配 `模块_GetXxx()` 访问接口，优先用接口而不是直接暴露变量。

### 4.4 源文件规范

```c
/**
  * @file    led.c
  * @brief   LED 驱动
  */
#include "led.h"
#include "main.h"

/* 模块内部状态：static，不对外暴露 */
static uint8_t s_ledState = 0;

/* 内部辅助函数：static */
static void Led_Write(uint8_t on)
{
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 对外接口 */
void Led_Init(void)
{
  s_ledState = 0;
  Led_Write(0);
}

void Led_On(void)
{
  s_ledState = 1;
  Led_Write(1);
}

void Led_Off(void)
{
  s_ledState = 0;
  Led_Write(0);
}

void Led_Toggle(void)
{
  Led_Write(!s_ledState);
  s_ledState = !s_ledState;
}
```

规则：

- 模块内部变量、内部函数一律加 `static`，禁止污染全局符号。
- 对外函数实现必须与 `.h` 中的声明严格一致。
- 一个函数只做一件事，职责单一；函数尽量短小。
- 硬件相关操作只出现在对应驱动模块内部，其他模块通过接口调用。
- 不使用魔法数字，使用宏或枚举命名。
- 新源文件/头文件目录需要登记到根 `CMakeLists.txt`（见第 7 节）。

### 4.5 命名风格

| 对象 | 风格 | 示例 |
|---|---|---|
| 文件名 | 小写下划线 | `motor_driver.c` |
| 对外函数 | `模块_动作()`，模块名首字母大写 | `Led_On()`、`Motor_SetSpeed()`、`Encoder_GetCount()` |
| static 内部函数 | `模块_动作()` 或动词开头 | `static void Led_Write()` |
| 变量 | 小写下划线 | `motor_speed`、`rx_buffer` |
| 模块内部变量 | `s_` 前缀 | `s_ledState` |
| 宏/常量 | 全大写 | `MOTOR_MAX_SPEED` |
| 类型 | 大驼峰 + `_t` | `MotorState_t` |

---

## 5. 驱动封装规范

### 5.1 文件划分

每个外设/模块单独一对文件：

```
my_h/
  led.h
  motor.h
  encoder.h
my_c/
  led.c
  motor.c
  encoder.c
```

### 5.2 接口设计

驱动对外提供三类接口：

1. **初始化**：`Xxx_Init()`，在 `setup()` 中调用，完成 GPIO/外设/状态初始化。
2. **操作/查询**：`Xxx_Set...()`、`Xxx_Get...()`、`Xxx_Start()` 等，供业务层调用。
3. **周期任务（如需要）**：`Xxx_Task()` 或 `Xxx_Update()`，在 `loop()` 中调用；要求非阻塞。

中断驱动型外设：

- ISR 只做"清除标志 + 记录数据/置位标志"；
- 实际处理放在 `Xxx_Task()` 或 `loop()` 中完成；
- HAL 回调（如 `HAL_UART_RxCpltCallback`、`HAL_GPIO_EXTI_Callback`、`HAL_CAN_RxFifo0MsgPendingCallback`）实现放在对应驱动 `.c` 中，统一入口并按引脚/句柄分发。

### 5.3 封装检查点

- `.h` 中看不到 `static` 变量和内部实现细节。
- 上层代码不直接调用 `HAL_GPIO_WritePin` / `HAL_UART_Transmit` 等 HAL 接口操作该外设。
- 修改驱动内部实现时，不需要改上层业务代码。
- 同一外设的引脚、句柄、状态只存在于该驱动内部。

---

## 6. 实时性与中断

- `loop()` 内禁止阻塞等待；延时统一用 `HAL_GetTick()` 做非阻塞定时：

```c
static uint32_t s_lastTick = 0;

void loop(void)
{
  uint32_t now = HAL_GetTick();
  if (now - s_lastTick >= 10)   /* 10ms 周期 */
  {
    s_lastTick = now;
    /* 周期任务 */
  }
}
```

- 中断服务函数尽量短，禁止在 ISR 中调用 `HAL_Delay()`、打印长日志或执行复杂运算。
- 中断与主循环共享的变量加 `volatile`，并注意数据一致性。

---

## 7. 新增模块操作步骤

1. 在 `my_h/` 创建 `xxx.h`（保护宏 `MY_XXX_H`、`extern "C"`、接口声明）。
2. 在 `my_c/` 创建 `xxx.c`（`static` 内部实现、公开接口实现）。
3. 在根 `CMakeLists.txt` 的 `target_sources` 中加入：

   ```cmake
   ${CMAKE_CURRENT_SOURCE_DIR}/my_c/xxx.c
   ```

4. 在根 `CMakeLists.txt` 的 `target_include_directories` 中加入 `my_h/`（若尚未登记）：

   ```cmake
   ${CMAKE_CURRENT_SOURCE_DIR}/my_h
   ```

5. 在 `my_main.c` 中 `#include "xxx.h"`。
6. 初始化放在 `setup()`，周期任务放在 `loop()`（非阻塞）。
7. 编译验证。

---

## 8. 构建方式

工程使用 CMake 构建。若工程提供 CMake Presets，按预设名构建（常见为 `Debug` / `Release`）：

```bash
cmake --preset Debug
cmake --build --preset Debug
```

产物位于构建目录（如 `build/Debug/`），主要为 `<工程名>.elf` / `<工程名>.map`。修改 `.ioc` 并重新生成代码后，务必重新编译，并确认用户代码仍在 `USER CODE` 区间内。

---

## 9. 提交前检查清单

- [ ] 所有生成文件的改动都在 `USER CODE BEGIN/END` 之间。
- [ ] 没有修改 `Drivers/`、`cmake/stm32cubemx/`、启动文件和链接脚本。
- [ ] 新功能写在 `my_c/` / `my_h/`，每个模块独立 `.c/.h`。
- [ ] 对外接口已在 `.h` 声明；内部实现为 `static`。
- [ ] `setup()` 无死循环、尽量不阻塞；`loop()` 无阻塞延时。
- [ ] 新 `.c` 已加入根 `CMakeLists.txt`，`my_h/` 已加入头文件目录。
- [ ] 工程编译通过、无新增警告。
