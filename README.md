# RoboMaster 多电机速度闭环驱动（C 板 / STM32F407）

基于 RoboMaster 开发板 C 型（STM32F407IGH6）的电机驱动固件，使用 STM32 HAL + CMake 开发。
通过 **CAN1** 同时驱动 **M3508 + C620、M2006 + C610、GM6020（电流模式）**，三款电机可以
混挂在同一根总线上；固件运行 200 Hz 速度闭环，上位机通过 **USART6** 的文本协议完成
型号分配、目标转速下发、PID 在线整定，并实时接收遥测。

配套 Python/Tkinter 上位机，支持多电机批量下发、实时曲线、CSV 记录和演示模式，开箱即用。

```
 PC 上位机（Python / Tk）                 C 板 STM32F407
 ┌────────────────────┐   USART6 115200 8N1   ┌──────────────────────────┐
 │ tools/motor_driver │ ◀───────────────────▶ │ USART6 (PG14/PG9)        │
 │  $CFG / $S / $P    │                       │ 200 Hz 速度环 + 安全保护  │
 │  $STOP   ◀ $M      │                       │ CAN1 1 Mbps (PD0/PD1)    │
 └────────────────────┘                       └────────────┬─────────────┘
                                                           │ CAN_H / CAN_L
                                    ┌──────────────────────┼──────────────────────┐
                                    │                      │                      │
                              M3508 + C620           M2006 + C610          GM6020（ID5~7）
                              （ID1~8）              （ID1~8）              电流模式
```

## 功能特性

- **三种电机混挂同一根 CAN1**：8 个电调 ID 可逐个分配型号，未分配的 ID 强制零电流输出
- **200 Hz 速度闭环**：按型号自动换算减速比、限幅，目标加减速斜坡，抗积分饱和，
  微分作用于测量值；反馈转速一阶低通滤波
- **在线整定**：`$P` 命令实时修改 PID；切换型号时自动恢复该型号默认参数
- **实时遥测**：`$M` 文本行，50 ms 周期，GM6020 附带速度保护等扩展诊断字段
- **多重安全保护**：反馈超时、命令看门狗、过温、过流、上电清零、GM6020 超速 /
  电流反向保护，详见[控制与安全设计](#控制与安全设计)
- **Python 上位机**：多选批量下发、实时曲线、反馈表、演示模式、CSV 日志、
  遥测中断自动重发配置
- **规范化的工程结构**：CubeMX 生成代码与业务代码分离，每个外设/模块独立成对 `.c/.h`，
  重新生成代码不丢失用户逻辑

## 硬件平台

| 项目 | 配置 |
|---|---|
| MCU | STM32F407IGH6（RoboMaster 开发板 C 型），168 MHz，1 MB Flash |
| 电机总线 | CAN1，PD0 / PD1，1 Mbps |
| 上位机串口 | USART6，PG14 / PG9，115200 8N1 |
| 调试接口 | SWD，PA13(SWDIO) / PA14(SWCLK) |

### CAN 接线

- 所有 C620 / C610 / GM6020 并到同一对 CAN_H / CAN_L，**电调 ID 不能重复**
- **GM6020 只能使用 ID5~7**：它的 `0x1FF` 帧和 `0x205~0x208` 反馈会与 C620/C610 的
  ID5~8 冲突；使用 5~7 并走 `0x2FE` 电流模式即可避开
- GM6020 用 XT30 独立 24 V 供电，CAN 只接信号线并共地，ID 用拨码开关设置
- 终端电阻：只在总线物理两端保留 120 Ω，中间设备断开
- 带宽参考：每台电机默认 1 kHz 反馈，约占总线 11.5%。4 台以内很宽裕，6 台约 70%，
  8 台接近饱和；需要更多电机时可在 RoboMaster Assistant 中降低反馈频率

### 串口接线

C 板 **3-pin UART 口**（外壳丝印 `UART1`，实际是 STM32 的 USART6）：

| 板上引脚 | 方向 | 接到 USB-TTL |
|---|---|---|
| 1 GND | — | GND |
| 2 TXD | 输出 | USB-TTL 的 RX |
| 3 RXD | 输入 | USB-TTL 的 TX |

串口参数 **115200 8N1**。3-pin 口没有 5 V 引脚，USB-TTL 需由电脑 USB 供电。

> 注意：C 板外壳丝印和 STM32 的串口编号**相反**。
> 丝印 `UART1` = 3-pin 口 = USART6（本固件使用），丝印 `UART2` = 4-pin 口 = USART1。

## 快速开始

### 1. 环境依赖

| 用途 | 依赖 |
|---|---|
| 编译 | CMake ≥ 3.22、Ninja、GNU Arm Embedded Toolchain（`arm-none-eabi-gcc` 在 PATH 中） |
| 烧录 | OpenOCD + CMSIS-DAP 调试器（有线/无线均可） |
| 上位机 | Python 3、`pyserial`（图形界面使用 Python 自带的 tkinter） |

```bash
python -m pip install pyserial
```

### 2. 编译

```bash
cmake --preset Debug
cmake --build --preset Debug
```

也可以直接运行 `tools/build.bat`。Release 构建把 `Debug` 换成 `Release` 即可。

产物位于 `build/Debug/`：`can3508.elf`、`can3508.map`。当前资源占用约
**FLASH 26 KB / RAM 3.5 KB**。

### 3. 烧录

```bash
openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
        -c "adapter speed 500" \
        -c "program build/Debug/can3508.elf verify reset exit"
```

也可以直接运行 `tools/flash.bat`（默认烧录 `build/Debug/can3508.elf`）。

- 使用 ST-Link 时把接口配置换成 `interface/stlink.cfg`
- 使用无线 CMSIS-DAP 烧录器时，把接收端插到电脑，从端接到 C 板 SWD 口（J8）：
  pin1 SWDIO、pin2 SWCLK、pin3 GND、pin4 3.3V
- 无线链路不稳定时，降低 `adapter speed`（如 500 kHz）

### 4. 启动上位机

```bash
python tools/motor_driver.py                 # 打开界面
python tools/motor_driver.py --port COM5     # 自动连接串口
python tools/motor_driver.py --list          # 列出串口
python tools/motor_driver.py --demo          # 演示模式（无需硬件）
python tools/motor_driver.py --selftest      # 协议解析自检
```

也可以双击 `tools/run_motor_driver.bat`。

## 使用流程

1. **设置电调 ID**：用 C610/C620 上的 SET 按键设置电调 ID（不能重复）；
   GM6020 用拨码开关设置，且只能设为 **ID5 / 6 / 7**。
2. **开启 GM6020 电流环**：先用 RoboMaster Assistant 打开电流环开关
   （固件 ≥ 1.0.11.2），否则固件发出的 `0x2FE` 电流指令不会被响应。
3. **接线并上电**：CAN 总线、串口、电机电源。
4. **打开上位机**并连接串口。固件开机时所有 ID 均为“未分配”，因此不会转动。
5. **分配型号**：为每个 ID 选择型号（未使用的保持“未使用”），点“应用配置”。
   固件会先停车，再下发 8 个 ID 的映射。
6. **下发目标转速**：勾选电机，填写**输出轴 rpm**，点“下发选中转速”。
   固件按该 ID 型号的减速比自动换算到转子转速。
7. **整定 PID**：在对应行填写 Kp/Ki/Kd，点该行“PID”或“下发选中 PID”。
8. **停车**：点“停止全部”，或直接关闭上位机（关闭前会自动发送 `$STOP`；
   即使拔线，固件的 1 s 命令看门狗也会兜底停车）。

> 型号映射只存在固件 RAM，掉电丢失。上位机重新连接时会自动重发一次配置，
> 但**不会自动恢复目标转速**，需要重新下发。
>
> 上位机在电机运行期间每 0.3 s 自动重发一次当前目标（keepalive），
> 满足固件“1 s 内必须收到 `$S`”的看门狗要求。用串口助手手动调试时也要持续发送。

## 串口协议

完整协议、错误码和 CSV 日志字段见 [tools/README.md](tools/README.md)。

### 上位机 → 固件

| 命令 | 说明 |
|---|---|
| `$CFG,<id>,<model>` | 给 ID 分配型号：`0` 未使用、`1` M3508+C620、`2` M2006+C610、`3` GM6020 电流模式（仅 ID5~7） |
| `$S,<id>,<output_rpm>` | 输出轴目标转速；固件按该 ID 型号的减速比换算到转子 |
| `$P,<id>,<kp_x1000>,<ki_x1000>,<kd_x1000>` | 速度环 PID，参数放大 1000 倍用整数传输 |
| `$STOP` | 停止全部电机（目标清零、PID 复位、电流清零） |

每条命令以 `\r\n` 结尾。示例：

```text
$CFG,1,1      # ID1 = M3508 + C620
$CFG,3,2      # ID3 = M2006 + C610
$CFG,5,3      # ID5 = GM6020 电流模式（只能 5~7）
$S,1,200      # 3508 输出轴 200 rpm ≈ 转子 3800 rpm
$P,3,1500,2000,0
$STOP
```

### 固件 → 上位机

```text
$M,<id>,<ecd>,<rpm>,<current_raw>,<temp>,<err>\r\n
```

| 字段 | 说明 |
|---|---|
| `id` | 电调 ID，1–8 |
| `ecd` | 机械角度，0–8191 |
| `rpm` | 转子转速（rpm）；上位机按型号减速比换算成输出轴转速 |
| `current_raw` | 实际转矩电流原始值 |
| `temp` | 温度 ℃；C620、GM6020 有效，C610 恒为 0（上位机显示“—”） |
| `err` | 错误码，0 正常；GM6020 无错误码，恒为 0（上位机显示“—”） |

固件只上报已经分配型号的 ID；GM6020 行末还附带目标转速、PID、在线状态、
超时次数、CAN 发送拒绝次数、停机原因、速度故障等诊断字段。

## 型号参数

| 项目 | M3508 + C620 | M2006 + C610 | GM6020（电流） |
|---|---|---|---|
| 减速比 | 19:1 | 36:1 | 1:1（直驱） |
| 控制值 → 电流 | 16384 = 20 A | 10000 = 10 A | 16384 = 3 A |
| 默认电流限幅 | 8192 raw = 10 A | 4000 raw = 4 A | 8000 raw ≈ 1.46 A |
| 转子转速上限 | 9000 rpm | 15000 rpm | 300 rpm |
| 输出轴目标上限 | ≈ 473 rpm | ≈ 416 rpm | 300 rpm |
| 温度反馈 | 有 | 无 | 有 |
| 默认 PID（Kp/Ki/Kd） | 2.5 / 3.0 / 0 | 1.5 / 2.0 / 0 | 8.0 / 2.0 / 0 |
| 加速斜坡（转子 rpm/s） | 1600 | 1600 | 160 |
| 减速斜坡（转子 rpm/s） | 1200 | 1200 | 120 |

PID 允许范围（固件和上位机双重限幅）：**Kp 0~30、Ki 0~100、Kd 0~20**。

## 控制与安全设计

### 控制环

- 速度环周期 **5 ms（200 Hz）**，反馈转速经一阶低通（α = 0.5，截止约 16 Hz）
- 目标按型号加减速斜坡逼近；换向时先沿减速斜坡降到 0，再反向加速
- PID 抗积分饱和；微分项作用于测量值，避免目标突变产生冲击
- GM6020 用编码器角度差分估算转速，并对电流指令限斜率（8000 raw/s）
- 电流指令和发送均按型号过滤：`0x200`（ID1~4）、`0x1FF`（ID5~8）、
  `0x2FE`（GM6020 ID5~7 电流模式）

### 安全机制

| 项目 | 行为 |
|---|---|
| 未分配 ID | 电流槽位强制 0 |
| 型号切换 | 立即清零该 ID 电流、复位 PID 和目标 |
| 电流限幅 | 按型号固定，固件内强制 |
| 目标转速 | 按型号转子/输出轴上限限幅 |
| 反馈超时 | 100 ms 无反馈清零电流 |
| 过温保护 | C620 / GM6020 ≥ 110 ℃ 清零电流（C610 无温度反馈） |
| 错误码 | C620 / C610 反馈错误码非 0 时清零电流 |
| 上电清零 | 补发 `0x1FF` / `0x2FE` 零指令，防止复位后电机保持旧指令 |
| PC 命令看门狗 | 1 s 内没有新的 `$S` 自动 StopAll |
| 上位机断开 | 关闭前发送 `$STOP`，拔线后由看门狗兜底 |
| GM6020 保护 | 超速或实际电流与指令持续反向时锁存故障、清零电流 |
| 遥测中断恢复 | 上位机 2 s 收不到 `$M` 时自动 `$STOP` 并重发配置，目标保持 0 |

## 目录结构

```text
CANmotor/
├── Core/                  # CubeMX 生成代码（HAL 初始化、中断向量、时钟）
├── Drivers/               # STM32 HAL / CMSIS（禁止修改）
├── my_c/                  # 用户业务代码
│   ├── my_main.c          # 入口：setup() / loop()
│   ├── can_motor.c        # CAN1 收发、反馈解码、超时检测
│   ├── motor_config.c     # 型号参数表 + 每个 ID 的型号分配
│   ├── motor_speed.c      # 速度环 PID、斜坡、限幅与安全保护
│   ├── command.c          # USART6 命令接收与解析
│   └── telemetry.c        # $M 遥测输出（中断发送，不阻塞主循环）
├── my_h/                  # 对应的公开头文件
├── tools/
│   ├── motor_driver.py    # Python/Tkinter 上位机
│   ├── README.md          # 上位机说明、完整协议、错误码
│   ├── build.bat          # 一键编译
│   └── flash.bat          # 一键烧录（CMSIS-DAP）
├── cmake/                 # 工具链与 CubeMX 构建脚本
├── can3508.ioc            # STM32CubeMX 工程配置
├── CMakeLists.txt         # 构建入口
└── CLAUDE.md              # 工程开发规范
```

## 二次开发

- 项目入口是 [my_c/my_main.c](my_c/my_main.c)：`setup()` 初始化一次，`loop()` 在主循环中
  反复执行；`main.c` 只在 `USER CODE` 区间调用这两个函数
- 新增模块按“一对同名 `.c/.h`”组织，放到 `my_c/` / `my_h/`，并把源文件登记到根
  `CMakeLists.txt` 的 `target_sources`
- 固件内部主要接口：
  - `MotorSpeed_SetTargetOutputRpm(id, rpm)`：按输出轴转速驱动
  - `MotorSpeed_SetTargetRpm(id, rpm)`：按转子转速驱动
  - `MotorSpeed_SetGains(id, kp, ki, kd)`：在线改 PID
  - `MotorSpeed_StopAll()`：立即停止全部电机
- 修改外设配置请改 `can3508.ioc` 并用 CubeMX 重新生成；用户代码写在
  `USER CODE BEGIN/END` 区间内，重新生成不会丢失
- 详细的代码组织与命名规范见 [CLAUDE.md](CLAUDE.md)

## 常见问题

**电机不转 / 没有电流？**

1. 确认该 ID 已在上位机“应用配置”中分配了型号；
2. 确认目标转速不为 0，且串口连接正常（运行期间上位机会持续重发 `$S`）；
3. 确认电调实际 ID 与配置的 ID 一致（C610/C620 用 SET 键，GM6020 用拨码）。

**GM6020 不响应电流指令？**

- 确认 ID 在 5~7 之间；
- 确认已在 RoboMaster Assistant 中打开电流环开关（固件 ≥ 1.0.11.2）。

**串口收不到遥测？**

- 确认使用的是 C 板 3-pin 口（丝印 `UART1`，即 USART6）；
- 确认 TX/RX 交叉连接、波特率 115200 8N1、共地。

**上位机报缺少 pyserial / 打不开界面？**

```bash
python -m pip install pyserial
```

Linux 下如果缺少 tkinter，安装发行版的 `python3-tk`。

**烧录失败？**

- 确认调试器已被系统识别（CMSIS-DAP）；
- 确认 SWDIO / SWCLK / GND / 3.3V 接线正确；
- 无线链路不稳定时把 `adapter speed` 降到 500 kHz 或更低。

## 相关文档

- [GM6020 间歇抽搐排查记录](docs/gm6020-can-arbitration.md)
- [tools/README.md](tools/README.md)：上位机使用说明、完整串口协议、错误码、CSV 字段
- [CLAUDE.md](CLAUDE.md)：代码组织、驱动封装与提交前检查规范
