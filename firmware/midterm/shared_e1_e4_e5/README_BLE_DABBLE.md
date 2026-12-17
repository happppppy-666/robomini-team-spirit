# 蓝牙 Dabble 手柄电机控制系统 实现说明

## 1. 系统组成与数据链路

系统由两部分组成：

- **ESP32-S3**：作为 BLE GATT 服务端，提供 Nordic UART Service，接收 Dabble App 发来的数据，并通过 UART1 转发给 STM32。
- **STM32F407**：解析 Dabble 协议、把 GamePad 操作转换为目标转速，并用编码器闭环 PI 控制 BTS7960 驱动 32GP-31ZY 电机。

```
Dabble App ──BLE──> ESP32-S3 (GATT Server)
                         │ UART1 TX / RX  (115200-8-N-1)
                         ▼
STM32F407 USART3 (PB10/PB11)
                         │ Dabble 状态机解析
                         ▼
                 控制策略 (按键/摇杆)
                         │ 目标转速 rpm
                         ▼
          TIM6 10 ms 速度环 PI + TIM2 编码器测速
                         │ PWM (千分比)
                         ▼
          TIM4 20 kHz PWM -> BTS7960 -> 电机
```

## 2. 硬件连接

| ESP32-S3 | STM32F407 | 说明 |
|---|---|---|
| GPIO17 (UART1_TX) | PB11 (USART3_RX) | S3 发 → STM32 收（数据/执行） |
| GPIO18 (UART1_RX) | PB10 (USART3_TX) | 可选，当前默认不接 |
| GND | GND | 必须共地 |

STM32 其他连接：

| 引脚 | 功能 |
|---|---|
| PA9 / PA10 | USART1 调试串口，115200，用于 printf / 命令交互 |
| PB10 / PB11 | USART3，115200，连接 ESP32-S3 |
| PD12 / PD13 | TIM4_CH1/CH2 → BTS7960 **LPWM / RPWM**（实际接线，2026-12-16 修正） |
| PA0 / PA1 | TIM2_CH1/CH2 → 编码器 A/B 相（内部上拉） |

## 3. STM32F407 实现机制

### 3.1 电机闭环控制 (`motor.c`)

- **PWM 输出**：TIM4 工作在 20 kHz（84 MHz / 4200），按实际接线 **PD12=LPWM（CH1）、PD13=RPWM（CH2）**。`Motor_SetPWM()` 接收 -1000~+1000 的千分比，正值输出 RPWM（PD13）、负值输出 LPWM（PD12）。
- **测速**：TIM2 编码器接口模式，TI1/TI2 双相 4 倍频计数（32 位计数器）。每 10 ms 读取一次计数增量，结合编码器线数 11、减速比 30 换算为输出轴转速 rpm。
- **速度环**：TIM6 每 10 ms 触发中断，`Motor_ControlUpdate()` 计算目标转速与实测转速的误差，经 PI 控制器（默认 Kp=0.50, Ki=6.00）输出 PWM。积分项限幅，目标转速自动限幅 ±200 rpm。
- **方向自检**：上电时 `Motor_CalibrateDirection()` 短时开环正转，根据编码器计数符号自动确定方向系数，兼容 A/B 相接反情况。
- **失能/急停**：`Motor_Enable(0)` 清除积分并输出 0；`Motor_Stop()` 清零目标、积分并失能。

### 3.2 串口接收（中断 + 环形缓冲，`usart.c`）

- USART1 与 USART3 均使用单字节 `HAL_UART_Receive_IT`，在 `HAL_UART_RxCpltCallback` 中把字节写入 256 字节环形缓冲区并重新开启接收。
- 主循环通过 `Uart_ReadByte()` / `Ble_ReadByte()` 非阻塞读取。
- `HAL_UART_ErrorCallback` 清除溢出标志并重新开启接收，避免串口异常后卡死。
- `printf` 重定向到 USART1（Keil 下为 `fputc`，需勾选 MicroLIB）。
- USART3 初始化 PB10/PB11（AF7，115200-8-N-1），NVIC 优先级 3；中断入口为 `USART3_IRQHandler`。

### 3.3 Dabble 协议解析 (`dabble.c` / `dabble.h`)

协议依据 STEMpedia DabbleESP32 官方库。帧格式：

```
0xFF | ModuleID | FuncID | ArgCount | ArgLen0 | Data0... | ... | 0x00
```

- 帧尾只有一个 `0x00`，没有 `0x55` 和校验和；`ArgCount` 是参数个数，每个参数前有 1 字节长度。
- GamePad 的 `ModuleID = 0x01`，数据固定为 1 个参数、长度 2 字节：
  - 数字模式（`FuncID=0x01`）：`arg[0]` 为功能键位图（START/SELECT/△/○/×/□），`arg[1]` 为方向键位图（UP/DOWN/LEFT/RIGHT）。
  - 模拟模式（`FuncID=0x02`）：`arg[0]` 仍为功能键；`arg[1]` 中 `angle=(arg[1]>>3)*15°`（0~345°），`radius=arg[1]&0x07`（0~7）。
- 解析器采用无 `malloc` 的字节流状态机：`IDLE → MODULE → FUNCTION → ARG_COUNT → ARG_LEN → ARG_DATA → END`，按长度跳过未知模块/多余参数，带长度上限保护与 100 ms 半帧超时复位。
- 解析结果写入 `Dabble_GamePad_t`（`buttons/angle/radius/mode`），主循环通过 `Dabble_GetGamePad()` 读取。

### 3.4 控制逻辑 (`main.c::HandleBleGamePad`)

- **叉键（CROSS）**：任意模式下按下边沿触发 `Motor_Stop()` 急停。
- **数字模式**：检测按键上升沿（与上一帧比较），UP 每次 +20 rpm，DOWN 每次 -20 rpm，并 `Motor_Enable(1)`；边沿触发可避免按住时主循环重复累加。
- **模拟摇杆**：`rpm = ±radius × 20`（0~140 rpm）；角度 0~180° 正转、180~360° 反转，角度 0°/180° 对应 0 rpm；非零时使能闭环。
- 主循环同时保留 USART1 调试命令：`S<rpm>` 设速、`X` 急停、`E` 使能、`P/I` 调参、`D` 方向自检、`R` 回读、`?` 帮助；每 100 ms 按 VOFA+ FireWater 格式输出 `T:目标,A:实际,PWM:输出`。

## 4. ESP32-S3 实现机制 (`gatts_table_creat_demo.c`)

- 使用 Bluedroid GATT 属性表建立 Nordic UART Service（128-bit UUID，小端存放）：
  - Service：`6E400001-B5A3-F393-E0A9-E50E24DCCA9E`
  - TX（Notify）：`6E400003-...` + CCCD `0x2902`，用于向 App 发送数据
  - RX（Write / Write No Response）：`6E400002-...`，用于接收 App 数据
- 广播数据包含 Flags + Complete 128-bit Service UUID；扫描响应包含完整设备名 `Team Spirit`。断连后自动重新广播。
- UART1 初始化：GPIO17=TX、GPIO18=RX、115200-8-N-1，RX 缓冲 1024 字节。
- `ESP_GATTS_WRITE_EVT` 中：
  - CCCD 写 `0x0001` 时置 Notify 使能，并发送 Dabble `CHECK_CONNECTION` 帧；
  - RX 特征值写入时，若检测到 `FF 00 03 ...`（`BOARDID_REQUEST`）则回复 `BoardId_ESP32` 帧；
  - 其余数据通过 `uart_write_bytes(UART_NUM_1, ...)` 原样转发给 STM32 USART3。
- 握手帧在 ESP32 内部处理，因此 STM32→ESP32 方向（PB10 到 GPIO18）可不接线。
- 本地 MTU 设为 500，连接后协商 20~40 ms 连接间隔。

## 5. 关键文件

STM32 工程（`E:\stm32\Major Controller`）：

| 文件 | 作用 |
|---|---|
| `Core/Src/main.c` | 初始化、主循环、BLE GamePad 控制策略、串口命令 |
| `Core/Src/dabble.c` / `Core/Inc/dabble.h` | Dabble 协议状态机解析与 GamePad 数据结构 |
| `Core/Src/usart.c` / `Core/Inc/usart.h` | USART1 调试串口 + USART3 蓝牙透传、环形缓冲 |
| `Core/Src/motor.c` / `Core/Inc/motor.h` | PWM、编码器测速、PI 速度环、方向自检 |
| `Core/Src/tim.c` | TIM2 编码器 / TIM4 PWM / TIM6 10 ms 定时 |
| `Core/Src/stm32f4xx_it.c` | TIM6、USART1、USART3 中断入口 |
| `Major Controller.ioc` | CubeMX 配置（含 USART3/PB10/PB11） |

ESP32 工程（`E:\EspProject\bluetooth`）：

| 文件 | 作用 |
|---|---|
| `main/gatts_table_creat_demo.c` | BLE Nordic UART GATT 服务、广播、UART1 透传与握手 |
| `main/gatts_table_creat_demo.h` | GATT 属性表索引枚举 |
| `main/CMakeLists.txt` | 组件依赖（bt、nvs_flash、esp_driver_uart、esp_driver_gpio） |

## 6. 编译与运行

- **STM32**：Keil MDK 打开 `MDK-ARM/Major Controller.uvprojx`，需勾选 Use MicroLIB；编译下载后通过 USART1（PA9/PA10，115200）查看日志。
- **ESP32-S3**：ESP-IDF 5.5.6 环境下执行 `idf.py build` / `idf.py -p COMx flash monitor`（目标 esp32s3）。
- 上电后 Dabble App 搜索并连接 `Team Spirit`，进入 Gamepad（数字按键）或 Joystick（模拟摇杆）模式即可控制。

## 7. 协议测试示例

向 STM32 USART3 直接发送（十六进制）：

| 帧 | 含义 |
|---|---|
| `FF 01 01 01 02 00 01 00` | 数字模式：UP 按下 → 目标 +20 rpm |
| `FF 01 01 01 02 00 02 00` | 数字模式：DOWN 按下 → 目标 -20 rpm |
| `FF 01 01 01 02 10 00 00` | 数字模式：CROSS 按下 → 急停 |
| `FF 01 02 01 02 00 4B 00` | 模拟模式：angle=135°、radius=3 → +60 rpm |
| `FF 01 02 01 02 00 64 00` | 模拟模式：angle=180°、radius=4 → 0 rpm（水平位置） |
| `FF 01 02 01 02 00 A4 00` | 模拟模式：angle=300°、radius=4 → -80 rpm |

## 8. 2026-12-16 调试修复记录（重要）

- **本板实际 HSE 为 8 MHz**：`SystemClock_Config()` 的 `PLLM` 已改为 8，`stm32f4xx_hal_conf.h` 的 `HSE_VALUE` 已改为 8000000U。此前误配 25 MHz 使 SYSCLK 仅约 53.76 MHz，USART3 实际波特率约 36.9 kbps，蓝牙帧全部被采样为乱码；改后 SYSCLK=168 MHz，USART3=115200 正常接收。若换到 25 MHz 晶振的板子，这两处必须同步改回。
- **数字键首帧丢失已修**：`HandleBleGamePad()` 在首帧/从模拟切回数字时把上一次按键视为 0，不再丢弃连接后的第一次按下。
- **编码器方向自检已修**：`Motor_CalibrateDirection()` 改用独立的 `raw_start` 统计整段点动计数，避免被 TIM6 ISR 更新 `s_enc_last` 截断；自检占空比/时长提高到 800/500 ms，确保电机能起转。正常上电自检后 `Motor_GetDirectionSign()` 应为 `-1`（本机实际值）。
- **ESP32-S3 诊断日志**：`Team Spirit` 固件增加了 `UART1 TX ok, N bytes` / `UART1 TX failed...` 日志及 UART1 RX 回读任务，可用 COM7 观察转发是否成功。
- 详细证据、已验证项与**仍待处理的硬件问题（反向 LPWM 通路）**见同目录 `诊断报告.md`。
