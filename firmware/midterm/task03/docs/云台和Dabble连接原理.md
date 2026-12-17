# 云台和 Dabble 连接原理

本文说明当前 Major Controller 中「手机 Dabble → ESP32-S3 → STM32 → 云台」的
完整链路。这里描述的是云台模块当前实现：**TIM3 输出舵机 PWM，TIM7 产生 10 ms
限速节拍**；原 E3 把 `servo_task()` 挂在 TIM6 的做法已经不再使用。

## 1. 总览

```text
手机 Dabble App
  │ BLE GATT：广播名 Team Spirit
  ▼
ESP32-S3 GATT 服务端
  │ UART1：GPIO17 = TX → STM32，GPIO18 = RX ← STM32
  ▼
STM32F407 USART3（PB11 RX / PB10 TX，115200-8-N-1）
  │ 接收中断 → 环形缓冲 → Ble_ReadByte()
  ▼
Dabble_Process()（Core/Src/dabble.c）
  ├─ Terminal 文本 ── 回调 ── Gimbal_Module_OnTerminalData()
  │                              └─ Gimbal_OnTerminalData()
  │                                   └─ 命令 → servo_set_angle()
  └─ Gamepad 状态 ── Dabble_GetGamePad() ── main.c::HandleBleInputs()
                                          ├─ 云台归属 → Gimbal_Module_HandleGamepad()
                                          └─ 电机归属 → Motor_App_HandleGamepad()
```

云台执行部分：

```text
TIM7 更新中断（10 ms）
  → HAL_TIM_PeriodElapsedCallback()
  → Gimbal_Module_TimerTick()
  → servo_task()
  → 每轴每拍最多移动 1.5°
  → __HAL_TIM_SET_COMPARE(&htim3, CH1/CH2, 脉宽 us)

TIM3：50 Hz，PSC=83、ARR=19999
  ├─ CH1 / PA6 = YAW（偏航）
  └─ CH2 / PA7 = PITCH（俯仰）
```

云台不调用电机函数，也不访问电机状态；云台源码不依赖 TIM6。
Gamepad 是共享输入，只由 `main.c` 决定本帧交给哪个模块。

## 2. 硬件连接

### 2.1 蓝牙链路

| STM32F407 | 方向 | ESP32-S3 | 说明 |
| --- | --- | --- | --- |
| PB11 / USART3_RX | ← | GPIO17 / UART1_TX | 手机下行帧到这里 |
| PB10 / USART3_TX | → | GPIO18 / UART1_RX | 云台回复从这里回传 |
| GND | — | GND | 两块板必须共地 |

串口参数固定为 **115200-8-N-1**。ESP32-S3 的 BLE 广播名是 `Team Spirit`，
使用 Nordic UART 风格的 128 位服务 UUID
`6E400001-B5A3-F393-E0A9-E50E24DCCA9E`。手机通过 GATT 的 RX 特征写入数据、
通过 TX 特征的 Notify 接收数据；ESP32 再把两端桥接起来。

ESP32 工程 `bluetooth/main/gatts_table_creat_demo.c` 中：

- `ESP_GATTS_WRITE_EVT` 把收到的 ATT 数据交给 `uart_write_bytes()`，经 GPIO17
  发往 STM32；
- `bridge_rx_task()` 从 STM32 的 PB10 读取数据，既打印到日志，也调用
  `ble_notify()` 发给手机。**没有这一步，手机看不到 Terminal 回复**；
- 手机收到的是 STM32 发来的原始 ASCII 回复，不需要再套一层 Dabble 帧。

### 2.2 舵机链路

| STM32F407 | 接到 | 说明 |
| --- | --- | --- |
| PA6 / TIM3_CH1 | YAW 舵机信号线（橙/黄） | 偏航 |
| PA7 / TIM3_CH2 | PITCH 舵机信号线（橙/黄） | 俯仰 |
| GND | 舵机电源 GND | 与 STM32、ESP32 共地 |
| — | 独立 5～6 V 舵机电源 | 不要从 STM32 的 5 V 或信号脚取电 |

MG995 等舵机启动电流较大，必须使用带足够电流余量的独立 BEC/降压电源。
首次通电先不要装舵盘或先断开信号，确认 50 Hz 和转向后再装机构。

## 3. Dabble 帧怎样进入 STM32

### 3.1 串口接收

`Core/Src/usart.c` 在 `USART3` 的中断服务程序中收取单个字节，放入环形缓冲区。
`Ble_StartRx()` 启动接收；主循环中的 `Dabble_Process()` 不断调用
`Ble_ReadByte()` 取出字节喂给解析状态机。中断只负责收字节，不执行舵机命令。

### 3.2 公共帧格式

`Core/Src/dabble.c` 使用 Dabble 的原始二进制帧：

```text
FF | ModuleID | FuncID | ArgCount | ArgLen0 | Data0... | [ArgLen1 | Data1...] | 00
```

- 帧头 `0xFF`，帧尾一个 `0x00`，没有 `0x55`，也没有校验和；
- 每个参数前面有一个字节表示参数长度；
- 解析器最多接受 8 个参数、单个参数最多 64 字节；
- 半帧超过 100 ms 没有新字节会复位，避免一次丢包卡死后面的帧；
- 只有一个共用的解析器，不依赖电机或云台模块。

### 3.3 Terminal 下行

终端行的 ModuleID 是 `0x02`，FuncID 是 `0x01`。第一个参数就是 ASCII 文本。
例如 Terminal 发送不带换行的 `S,1,30`：

```text
FF 02 01 01 06 53 2C 31 2C 33 30 00
```

解析器把第一个参数交给 `Dabble_SetTerminalHandler()` 注册的回调。当前注册的是
`Gimbal_Module_OnTerminalData()`；它再调用纯应用层 `Gimbal_OnTerminalData()`。
如果 `APP_ENABLE_GIMBAL=0`，没有云台回调，Terminal 文本不会影响舵机。

应用层逐字节累积一行命令（缓冲 48 字节，包括结尾 NUL）：

- 遇到 CR、LF 或 NUL 就执行当前行；
- Dabble 一次发送通常没有换行，**一帧结束也会执行当前行**；
- 一帧里用 CR/LF 分开的命令可以连续执行；
- 支持退格；超过长度上限回复 `ERR LINE TOO LONG`，然后丢弃这一行；
- 命令不区分大小写，允许前后空格。

应用层执行命令后，通过注入的 `Gimbal_Reply()` 输出。该函数把同一段 ASCII
经 USART3 发给 ESP32（用于手机 Terminal），并 `printf` 到 USART1 调试口。

### 3.4 Gamepad 上行

Gamepad 数据使用同一个 Dabble 解析器，但**不走 Terminal 回调**：解析器把最新
状态放进 `s_pad`，主循环用 `Dabble_GetGamePad()` 取副本。

数字模式：Module=`0x01`，Func=`0x01`，ArgCount=1，ArgLen=2。

```text
arg[0]：功能键位（START=bit0、CROSS=bit4 等）
arg[1]：方向键位（bit0=UP、bit1=DOWN、bit2=LEFT、bit3=RIGHT）
buttons = (arg[1] << 8) | arg[0]
```

`GIMBAL_BTN_UP/DOWN/LEFT/RIGHT` 因此分别是 `0x0100/0x0200/0x0400/0x0800`。
云台只在按键从 0 变 1 的上升沿步进一次，所以按住方向键不会被重复帧连续累加。

模拟模式：Module=`0x01`，Func=`0x02`，ArgCount=1，ArgLen=2。

```text
arg[0]：功能键位
arg[1]：angle = (arg[1] >> 3) * 15°；radius = arg[1] & 0x07
```

云台把 `(angle, radius)` 转成归一化向量：右满 → YAW 175°，左满 → YAW 5°，
上满 → PITCH 175°，下满 → PITCH 5°；松杆 `radius=0` → 两轴 90°。
摇杆角度分辨率是 15°，半径只有 0～7 档，所以精确角度使用 Terminal 命令。

### 3.5 Dabble 握手帧

Dabble App 连接时，ESP32 桥在 GATT 层自己处理握手，不要求 STM32 云台参与：

```text
手机使能 TX Notify 后，ESP32 发：
  CHECK_CONNECTION = FF 00 01 00 00

收到手机 BOARDID_REQUEST（FF 00 03 ...）后，ESP32 回：
  BOARDID_RESPONSE = FF 00 03 01 04 06 01 05 01 00
                     （BoardId_ESP32 = 0x06）
```

STM32 的 `dabble.c` 只处理 Gamepad（Module 1）和 Terminal（Module 2）；其它
Module/Function 帧会完成解析但不产生控制动作，因此无需把握手帧转给电机或云台。

## 4. 一帧怎样变成舵机脉宽

### 4.1 Terminal 命令

`gimbal_app.c` 收到文本后，按行分派：

| 命令 | 目标 |
| --- | --- |
| `S,1,角度` | YAW；角度先限制到 `GIMBAL_YAW_MIN_DEG`～`GIMBAL_YAW_MAX_DEG` |
| `S,2,角度` | PITCH；限制到 `GIMBAL_PITCH_MIN_DEG`～`GIMBAL_PITCH_MAX_DEG` |
| `S,0,90`、`S,0`、`CENTER`、`C` | 两轴回中到各自 `CENTER` 值 |
| `STATUS`、`?` | 返回目标/实际角度及 `GAMEPAD=MOTOR/GIMBAL` |
| `HELP` | 打印命令提示 |
| `GIMBAL ON`、`GIMBAL OFF` | 修改 Gamepad 归属状态；回复 `OK GAMEPAD=...` |
| 其它 | `ERR UNKNOWN CMD (send HELP)` |

命令只请求一个**目标角度**：`servo_set_angle()` 只写 `target`，不会立即把 CCR
跳到新值。实际角度由 `servo_task()` 按限速逐拍推进，回复中的 `T=` 是目标，
`A=` 是限速后的实际输出角度。

### 4.2 PWM 和几何关系

`servo_platform.c` 配置 TIM3：

- 84 MHz 定时器时钟，`PSC=83` → 1 个计数 1 µs；
- `ARR=19999` → 周期 20 ms = 50 Hz；
- CH1=PA6（YAW），CH2=PA7（PITCH），初始 CCR=0，随后 `servo_init()` 启动 PWM
  并写入中位 1500 µs。

`servo.c` 的初始标定：

```text
0°   → 500 µs
90°  → 1500 µs
180° → 2500 µs
CCR 直接写微秒数（因为 1 计数 = 1 µs）
```

应用层安全限位默认是 **5°～175°**，舵机层机械范围默认 **0°～180°**，两者不是
同一个概念。实际装机的脉宽、机械中位和方向要在 `app/gimbal_config.h` 中统一
标定；不要把软件限位当作机械防撞的唯一保护。

### 4.3 10 ms 限速

`servo_platform.c` 单独配置 TIM7：`PSC=8399`、`ARR=99`，得到 10 kHz 计数，
每 100 个计数溢出一次，即 10 ms。`Gimbal_Module_Init()` 调用
`HAL_TIM_Base_Start_IT(&htim7)` 后才开始节拍。

TIM7 的中断入口在 `Core/Src/stm32f4xx_it.c`：

```c
void TIM7_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim7);
}
```

HAL 再调用 `main.c` 中唯一的 `HAL_TIM_PeriodElapsedCallback()`，按
`htim->Instance == TIM7` 分发到 `Gimbal_Module_TimerTick()`，最后执行
`servo_task()`。每轴每次最多移动 `SERVO_MAX_DEG_PER_TICK`（默认 1.5°），
所以从 90° 到 175° 至少需要 57 个 10 ms 节拍，约 0.57 s，而不是瞬间跳变。
这能降低启动电流和齿轮冲击，但不会把 10 ms 节拍变成更快的控制周期。

## 5. Gamepad 归属如何避免和电机冲突

默认完整固件中云台初始化后 `Gimbal_GamepadActive()==0`，Gamepad 归电机。

1. 在 Terminal 发 `GIMBAL ON`。云台应用层把 `s_gamepad_active` 设为 1。
2. `main.c::HandleBleInputs()` 在下一次循环发现归属从 0 变 1，调用
   `Motor_App_SetGamepadEnabled(0)` 让电机模块急停并停止消费 Gamepad；
   同时记录 `Dabble_GetGamepadFrameCount()`，丢弃接管前的旧手柄状态。
3. 只有 `GIMBAL ON` 之后新收到的 Gamepad 帧才调用
   `Gimbal_Module_HandleGamepad()`；`Gimbal_Module` 把共用协议结构转换成
   `gimbal_pad_t` 后交给应用层。
4. 发 `GIMBAL OFF` 后，顶层重新允许电机消费 Gamepad。电机模块需要等到摇杆
   回中/控制键松开，才重新接受控制，避免切换瞬间电机突然转动。

云台源码本身不调用 `Motor_Stop`，也不知道电机是否存在；真正跨模块的动作只有
顶层这段协调。只启用云台（`APP_ENABLE_MOTOR=0`）时，`Gimbal_Module_Init()`
在初始化时直接 `Gimbal_SetGamepadActive(1)`，仍可用 `GIMBAL OFF` 关闭手柄控制。

## 6. 资源边界

| 资源 | 电机模块 | 云台模块 | 是否冲突 |
| --- | --- | --- | --- |
| TIM2 / PA0、PA1 | 编码器 | 不使用 | 否 |
| TIM4 / PD12、PD13 | 电机 PWM | 不使用 | 否 |
| TIM6 10 ms | 速度环 | 不使用 | 否 |
| TIM3 / PA6、PA7 | 不使用 | 两轴 50 Hz 舵机 PWM | 否 |
| TIM7 10 ms | 不使用 | 舵机限速节拍 | 否 |
| USART3 / PB10、PB11 | 公共 BLE 透传 | 复用，不重复初始化 | 否 |
| USART1 / PA9、PA10 | 公共调试口 | 复用，不重复初始化 | 否 |
| `HAL_TIM_PeriodElapsedCallback` | TIM6 分支 | TIM7 分支 | 仅顶层定义一次 |
| Gamepad | 默认消费 | 仅 `GIMBAL ON` 或仅云台模式消费 | 顶层按归属分发 |

中断优先级：TIM6 = 2，TIM7 = 3。TIM7 低于速度环，10 ms 限速不会抢电机控制。
`main.c` 只在编译开关使能对应模块时初始化、分发和注册回调；`dabble.c` 不再
包含任何业务模块头文件。

## 7. 接线完成后的验证顺序

1. 先断开舵机电源或信号线，确认 ESP32 广播名 `Team Spirit`，手机能连接。
2. 打开 Serial/日志确认 USART3 为 115200，手机 Terminal 发 `STATUS` 能在
   STM32 调试口看到回复；若调试口有但手机没有，检查 PB10→GPIO18 和
   ESP32 `bridge_rx_task()` 的 `ble_notify()`。
3. 用示波器/逻辑分析仪看 PA6、PA7 是否有 50 Hz、约 1.5 ms 中位脉宽；发
   `S,1,30` 后看目标是否变为 30°，且实际角度在收到 TIM7 节拍后逐步推进。
4. 接上独立供电舵机，先小角度、再全范围测试。若转向相反，改
   `GIMBAL_YAW_INVERT` / `GIMBAL_PITCH_INVERT`；若脉宽和机械臂不匹配，先标定
   `SERVO_MIN_US` / `SERVO_MAX_US` 和中位，不要直接把安全范围开到 0～180。
5. 双模块固件中，在不接电机动力的情况下发 `GIMBAL ON` / `GIMBAL OFF`，确认
   归属切换和回中逻辑；确认无误后再接通电机动力。

常见现象：

| 现象 | 优先检查 |
| --- | --- |
| Terminal 没反应 | BLE 是否连对设备、USART3 PB11/GPIO17 接线与共地、波特率、`APP_ENABLE_GIMBAL` |
| 命令有回复但舵机不动 | 舵机独立供电和共地、PA6/PA7、TIM3 PWM 是否启动、`APP_ENABLE_GIMBAL` |
| 手机看不到回复 | PB10→GPIO18 接线、ESP32 是否重新烧录带 `ble_notify` 的桥固件 |
| 舵机抖动或缓慢不动 | 每 10 ms 只走 1.5°，到目标需要时间；检查 TIM7 是否启动、是否被错误挂到 TIM6 |
| Gamepad 和电机同时响应 | 是否只通过 `main.c::HandleBleInputs()` 分发；不应绕过归属直接调用两个模块 |

## 8. 当前验证范围

本目录提供主机级 C 测试来验证命令、限幅、Gamepad 映射和限速等纯逻辑；测试
通过不等于实车安全验证。当前环境没有 Keil 链接器、STM32
硬件和舵机，**尚未生成新的 `.axf/.hex`，也未在手机上实测**。最终结果以
Major Controller 在 Keil 中重新 Rebuild all、烧录并完成的实际接线/示波器
检查为准。
