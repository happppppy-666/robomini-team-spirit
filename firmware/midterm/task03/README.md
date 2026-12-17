# E3 · 云台模块（当前实现）

[云台和 Dabble 连接原理](docs/云台和Dabble连接原理.md) ·
[云台模块接入与调试](docs/云台模块接入与调试.md) ·
[工程文件](app/) · [参考片段](snippets/) · [主机测试](tests/)

本目录保存 **Major Controller 当前使用的云台模块**，已从原 E3 的
`servo.c + TIM6 共节拍` 方案更新为独立云台模块：

- 云台的 10 ms 限速节拍使用自己的 **TIM7**，不再挂到电机 TIM6；
- 初始化、终端回调、Gamepad 适配和串口回复集中在 `gimbal_module.c`；
- 纯应用层 `gimbal_app.c` 和 `servo.c` 不依赖 HAL，可在电脑上做单元测试；
- Gamepad 同一时刻只归一个模块，由 Major Controller 顶层 `main.c` 协调；
- `APP_ENABLE_MOTOR` / `APP_ENABLE_GIMBAL` 可分别开、关两个模块。

实际编译、烧录工程仍是
`电机与蓝牙串口控制/Major Controller/MDK-ARM/Major Controller.uvprojx`。
本目录是仓库中的模块源码与说明，不是另一套完整 Keil 工程。

## 文件

| 文件 | 作用 |
| --- | --- |
| `app/gimbal_app.c/.h` | 纯应用逻辑：Terminal 命令解析、角度限幅、数字/模拟 Gamepad 映射 |
| `app/gimbal_config.h` | 云台唯一参数入口：机械行程、脉宽、限速、方向、步进 |
| `app/servo.c/.h` | 角度转脉宽、上电回中、10 ms 限速、写 TIM3 CCR |
| `app/gimbal_module.c/.h` | 云台模块边界：初始化、TIM7 入口、Terminal 回调、回复、Gamepad 适配 |
| `app/servo_platform.c/.h` | 云台独占硬件：TIM3 50 Hz PWM + TIM7 10 ms 中断 |
| `tests/` | 主机测试：真实的 `servo.c`、`gimbal_app.c` 加 mock HAL |
| `snippets/` | Major Controller 中接入云台模块的代码位置 |

## 数据链

```text
手机 Dabble App
  │ BLE GATT（Team Spirit / UART 透传）
  ▼
ESP32-S3：BLE ↔ UART1（GPIO17/18）
  │ 115200-8-N-1
  ▼
STM32 USART3（PB11 RX / PB10 TX）
  │ 中断收字节 → 环形缓冲
  ▼
Dabble_Process()：按帧解析
  ├─ Terminal 文本 → Terminal 回调 → Gimbal_Module → gimbal_app → servo
  └─ Gamepad 状态  → main.c 仲裁归属 → 云台或电机
                        └─ 云台：Gimbal_Module → gimbal_app → servo
```

云台输出：

```text
目标角度 → servo_task()（TIM7 每 10 ms 最多走 1.5°）→ TIM3 CH1/CH2 CCR
                                                        ├─ PA6：YAW
                                                        └─ PA7：PITCH
```

详细接线、帧格式、初始化顺序和排障见
[云台和 Dabble 连接原理](docs/云台和Dabble连接原理.md)。

## 快速命令

连接 Dabble 的 `Team Spirit`，打开 **Terminal**：

| 命令 | 动作 |
| --- | --- |
| `S,1,30` | YAW 到 30° |
| `S,2,120` | PITCH 到 120° |
| `S,0,90`、`S,0`、`CENTER` | 两轴回中 90° |
| `STATUS`、`?` | 查看目标/实际角度及 Gamepad 归属 |
| `GIMBAL ON` | 双模块固件：暂停电机并接管 Gamepad |
| `GIMBAL OFF` | 把 Gamepad 交还电机；手柄需回中后电机才恢复响应 |

Gamepad 只在 `GIMBAL ON` 后控制云台；只烧云台（`APP_ENABLE_MOTOR=0`）时
上电默认即可用手柄。精确角度优先用 Terminal。

## 测试

在 `tests/` 目录执行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\run_host_tests.ps1
```

测试使用主机 GCC/CMake 编译真实的 `app/servo.c`、`app/gimbal_app.c`，不依赖
Keil。HAL 的 PWM/CCR 由 `tests/mocks/` 模拟。

当前结果：**282 项检查，0 失败**，`ctest` 1/1 通过（2026-12-17，本机主机工具链）。
