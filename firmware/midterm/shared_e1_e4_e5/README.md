# E1、E4、E5 · 蓝牙手柄与电机共用工程

[电控索引](../../) · [E1 遥控协议](../task01/) · [E4 速度控制](../task04/) · [E5 远程控制](../task05/)

本目录整理自 [PR #3](https://github.com/happppppy-666/robomini-team-spirit/pull/3)。用 GitHub 浏览源码时，按下表打开对应文件。要查看提交时的完整工程和视频，请下载 [E1_E4_E5_原始工程与演示.7z](E1_E4_E5_原始工程与演示.7z)。

| 内容 | 位置 |
| --- | --- |
| 队员撰写的技术说明 | [README_BLE_DABBLE.md](README_BLE_DABBLE.md) |
| STM32F407 主控 | [源文件](Major%20Controller/Core/Src/) · [头文件](Major%20Controller/Core/Inc/) · [CubeMX 配置](Major%20Controller/Major%20Controller.ioc) |
| ESP32-S3 蓝牙端 | [组件源码](bluetooth/main/) · [工程配置](bluetooth/CMakeLists.txt) |
| 演示视频 | 解压后查看根目录的 `6838b04f50ea0d263618607096157096.mp4`，约 5.3 秒 |

## 版本说明

- 原包仅更名，包内文件保持原样。这里单独展开了两端核心源码、配置和技术说明。Keil 工程、厂商库及其他配套文件保留在原包中。
- 技术说明中的本机盘符来自原作者的开发环境，查阅时以解压目录为准。
- [E3 云台模块](../task03/) 由 [PR #4](https://github.com/happppppy-666/robomini-team-spirit/pull/4) 单独更新。原包中的主控工程属于 #3，查看 E3 请以任务 3 的目录为准。
