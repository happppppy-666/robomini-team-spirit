# E1 · 遥控器对频与协议解包

[电控索引](../../) · [共用工程](../shared_e1_e4_e5/) · [技术说明](../shared_e1_e4_e5/README_BLE_DABBLE.md) · [原始压缩包](../shared_e1_e4_e5/E1_E4_E5_原始工程与演示.7z)

该工程采用手机 Dabble 作为遥控端。ESP32-S3 接收蓝牙数据并通过串口转发，STM32F407 从串口读取数据并解析手柄协议。

## 核对代码

- [蓝牙端](../shared_e1_e4_e5/bluetooth/main/gatts_table_creat_demo.c) 处理蓝牙连接和数据转发。
- [串口接收](../shared_e1_e4_e5/Major%20Controller/Core/Src/usart.c) 接收来自蓝牙端的数据。
- [协议解包](../shared_e1_e4_e5/Major%20Controller/Core/Src/dabble.c) 解析 Dabble 数据帧，更新手柄状态。

技术说明请看第 3.2、3.3 节和第 4 节。

## 展示材料

原包短片展示了手机手柄操作。仅凭这段视频无法核实连接过程和解包结果。建议单独展示建立连接、操作按键和单片机输出对应解析结果，并确认手机蓝牙方案符合本题的对频要求。
