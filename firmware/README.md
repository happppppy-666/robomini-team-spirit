# 电控组 · 中期考核

按题号打开任务页，查看对应的技术说明、源码和演示材料。分值为单项满分，实际得分以评审为准。

| 题号 | 考核项 | 分值 | 快速查阅 |
| --- | --- | ---: | --- |
| [E1](midterm/task01/) | 遥控器对频与单片机协议解包 | 3 | [蓝牙连接](midterm/shared_e1_e4_e5/bluetooth/main/) · [协议解析](midterm/shared_e1_e4_e5/Major%20Controller/Core/Src/dabble.c) |
| [E2](midterm/task02/) | 单片机与电脑串口通信并输出调试信息 | 3 | [工程说明](midterm/task02/README.md) · [核心源码](midterm/task02/USART/Core/) |
| [E3](midterm/task03/) | 云台动力设备角度控制 | 10 | [模块源码](midterm/task03/app/) · [技术文档](midterm/task03/docs/) · [主机测试](midterm/task03/tests/) |
| [E4](midterm/task04/) | 底盘动力设备速度控制 | 10 | [电机控制](midterm/shared_e1_e4_e5/Major%20Controller/Core/Src/motor.c) · [技术说明 §3.1](midterm/shared_e1_e4_e5/README_BLE_DABBLE.md) |
| [E5](midterm/task05/) | 远程控制动力设备的角度或速度 | 10 | [手柄输入处理](midterm/shared_e1_e4_e5/Major%20Controller/Core/Src/main.c) · [演示所在原包](midterm/shared_e1_e4_e5/E1_E4_E5_原始工程与演示.7z) |
| [E6](https://github.com/happppppy-666/robomini-team-spirit/commits/firmware/midterm/) | 使用 Git 管理代码 | 3 | [仓库地址](https://github.com/happppppy-666/robomini-team-spirit) · [电控合并记录](#合并记录) |

E1、E4、E5 共用[一套工程](midterm/shared_e1_e4_e5/)。三个任务页分别指向对应的代码和说明。原包只有一段手机手柄与电机同框的视频，建议放在 E5 展示，E1 和 E4 的演示需分别核对。E3 的主机测试使用模拟硬件，实机效果另行核对。

## 合并记录

| 提交 | 内容 |
| --- | --- |
| [#1](https://github.com/happppppy-666/robomini-team-spirit/pull/1) | E2 串口通信 |
| [#2](https://github.com/happppppy-666/robomini-team-spirit/pull/2) | E3 初版 |
| [#3](https://github.com/happppppy-666/robomini-team-spirit/pull/3) | E1、E4、E5 共用工程和演示 |
| [#4](https://github.com/happppppy-666/robomini-team-spirit/pull/4) | E3 云台模块、说明和主机测试 |

## 提交约定

- 电控组在 `firmware/midterm` 分支维护代码，按 `firmware/midterm/taskXX/` 组织各题说明。共用工程只维护一份，改动经 PR 合入 `main`。
- 组长按题号整理展示、技术说明和相关代码，随材料附上[仓库地址](https://github.com/happppppy-666/robomini-team-spirit)。原始压缩包留作归档，后续修改请提交可读源码，避免重复上传编译缓存和视频。
