# Team Spirit · RoboMini 2027 机甲杯

机器人对抗赛中期考核仓库。按方向选择题号，即可查阅已入库的源码和说明。展示视频、装配体和原始记录随考核材料包提交。

## 按考核方向查找

| 方向 | 题目与材料 | 组内说明 |
| --- | --- | --- |
| 机械 | [装配体与结构文档清单](mechanical/) | 交付文件由机械组归档，仓库仅收录索引 |
| 电控 | [E1 遥控协议](firmware/midterm/task01/) · [E2 串口通信](firmware/midterm/task02/) · [E3 角度控制](firmware/midterm/task03/) · [E4 速度控制](firmware/midterm/task04/) · [E5 远程控制](firmware/midterm/task05/) | [E1–E6 题目索引与合并记录](firmware/) · [共用工程](firmware/midterm/shared_e1_e4_e5/) |
| 算法视觉 | [V1–V4 题目索引](vision/) · [ROS 2 工程](ros2_ws/src/robomini_vision/) | [视觉技术说明](vision/docs/vision-midterm.md) |
| 展示与复核 | [录像与记录核验工具](vision/evidence-review/) | [核验材料说明](vision/evidence-review/README.md) |

题号前的 E 代表电控，V 代表算法视觉。索引反映仓库已有材料，实际完成情况以逐题演示和评审为准。

## 提交前核对

- 三个方向分别整理，至少两个方向达到 B 级及以上。组长须在 **2026 年 12 月 20 日 23:59 前**统一通过机甲杯网站提交。
- 电控与算法视觉均需展示材料、逐题技术说明、相关代码和 [Git 仓库地址](https://github.com/happppppy-666/robomini-team-spirit)。展示文件按小题分开，文件名注明组别和题号。
- 机械组按[交付清单](mechanical/)核对装配体和结构说明。组长另行核对材料包中各文件能否正常打开。

## 团队协作

| 开发分支 | 归档位置 |
| --- | --- |
| [firmware/midterm](https://github.com/happppppy-666/robomini-team-spirit/tree/firmware/midterm) | 电控工程按题号放在 `firmware/midterm/taskXX/`，详细说明随题存放 |
| [vision/midterm](https://github.com/happppppy-666/robomini-team-spirit/tree/vision/midterm) | 组内文档放在 `vision/docs/`，保留 `ros2_ws/` 与 `scripts/` 的工程路径 |
| [submission/evidence-review](https://github.com/happppppy-666/robomini-team-spirit/tree/submission/evidence-review) | 工具与说明一同放在 `vision/evidence-review/` |

组员在对应分支更新代码和文档，先由组内核对，再通过 Pull Request 合入 `main`。同一份技术说明只维护一处，首页通过相对链接指向当前版本。新提交请保留可读源码，避免提交本地缓存、编译产物和录制视频。
