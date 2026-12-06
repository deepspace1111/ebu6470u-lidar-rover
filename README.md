# 雷达小车 · STM32 自主导航

基于 NUCLEO-F446RE 的个人课程项目。从单侧电机调速出发，逐步加入传感器、无线遥测和实车导航。

> **最新开发状态、已知问题与下一步：见 [`HANDOFF.md`](HANDOFF.md)（2026-12-07）。**
> [`STATUS.md`](STATUS.md) 为 2026-12-06 的版本，已被取代。

Block 4 实车版由车载电池独立供电。电脑经蓝牙发送目标，小车用双轮编码器和 IMU 跟踪路线，到达后自动停车。三条实测路线的地面终点误差约为 3.3–4.0 cm。

![Block 4 运行台的直行实测](block4-rtos-navigation/media/t1.png)

| 阶段 | 内容 | 仓库进度 |
| --- | --- | --- |
| Block 2 · PWM 调速与编码器测速 | 单侧电机换向、占空比控制与定时器输入捕获 | [工程与验证](block2-motor-control/README.md) |
| Block 3 · 雷达、IMU 与蓝牙遥测 | 激光测距、航向采集与无线数据回传 | [工程与实测](block3-sensor-telemetry/README.md) |
| Block 4 · RTOS 实车导航与蓝牙运行台 | 目标导航、双轮闭环控制与电脑端监控 | [工程、演示与实测](block4-rtos-navigation/README.md) |
| Block 5 · 激光雷达迷宫探索与出口判断 | 探索未知的方格迷宫，回退死路并识别出口 | [可编译，已完成电脑模拟与实车静态标定](block5-maze-navigation/README.md) |

这是按课程阶段整理的作品集版本。Block 2 从已有工程和实物接手。我参与了接线核对、上板调试和编码器排查，并使用 AI 协助复核代码、整理测试结果和文档。

后续我完成现场接线与无线联调、轮向核对、三条路线的尺量复测，并修复了导致上电瞬间左轮自转的主板引脚问题。固件、PC 运行台、软件验证和文档整理使用了 AI 协助。

厂商 HAL 和 CMSIS 的版权声明与许可证见 [Block 2 依赖说明](block2-motor-control/README.md#第三方依赖)和 [Block 3 依赖说明](block3-sensor-telemetry/README.md#dependencies)。
