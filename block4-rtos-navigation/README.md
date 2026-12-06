# Block 4 · RTOS 实车导航与蓝牙运行台

小车通过 HC-04 接收目标坐标，生成路径，用编码器和 MPU6500 更新位姿，再通过双轮闭环控制沿路点行驶。C1 雷达、IMU、OLED 和蓝牙遥测在导航期间同时运行。PC 运行台显示雷达、轨迹和设备状态，并可发送 STOP。

## 固件与运行台

| 工程 | 用途 |
| --- | --- |
| [RTOS Learning](Part1/Block4_RTOS_Learning.uvprojx) | 演示周期任务、消息队列、信号量和互斥锁。只需主板和 USB。[实验说明](Part1/README.md) |
| [RTOS Sensors](Part2/Block4_RTOS_Sensors.uvprojx) | 连接真实传感器，运行模拟导航轨迹，便于在台架上验证蓝牙、OLED 和 RTOS。 |
| [RTOS Drive](Part2/Block4_RTOS_Drive.uvprojx) | 真实双轮控制、编码器里程计、蓝牙导航和到达停车。 |

用 Keil MDK 和 Arm Compiler 5.06 update 7 打开工程并执行 Rebuild。三套工程共用仓库内的 Block 2 启动文件和 CMSIS，Part 2 重用 Block 3 的雷达解析、IMU 和遥测模块。烧录使用板载 ST-LINK 和 Keil 设备包中的 STM32F4xx 512 kB Flash 算法。

运行台需要带 Tkinter 的 Python。进入 `block4-rtos-navigation` 后可以先看回放。

```powershell
python -m pip install -r requirements.txt
.\Block4_Dashboard.cmd --replay
```

回放使用一次真实传感器并发采集，导航轨迹来自模拟固件。要连接实车，运行 `.\Block4_Dashboard.cmd`，选择配对生成的蓝牙出站串口（本车为 COM14），USB 调试栏留空。蓝牙、雷达和 OLED 正常后，在起点按住 B1 约 1 秒再松开，选择 T1、T2 或 T3，点击发送目标。运行台显示 `ARRIVED` 和路点进度。接线和上电检查见[板端接线](wiring.md)。

## 实车复测

三条路线从同一原点分别发起。车辆用电池供电，目标和遥测通过蓝牙传输。三个最终复测都显示 `ARRIVED`，完成 14/14 个路点。

| 路线 | 目标 X、Y（m） | 停车时板载估计（m） | 地面终点误差 |
| --- | --- | --- | --- |
| [T1 直行](media/t1.png) | (0.00, 1.40) | (0.012, 1.377) | 约 4.0 cm |
| [T2 左转](media/t2.png) | (−0.70, 0.70) | (−0.672, 0.714) | 约 3.3 cm |
| [T3 右转](media/t3.png) | (0.70, 0.70) | (0.672, 0.703) | 约 3.6 cm |

地面误差由停车点的纵向和横向尺量偏差合成。运行台截图中的 IMU 航向相对初始化方向，地面终点航向误差尚未测量。

## RTOS 与依赖

- 跟踪控制周期为 10 ms，IMU 由 TIM5 每 10 ms 释放的信号量唤醒。
- 雷达 DMA 半区、蓝牙命令和规划结果通过独立消息队列传递。
- OLED 与 IMU 共用 I²C1，通过带优先级继承的互斥锁协调访问。
- [FreeRTOS 内核许可证](ThirdParty/CMSIS-FreeRTOS-10.4.6/License/license.txt)与 [CMSIS-RTOS2 Apache 2.0 许可证](ThirdParty/CMSIS-RTOS2-5.8.0/LICENSE.txt)随源码保留。
