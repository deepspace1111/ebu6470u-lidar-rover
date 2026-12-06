# Block 4 Part 1 板载实验

工程 `Block4_RTOS_Learning.uvprojx` 面向 NUCLEO-F446RE，使用 Keil ARM Compiler 5.06u7、Arm CMSIS‑FreeRTOS 10.4.6 和 1 ms 内核 tick。该实验只需 NUCLEO 的 ST-LINK USB 供电。上板前关闭驱动板电池，下载和复位期间保持电池关闭。程序将电机控制脚配置为低电平，电机驱动无需参与实验。

2026-11-19 实测使用 USB 供电。Keil 构建为 0 错误、0 警告，ST-LINK 写入校验通过。从 COM12 采集了启动、完整队列轨迹和连续五行每秒摘要。[队列时序与实测对照](queue-analysis.md)

- 生产间隔 20 ms，消费间隔 47 ms。第一条丢弃发生在 120 ms，共生产 10 条、丢弃 3 条、收到 7 条。到 180 ms 为止已取出 4 条，与课件分析一致。
- TIM5 每秒增加 100 次中断，任务每秒增加 100 次唤醒，最大相邻唤醒间隔 10 ms，信号量丢弃为 0。摘要读取时有一次中断等待任务处理，因此累计唤醒数比中断数少 1。
- 模拟共享资源在本次实验中造成的最大互斥锁等待为 1 ms。TIM5 worker、Producer、Consumer 的栈最低余量分别为 612、624、588 B。

## 串口验收

1. 在 Keil 打开 `Block4_RTOS_Learning.uvprojx`，选择 `Block4_RTOS_Learning_F446RE`，下载到 NUCLEO。
2. 打开 PuTTY 的既有 USB 串口配置（原 COM12，115200、8N1、流控 None），然后按一下 RESET。
3. 保留 `BLOCK4 PART1 CMSIS-RTOS2 LAB`、`PUT`、`GET`、`QUEUE` 以及连续数行 `RTOS` 的日志。

| 日志 | 应观察到的行为 |
|---|---|
| `PUT` | 每隔约 20 ms 投递一条。容量为 3，正常情况下第 7、8、10 条失败。 |
| `GET` | 第 1、2、3、4、5、6、9 条按 FIFO 取出，两次取出相隔约 47 ms。 |
| `QUEUE` | 实验收尾汇总预计 `produced=10 rejected=3 received=7`。该汇总包含 180 ms 后取出的消息。 |
| `RTOS` | 每秒更新，定时器中断数和任务唤醒数每秒各增加约 100，`dropped` 应保持为零。还记录最大采样间隔、互斥锁等待和任务栈最低余量。 |

`PUT waiting` 是生产者投递后马上读到的队列深度。0 ms 时生产者优先级较高，所以可先记录 1，随后消费者在同一 tick 取走样本 1。分析表记录的是该时刻所有动作结束后的深度。

## 任务设置

| 任务 | 触发方式 | CMSIS 优先级 | 栈 |
|---|---|---|---:|
| Producer | `osDelayUntil` 20 ms | AboveNormal | 768 B |
| Consumer | 阻塞等消息，取出后延时 47 ms 模拟处理 | Normal | 768 B |
| TIM5 worker | TIM5 中断每 10 ms 释放一次二值信号量 | High | 768 B |
| Report | `osDelayUntil` 50 ms；摘要每秒输出一次 | BelowNormal | 1536 B |

TIM5 worker 与 Report 使用启用优先级继承的互斥锁，Report 持锁 2 ms 模拟共享外设的事务。板载日志用于核对任务唤醒和排队。真实 IMU、OLED、编码器、导航按 Part 2 单独集成和验收。

## 文件来源

板级启动文件沿用仓库内的 Block 2 工程，Flash 算法由 Keil 设备包提供。第三方目录中保留原始文件版权声明和许可。FreeRTOS 内核及其 CMSIS-RTOS2 适配来自 [Arm CMSIS-FreeRTOS v10.4.6](https://github.com/ARM-software/CMSIS-FreeRTOS/tree/v10.4.6)。API 头文件来自 Arm CMSIS 5.8.0 软件包。
