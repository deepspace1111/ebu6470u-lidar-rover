# Block 4 板端接线

下表对应仓库内的实车固件。右轮是驱动 A 与编码器 E1，左轮是驱动 B 与编码器 E2。

| NUCLEO-F446RE | 外设端 | 信号 |
| --- | --- | --- |
| D10 / PB6 | AIN1 | 右轮 PWM |
| CN7-21 / PB7 | AIN2 | 右轮方向 |
| D12 / PA6 | BIN1 | 左轮 PWM |
| D4 / PB5 | BIN2 | 左轮方向 |
| CN10-4 / PC6，D9 / PC7 | E1A、E1B | 右轮编码器 |
| CN7-17 / PA15，D3 / PB3 | E2A、E2B | 左轮编码器 |
| D2 / PA10，D8 / PA9 | C1 TX、RX | 雷达 USART1，460800 bit/s |
| CN7-2 / PC11，D6 / PB10 | HC-04 TXD、RXD | 蓝牙 USART3，9600 bit/s |
| D15 / PB8，D14 / PB9 | IMU 和 OLED 的 SCL、SDA | 共用 I²C1，IMU 地址 0x68，OLED 地址 0x3C |

测试车辆曾出现左轮上电瞬转。修复或更换主板引脚后，现场确认瞬转消失。源码保留表中的引脚配置，维修后实际改动的针脚尚未单独补录。

系统共地。断开电池和 USB 后改线或切换供电。烧录时使用 U5V 和 ST-LINK USB，保持驱动板电源关闭。脱机演示按实车已经确认的稳压 5 V 及 E5V 接法供电。首次上电保持两轮架空，等 OLED 显示 `REAL DISARMED`，检查两轮静止后再落地。
