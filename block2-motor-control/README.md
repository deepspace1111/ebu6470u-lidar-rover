# Block 2 · PWM 调速与编码器测速

NUCLEO-F446RE 读取旋钮输入，通过 20 kHz 标称 PWM 调节单侧电机速度。板载 B1 和外接按钮选择方向。程序在换向前暂停驱动约 200 ms，并通过 TIM3 输入捕获计算编码器脉冲的周期、频率、占空比和转速。

## Block 2 接线

| NUCLEO 引脚 | 对端 | 用途 |
| --- | --- | --- |
| PB6（D10） | 驱动板 AIN1 | PWM |
| PB7（CN7 第 21 脚） | 驱动板 AIN2 | 驱动方向输入 |
| PA7（D11） | 驱动板 E1A | 编码器脉冲输入 |
| PA0（A0） | Rotation X3 OT1 | 旋钮输入 |
| PA1（A1） | 外接常开按钮，按下时接地 | 后退 |
| PC13（板载 B1） | 板上按键 | 前进 |
| GND | 驱动板 GND 和旋钮模块 GND | 共地 |

旋钮模块由 NUCLEO 的 3.3 V 供电。上板编译和烧录时保持电机电源关闭。首次试转时架空车轮并将旋钮归零。

## 编译与查看结果

1. 安装 Keil MDK、Arm Compiler 5.06 update 7 和工程配置的 STM32F4xx Device Family Pack。
2. 打开 [Block2_F446RE.uvprojx](MDK-ARM/Block2_F446RE.uvprojx)，选择 `Hardware_F446RE`，执行 **Rebuild**。`LogicTests` 是独立的软件测试目标。
3. 用真实开发板调试时选择板载 ST-LINK，并在 Flash Download 中核对 **STM32F4xx 512 kB Flash** 算法。算法随 Keil 设备包安装。
4. 在 Keil 的 Watch 窗口添加 `g_monitor`，可以查看 ADC、PWM、编码器计数和故障状态。也可用 84 MHz 内核时钟及 ITM Port 0 打开 SWV 输出。

也可以在 `block2-motor-control` 目录下完成两套目标的构建和软件测试。把示例中的路径改成实际安装位置。

```powershell
pwsh -File tools/build.ps1 -All -Keil 'C:\Keil_v5\UV4\UV4.exe'
python -m pip install -r tools/requirements-tests.txt
python tools/run_logic_tests.py
```

## 阶段结果

- 当时实车验证了单侧电机可转动，速度可以随旋钮改变。
- 软件验证覆盖 8,185 项逻辑检查、25 项寄存器初始化检查和 13 项捕获中断处理检查。板内捕获自检采用软件触发。
- Block 2 阶段的实板编码器反馈尚未确认，后来在 Block 4 联调中重新检查双轮信号。

## 第三方依赖

STM32F4 HAL 和 CMSIS 的版权声明保留在源文件中。对应许可证见 [STM32F4 HAL](Drivers/STM32F4xx_HAL_Driver_LICENSE.md)、[CMSIS 与 STM32 器件文件](Drivers/STM32F4xx_License.md)及[设备包组件说明](Drivers/PACK_LICENSE.md)。
