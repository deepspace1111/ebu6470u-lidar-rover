# Block 3 · 雷达、IMU 与蓝牙遥测

This stage adds C1 lidar scans, MPU6500 relative heading and HC-04 Bluetooth
telemetry. The Python viewer shows scan points and heading together.

Open [Block3_HAL.uvprojx](Block3_HAL.uvprojx) in Keil, select
`Block3_HAL_F446RE`, and rebuild. The firmware is written to
`Build_HAL/Block3_HAL.hex`. Use the board's ST-LINK and the STM32F4xx
512 kB flash algorithm from the installed Keil device pack. The earlier
register-level integrated, VCP and C1 targets are in `Block3_STLink.uvprojx`.

The build uses Arm Compiler 5.06 update 7 and reuses startup, CMSIS and
shared HAL code from [Block 2](../block2-motor-control/README.md). Block 3 adds the
STM32F4 HAL v1.7.13 UART and I²C sources. The local `Drivers/hal_config` enables UART,
I2C, DMA and timer support. C1 uses `HAL_UART_Receive_DMA` and its half/full
completion callbacks. TIM5 uses `HAL_TIM_PeriodElapsedCallback` to schedule IMU
reads, with `HAL_I2C_MemRxCpltCallback` completing each transfer. HC-04 uses
`HAL_UART_Transmit_DMA` and `HAL_UART_TxCpltCallback` to release its frame buffer.
The VCP diagnostics transmitter remains a non-blocking register-level path.

| Role | Implementation | Hardware evidence to collect |
|---|---|---|
| 1 | Integrated target and `viewer.py` | Live relative heading and 2D scan |
| 2 | USART1 and DMA2 Stream2 in `vcp_smoke.c` | HT/TC counts, half interval and processing time |
| 3 | `lidar_scan.c` | Real scan points and stable decoding |
| 4 | TIM5, I2C1 and `imu_heading.c` | 100 Hz target rate, bias calibration and turning test |
| 5 | USART3, DMA1 Stream3 and `telemetry_frame.c` | Completed frames and HC-04 reception |
| 6 | VCP diagnostics and viewer receiver counters | Throughput, gaps and fault recovery |

## Interface assumptions to verify before connecting

- C1: PA9 / D8 MCU TX, PA10 / D2 MCU RX, USART1 at 460800 8N1,
  separate regulated 5 V for the radar and common ground.
- MPU6500: PB8 SCL and PB9 SDA, I2C1 at 100 kHz, 7-bit address 0x68.
  Verify module address and pull-ups to 3.3 V. Keep the sensor still at startup
  for the first 100 successful samples (about one second).
- HC-04: PB10 / D6 MCU TX to module RX, common ground. Check the module
  power and UART configuration before use. Firmware default is 9600 8N1,
  configurable with `BLOCK3_BT_BAUD`. Bluetooth COM is separate from COM12.
- COM12 (ST-LINK VCP) prints diagnostics at 115200 8N1. Leave the car motor
  driver supply off during bench tests.

## Telemetry and bandwidth

The fixed 30-byte frame carries sync B3 5A, a little-endian 16-bit sequence,
signed centidegree heading, flags and count, five slots of angle Q6 and
distance Q2, and a little-endian CRC-16/CCITT-FALSE. Each 50 ms transmission
reports up to five fresh points from a rotating 36-sector cache. At 20 frames/s
the target is 600 B/s, or 62.5% of 9600 baud at 8N1. The display is a sampled
scan, with about 100 transmitted points/s maximum. From `block3-sensor-telemetry`, run
`python -m pip install -r requirements.txt` and `python viewer.py COM14`.
Replace COM14 with your paired Bluetooth COM port if it differs. Use
`--stats-only` for counters without plots.

C1 nominal ingress is 25,000 B/s, or 54.3% of 460800 baud at 8N1. The
2048-byte DMA buffer has two 1024-byte halves. A half fills in about 41 ms
nominally or 22.22 ms at line rate. The firmware copies an inactive half,
checks the deadline, DMA position and event sequence, then parses the copy.
VCP `parsed_Bps` counts accepted halves, so also compare it against the HT/TC
rate and gaps. VCP `half_us` is measured between consecutive interrupts and
`max_parse_us` is the maximum parser time observed since boot. The PC
reports bytes/s, CRC failures and missing sequence numbers. Compare that
with MCU TX completions, busy slots and DMA errors.

## Current verification

- Host parser passed all splits and byte-wise input, 30,000 points, gap
  recovery and filtering cases.
- Host IMU test verified signed conversion, 1 deg/s bias removal and
  integration to 10 degrees. The PC parser read a C-generated telemetry
  frame at all split positions, including CRC recovery and sequence wrap.
- The integrated HAL firmware has been tested on the NUCLEO-F446RE with C1,
  MPU6500 and HC-04. See the [hardware test results](HARDWARE_CHECKLIST.md)
  for the 10-minute stability test, power-cycle recovery and fault test.

## Step 3 fault verification

The normal HAL target reports I²C NACK, bus error, timeout and persistent BUSY
counters, along with C1 RX and HC-04 TX DMA error counters on COM12. The C1
diagnostic line also reports UART overrun, framing and noise errors.

Open [Block3_FaultTest.uvprojx](Block3_FaultTest.uvprojx) and build
`Block3_FaultTest_F446RE` in Keil. After reset the test image runs each
fault once, about 5–27 seconds after startup. Capture COM12 at 115200 8N1
for at least 35 seconds. This image exercises a real I²C NACK using an unused
address, deliberately stalls a real I²C transfer to reach the software
deadline, and injects I²C BERR, C1 UART and C1/HC-04 DMA error codes at the
application's HAL callback. After the test, reflash `Build_HAL/Block3_HAL.hex`
for the live demonstration.

## Dependencies

The Keil projects are included. If you need to regenerate one, run
`python create_smoke_project.py --hal` for the main HAL project or
`python create_smoke_project.py --fault-test` for its diagnostic variant.
Use `python create_smoke_project.py` for the earlier register-level targets.

The additional STM32F4 HAL sources carry [ST's license](Drivers/STM32F4xx_HAL_Driver/LICENSE.md).
The reused driver and CMSIS notices are in [Block 2](../block2-motor-control/README.md#第三方依赖).
