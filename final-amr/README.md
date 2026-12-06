# final-amr — EBU6470U autonomous maze mission

Self-contained implementation of the Sense → Think → Act stack for the EBU6470U
team project: occupancy grid mapping (OGM), scan-to-map ICP, A* global
planning, barrier-aware local control, and the Start → Exit → Start mission
state machine.

Everything lives under `final-amr/`. No file of the original Block2–Block5
projects is modified.

## Layout

```
final-amr/
  firmware/App/Inc, Src     algorithm core plus bare-metal platform layer
  firmware/MDK-ARM          Keil project (target EBU6470U_AMR_F446RE)
  host/sim                  deterministic 5x5 / 70 cm maze simulator
  host/tests                host unit tests for the algorithm core
  PC_Applications           desktop telemetry / command console
  docs                      run book and measured results
```

## Algorithm core

| Module | Responsibility |
| --- | --- |
| `ogm.c` | 72x72 log-odds grid at 5 cm, ray casting, chamfer distance field, frontier search |
| `icp.c` | scan-to-map matching, 8 iterations, closed-form 2-D least squares |
| `astar.c` | A* over a 14 cm navigation grid aligned to the 0.70 m arena cells |
| `dwa.c` | dynamic-window sampling with clearance and heading scoring |
| `mission.c` | odometry + ICP fusion, known-free planning, frontier exploration, gap steering, arrival and return logic |

Two properties matter for the blind maze:

1. **The planner never crosses unknown space.** It routes over cells the map
   already knows to be free; when the exit is not reachable it drives to the
   nearest frontier that shortens the distance to the exit. This is what
   removed the earlier "diagonal through an unseen wall" failures.
2. **The navigation grid is 0.14 m = 0.70/5**, so cell centres land on corridor
   centrelines of the competition arena, and the free graph mirrors the maze
   instead of skimming the walls.

## Firmware behaviour

| Item | Detail |
| --- | --- |
| Loop | bare-metal super loop: IMU 100 Hz, control 20 ms, telemetry 1 s, OLED 4 Hz |
| Sensors | RPLIDAR C1 on USART1 (460800), MPU-6500 on bit-banged I2C1, quadrature encoders on TIM8/TIM2 |
| Actuators | TB6612-style driver, TIM1/TIM3 PWM, PI velocity loop per wheel |
| UI | SSD1306 128x64 status panel, blue user button start/stop, HC-04 Bluetooth link, ST-Link VCP |
| Runtime setup | start cell and exit cell are typed in before a run, so any start/exit pair can be used |

### Command channel

Accepted on both the Bluetooth link (USART3, 9600) and the ST-Link virtual COM
port (USART2, 115200), one command per line:

| Command | Effect |
| --- | --- |
| `GO` | start the mission (refused while an emergency stop is latched) |
| `X` | stop, hold motors, clear a latched emergency stop |
| `R` | re-seat the run at the current pose |
| `S x y` | set the start cell centre in metres and reset the pose there |
| `E x y` | set the exit cell centre in metres |
| `F <m>` | bench: drive a fixed distance at 0.14 m/s and report the travelled length |
| `C` | bench: four 400 ms pulses at ±600 permille, prints L+/L-/R+/R- encoder deltas |
| `K` | toggle the potentiometer speed limit (`knob` telemetry shows raw and permille) |
| `M` | toggle telemetry mirroring to the Bluetooth link |

Telemetry line, once per second:

```
AMR st=TO_EXIT run=1 pose=1.05,1.75,0.02 icp=1 map=214 path=9 scan=24811
    cmd=0.38,0.05 imu=1234/0 lid=482910/412/0 gaps=0 flt=0 rty=0
    fs=0x00 knob=4095/1000 es=0 e1=1 rst=por
```

`fs` is the fault bitmap, `es` the emergency-stop latch, `e1` whether the PA1
stop channel was usable at power-up, `rst` the reset cause. A change of `fs`
also prints a separate `FAULT fs=... was=... es=btn|ext|none` line.

### Platform safety

| Item | Detail |
| --- | --- |
| Potentiometer | ADC1_IN0 on PA0, 20 ms sampling, 20 permille dead band, off at boot, `K` toggles |
| Emergency stop | B1 held 1.5 s, plus optional PA1 normally-open button to GND; latched, `X` clears |
| Watchdog | IWDG, /32 prescaler, reload 2000, 2.0 s nominal; kicked in the super loop and bench loops |
| Faults | bit 0 stop, 1 IMU, 2 LiDAR, 3 mission, 4 knob ADC; reported in `fs` and on the OLED |

Evidence, the derivation of every value and what is still unverified are in
`docs/platform.txt`.

## Build and run the simulator

```powershell
gcc -std=c11 -O2 -Wall -Wextra `
    -I firmware/App/Inc -I host/sim `
    host/sim/run_sim.c host/sim/sim.c `
    firmware/App/Src/ogm.c firmware/App/Src/icp.c firmware/App/Src/astar.c `
    firmware/App/Src/dwa.c firmware/App/Src/mission.c `
    -lm -o host/build/run_sim.exe

host/build/run_sim.exe                     # five random mazes, all start/goal pairs
host/build/run_sim.exe casen 1 0 1 2 3     # trial pair on one random maze, verbose
host/build/run_sim.exe gridv 2             # one maze, all pairs, failures listed
```

## Measured results (host simulator, 60 randomised 5x5 mazes)

| Metric | Value |
| --- | --- |
| Trial pair (0,1) → (2,3) → (0,1), 8 mazes | completed on 8/8, exit 7.6–30.8 s, return 6.6–23.1 s |
| All-pairs sweep, 5 mazes x 216 pairs | 86–91 % completed, median exit ≈ 8 s |
| Collisions | median 0, worst cases still scrape one wall |

The remaining spread is exploration: a blind maze that hides the exit behind
three turns costs the robot a detour, and that detour is what pushes a few
pairs past the 30 s line.

## PC application

`PC_Applications/amr_monitor.py` (tkinter + pyserial, Python 3):

```powershell
pip install pyserial
py -3 PC_Applications/amr_monitor.py
```

It plots the 3.6 m arena, the robot pose and heading, shows state / path length
/ map occupancy / sensor counters, sends `GO`, `X`, `R`, `S x y`, `E x y`, and
can log a run to CSV for the report.

## Hardware integration

1. Wire per `block4-rtos-navigation/wiring.md`: D10/PB6 right PWM, CN7-21/PB7
   right direction, D12/PA6 left PWM, D4/PB5 left direction, E1A PC6 / E1B PC7,
   E2A PA15 / E2B PB3, LiDAR PA9/PA10, IMU and OLED on PB8/PB9, HC-04 on
   PB10/PC11.
2. The potentiometer (PA0) and the external stop button (PA1) are **not** in that
   table. PA0/PA1 come from `block2-motor-control/README.md:12-13`; whether this
   car still carries them is unverified. Keep `K` off and read `e1` before
   trusting either channel.
2. Power the LiDAR from the 5 V rail of the car, not from the ST-Link.
3. Flash with `UV4 -f final-amr/firmware/MDK-ARM/EBU6470U_AMR.uvprojx`.
4. Put the robot on the start cell, send `S x y`, send `E x y`, then `GO`.

## Calibration still to do on the bench

- Wheel base `AMR_WHEEL_BASE_M` (currently 0.160) — drive a 10-turn spin and
  compare the IMU heading with the encoder differential.
- `AMR_LEFT_COUNTS_PER_M` / `AMR_RIGHT_COUNTS_PER_M` — push the robot 1.00 m by
  hand and read the counts, or run `F 0.30` on a free floor and measure with a tape.
- IMU yaw bias — the driver already removes a sampled bias at start-up.
- Potentiometer: with `K` on, turn the knob and watch `knob=` sweep 0..4095.
  No movement means the module is not wired; leave `K` off.
- Emergency stop: hold B1 for 1.5 s, expect `es=1` and `ESTOP  X=CLR` on the
  OLED; `X` must clear it. If `e1=0` at boot, the PA1 channel was ignored.
- Watchdog: after a run, `rst=iwdg` in the telemetry means the previous session
  was reset by the IWDG rather than by the reset button.
