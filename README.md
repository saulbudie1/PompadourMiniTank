<<<<<<< HEAD
# Calibur Team 3 · DarkSTD Infantry Firmware

Firmware for the Team 3 RoboMaster Infantry (Standard) robot, built for the NUS Calibur Robotics **DarkNUS junior programme**. It runs on the DJI Development Board Type C (STM32F407IGH6) under FreeRTOS and drives an omni-wheel chassis (45° X), a two-axis GM6020 gimbal, a 17 mm friction-wheel launcher, the DR16/DT7 remote, the RoboMaster referee system and an optional mini-PC link.

The code is the **DarkSTD** base provided by the programme. Our job in the junior programme is to finish the eight marked `todo:` items, tune the robot, review the base code, and report what we find. This README documents how the whole thing fits together, how to build and run it, what we have found so far, and what is still open.

> **Status (16 Nov 2026):** the gimbal works and is tuned on the robot. On the 14 Nov bench the pitch output was found to be backwards and was fixed, the pitch got a two-term gravity feedforward, the Dev Board C (the pitch IMU) was refixed, and pitch was tuned to 0-10 % overshoot. Yaw is usable on interim gains. The chassis front moved to `YAW_CENTER 6848`, and the flywheels were confirmed at speed. These went into `main` as PRs #51-#54, together with a yaw gyro brake and target-velocity/friction feedforward (both off until tuned) and the bench GUI fixes. Open: the **feeder motor fails C610 calibration** (hardware), chassis-follow tuning (T7), top speed (T2), and tuning the new gimbal terms. See [Bench findings, 14 Nov](#bench-findings-14-nov-2026) and [TODO](#todo).
>
> **Earlier status (30 Oct 2026):** the firmware builds in CI. Merged: the speed/angle PID, the referee 0x0202 case, the whole spinspin feature set (phases 0 to 3), the launcher switch logic (todo 6), todo 8 part 1 (DM-S3519 chassis on DM3520 drivers, PR #19), and the referee, launcher, CAN-fault and FreeRTOS fixes in PRs #12-#16 and #20-#26. The first bench session with a real referee (PM02 + MC02, offline) was on 29 Oct; see [Wiring rules from the 29 Oct bench](#wiring-rules-from-the-29-oct-bench). The chassis has not driven yet: bench steps B1-B7 passed on blocks on 30 Oct, and B8-B10 are open (B8 has since been answered: ±16384 = ±20 A, 16 Nov). Gain tuning (todo 3) is open, and `REF_POWER_LIM` is still off. See [TODO](#todo).

**Authored by Team 3: Mark, Bjorn, Jun Jie, Jia He, Azka and Shuhe.**

---

## Contents

1. [What it does](#what-it-does)
2. [Hardware](#hardware)
3. [Architecture](#architecture)
4. [Repository layout](#repository-layout)
5. [Configuration](#configuration)
6. [Spinspin](#spinspin)
7. [Getting started](#getting-started)
8. [Testing and CI](#testing-and-ci)
9. [Using the robot](#using-the-robot)
10. [Debugging](#debugging)
11. [Findings](#findings)
12. [TODO](#todo)
13. [References](#references)
14. [Credits](#credits)

---

## What it does

| Subsystem | What the firmware does |
|---|---|
| **Chassis** | Four omni wheels in a 45° X (mecanum tables kept as alternatives). Stick or WASD input is rotated by the yaw-motor angle, so "forward" means forward for the gimbal, not the chassis. Acceleration is ramped, the rotation rate is capped, and a chassis-follow PID turns the body back under the gimbal. A spin mode ("spinspin") rotates the chassis continuously while the gimbal stays stabilised; see [Spinspin](#spinspin). |
| **Gimbal** | GM6020 yaw and pitch. Yaw is IMU-stabilised: operator input is added to a remaining-world-yaw-error term (`delta_yaw`), and each control tick subtracts the yaw the IMU says the body already turned. Pitch is clamped to the configured angle limits. Both axes run one PID on the IMU angle, plus: a pitch gravity feedforward $a\cos\theta + b\sin\theta$ (`PITCH_GRAVITY_FF_COS/_SIN`), gyro-rate brakes (`PITCH_GYRO_KD`, `YAW_GYRO_KD`, optional low-pass), and target-velocity / pitch friction feedforward from the stick or mouse rate (`*_VEL_FF`, `PITCH_FRICTION_FF`). The pitch motor's sign is mapped by `PITCH_MOTOR_DIR` (-1 on this robot). Access to the targets is guarded by two semaphores. |
| **Launcher** | Two M3508 friction wheels (no gearbox) and an M2006 feeder. The wheels run at a setpoint derived from the projectile speed. The feeder only turns while firing **and** both wheels are within `LAUNCHER_MARGIN` rpm of target and of each other. The feeder detects jams from torque and speed and reverses to clear them. Overheat protection limits shots using barrel heat from the referee. |
| **Remote / input** | DR16 receiver on DBUS (USART3, DMA). Three control modes: remote sticks, keyboard and mouse, and single-board computer (SBC, compiled out by default). Mode is changed with the side dial while the right switch is in its shutdown position. |
| **Referee** | USART6 with DMA and idle-line detection feeds a byte-level frame parser (SOF, length, sequence, CRC8, command ID, data, CRC16). The referee task copies decoded frames into typed structs. A HUD task draws crosshair, spin and aimbot indicators, pitch ticks, team HP, motor faults and feeder state onto the operator client. |
| **Mini-PC link** | USB CDC. Framing is `0x7F`, a packet ID, then a fixed-length payload per ID. Inbound IDs: chassis speed, gimbal command, firing command, dummy, surveil command, aim command, is-navigating. Outbound: robot state and gimbal status (gimbal status at 50 Hz). |
| **Health and feedback** | `error_handler_task` watches every motor and exposes `g_motor_fault` (one bit per motor). The buzzer task plays error and mode tones: two low beeps (440 Hz) = remote mode, two high beeps (880 Hz) = keyboard mode, rising 440-660-880 Hz = SBC mode. Shift + Ctrl held for 5 s with the right switch in shutdown resets the MCU. |

Supported motor types (in `motor_config.h`): GM6020, M2006, M3508 (with and without gearbox, plus step and angle variants), LK MG5010E / 4005, and Damiao DM4310 and DM8009 (MIT mode and DJI 1-to-4 mode). The active config in this repository uses DM-S3519 on DM3520 drivers (chassis, `TYPE_DM3519_DJI_MODE`, todo 8), M3508 (flywheels), M2006 (feeder) and GM6020 (pitch, yaw).

---

## Hardware

| Item | Role |
|---|---|
| DJI Development Board Type C (STM32F407IGH6, 168 MHz) | Main controller |
| C620 ESC + M3508 | Two flywheels |
| DM3520 driver + DM-S3519 | Four chassis wheels (Damiao 1-to-4 firmware V6641, C620-compatible frames; todo 8) |
| C610 ESC + M2006 | Feeder |
| GM6020 | Gimbal pitch and yaw |
| DR16 receiver + DT7 transmitter | Remote control |
| Referee system (PMM, SMM, VTM) | Power, shooter and client link |
| Mini PC / SBC (optional) | Auto-aim and navigation over USB CDC |

### CAN bus map (from `darknus_2026_config.h`)

| Bus | Device | ID |
|---|---|---|
| CAN1 | Right flywheel | 1 |
| CAN1 | Feeder | 2 |
| CAN1 | Left flywheel | 3 |
| CAN1 | Pitch (GM6020) | 4 |
| CAN2 | Yaw (GM6020) | 1 |
| CAN2 | Chassis DM3520 drivers: BR / FR / FL / BL | 1 / 2 / 3 / 4 |

The chassis `*_MOTOR_ID` defines are array indices (driver CAN ID minus one), not the ESC IDs themselves. The feeder is packed into the same CAN frame as the flywheels, so both must be on the same bus. Do not give two GM6020s the same ID, and keep ESC IDs at 1–4 on a bus that also carries GM6020s.

### Peripheral map

| Peripheral | Use |
|---|---|
| USART3 (100000 baud, even parity, DMA) | DR16 DBUS |
| USART6 (DMA + idle line) | Referee system |
| USB OTG FS (CDC) | Mini-PC link |
| CAN1, CAN2 | Motors |
| SPI1 | Onboard IMU |
| 1 MHz hardware timer | Microsecond clock used for PID `dt` (`TIMER_FREQ 1000000`) |

### Wiring rules from the 29 Oct bench

These were found on the bench with a Dev Board C, four DM3520 drivers on an ESC Center Board 2, a PM02 and an MC02 in Offline Mode, and an ST-Link V2 clone. The logs and the full write-up are on the `bench/2026-10-29` branch (`bench/2026-10-29/RESULTS.md`).

- **CAN_H and CAN_L must be crossed exactly once between the Dev Board C and the DM3520 bus.**
  - With straight leads the board received nothing and none of its frames were acknowledged (CAN ESR: ACK error).
  - With the two wires of the 2-pin CAN1 lead swapped, it received the drivers at once.
  - Two boards, two centre boards, two leads and the firmware were all ruled out.
  - The slip-ring PCB and every lead in between must add up to exactly one H/L cross. Put it on the PCB or in one lead, and write down which.
  - On the 4-pin CAN2 lead, cross only the CAN pair (pins 3 and 4), never 5 V and GND. Confirmed on 30 Oct: through a 4-pin lead crossed this way, the board received all four chassis drivers on CAN2 (Test A, finding 8a).
  - **Which side's pinout differs (the DM3520 plug, the DJI convention, or these particular leads) is to be confirmed with a multimeter.** No lead was buzzed on the day.
- **The referee UART lead must be crossed: PM02 Tx → board RX.**
  - A straight lead (middle pin to middle pin) passed nothing. Swapping Rx and Tx at the PM02 end (G untouched) worked.
  - Use the PM02's "Rx Tx G" student serial port next to the M8 connectors, not the one beside the XT60.
- **Offline referee values** (MC02 in Offline Mode on Red 3, no server):
  - `robot_id` 3, level 1, HP 200/200, barrel cooling 40, heat limit 240, chassis power limit 80, all three PM outputs on, barrel heat 0, and **`buffer_energy` 0**.
  - The 0x0201 and 0x0202 frames still arrive, at 9.74 Hz each.
  - Because the buffer reads 0, turning on `REF_POWER_LIM` offline holds the chassis at `BUFFER_MIN` (25 %) of its current (finding 1).
- **ST-Link clone:**
  - Battery on before the USB goes in; USB out before the battery goes off.
  - Leave its 3.3 V pin unconnected: on the clone it is an output.
  - Use a firm, direct USB port. The link dropped several times during logging.
- **Changing the MC02 robot ID power-cycles the whole robot** (the PMM cuts its outputs). Unplug the ST-Link USB before changing it.

---

## Architecture

### Layers

```mermaid
flowchart TB
    subgraph Inputs
        RC[DR16 / DT7<br/>USART3 DMA]
        REF[Referee<br/>USART6 DMA]
        USB[Mini PC<br/>USB CDC]
        IMU[IMU<br/>SPI1]
        CANRX[Motor feedback<br/>CAN1 / CAN2]
    end

    subgraph BSP["Core/BSP: hardware drivers"]
        B1[bsp_dbus_input]
        B2[bsp_referee, bsp_usart]
        B3[bsp_can, bsp_imu, bsp_led, bsp_buzzer, bsp_micros_timer]
    end

    subgraph Utils["Core/utils: device logic and algorithms"]
        U1[can_msg_processor]
        U2[motor_control, motor_config]
        U3[control_remote / control_keyboard / control_sbc]
        U4[mahony_filter]
        U5[spin_logic<br/>pure functions]
    end

    subgraph Tasks["Core/Tasks: FreeRTOS tasks"]
        T1[control_input_task]
        T2[movement_control_task]
        T3[gimbal_control_task]
        T4[launcher_control_task]
        T5[referee_processing_task]
        T6[imu_processing_task]
        T7[usb_task / UsbParser]
        T8[hud_new_task]
        T9[error_handler_task, buzzing_task]
    end

    CFG[Core/robot_config<br/>darknus_2026_config.h, darknus_2026_spin.h, darknus_2026_hud.h, robot_config.h]

    RC --> B1 --> T1
    REF --> B2 --> T5
    USB --> T7
    IMU --> B3 --> T6
    CANRX --> B3 --> U1
    T1 --> U3 --> T2 & T3 & T4
    T1 --> U5
    T5 --> T2 & T4 & T8
    T6 --> T3
    T2 & T3 & T4 --> U2 --> B3
    CFG -.-> T1 & T2 & T3 & T4 & T5
```

Data moves through shared structs, not a message bus. The input task writes `chassis_ctrl_data`, `gimbal_ctrl_data` and `launcher_ctrl_data`. The control tasks read those structs at their own rate, run PID, and write the motor `output` fields. Each control task then packs the outputs into CAN frames.

### Start-up

1. `main()` initialises the HAL, clocks and peripherals, starts the 1 MHz timer, then starts the FreeRTOS scheduler.
2. `MX_FREERTOS_Init()` creates `master_task` (priority 12) and the CubeMX default task. The default task only calls `MX_USB_DEVICE_Init()` and then terminates, so USB CDC enumerates after the scheduler starts.
3. `master_task` calls `system_init()`, waits one second, creates the buzzer queue and the two gimbal semaphores, then creates every other task.

### Tasks

| Task | Priority | Period | Notes |
|---|---|---|---|
| `IMU_task` | 13 | on IMU data | Produces `imu_heading` (yaw, pitch, roll, gyro) |
| `master_task` | 12 | 1 s idle loop | Creates the other tasks |
| `UsbParser` | 12 | polled, 1 ms idle | Parses USB frames, sends state and 50 Hz gimbal status |
| `error_handler_task` | 9 | 1 s check, 5 s report | Updates `g_motor_fault`, drives buzzer patterns |
| `gimbal_task` | 7 | 2 ms (`GIMBAL_DELAY`) | Yaw and pitch loops |
| `new_hud_task` | 5 | continuous | Draws the client HUD once the robot ID is known |
| `RC_task` | 4 | 5 ms (`CONTROL_DELAY`) | Waits for a DBUS notification (200 ms timeout), dispatches by control mode |
| `chassis_task` | 4 | 5 ms (`CHASSIS_DELAY`) | Wheel kinematics, ramps, wheel PID |
| `launcher_task` | 4 | 5 ms (`LAUNCHER_DELAY`) | Flywheel and feeder state machines |
| `referee_task` | 2 | on UART idle (1 s timeout) | Frame parsing and struct copy-out |
| `buzzer_task` | 1 | queue driven | Tones and error patterns |
| `INS_task` | 4 | 5 ms | **Sentry builds only** (`#ifdef SENTRY`); not created on this Infantry build |

The FreeRTOS tick is 1 kHz, so the periods above are exact multiples of the tick.

### Control flow per subsystem

**Chassis.** The wheel speed command is built from normalised inputs where $1.0$ equals `CHASSIS_MAX_RPM`: 8353 rotor rpm for the DM-S3519 wheels (9000 for M3508). With the 19.2:1 gearbox ($G = 3591/187$) and a wheel circumference $C = 0.4775$ m:

$$
v = \frac{n_{\text{rotor}}}{G}\cdot\frac{C}{60} \quad\Rightarrow\quad 1.0 \;\hat{=}\; 8353\ \text{rpm} \;\hat{=}\; 435\ \text{rpm (output)} \;\hat{=}\; 3.46\ \text{m/s}
$$

`MAX_SPEED` (0.34) plus `CHASSIS_SPEED_BOOST` (0.15, only when spin is off) gives about 1.70 m/s for normal driving. With the omni wheels (154 mm, `WHEEL_CIRC` 48.38 cm) 1.0 is 3.51 m/s, so normal driving is about 1.72 m/s; the translation multipliers are $1/\sqrt{2}$ (`OMNI_T`), so these are chassis speeds. In the 45° mecanum mount the multipliers are $\sqrt{2}$ (`MECANUM_45_T`) and the physical top speed is $3.46/\sqrt{2} = 2.45$ m/s. `MAX_ACCEL` is in normalised units per second and is applied through `spin_ramp()` each 5 ms cycle. The wheel current limit is `CHASSIS_MAX_CURRENT` multiplied by `wheel_buffer_limit`, which comes from the referee power buffer when `REF_POWER_LIM` is enabled.

**Gimbal.** With `GIMBAL_MODE 1` the yaw loop keeps a remaining-error term:

$$
\Delta\psi_{k} = \Delta\psi_{k-1} - (\psi^{\text{IMU}}_{k} - \psi^{\text{IMU}}_{k-1}) + u_{\text{operator}}, \qquad \Delta\psi \in [-\pi, \pi]
$$

The result goes into `speed_pid` and out to the GM6020 as a voltage command. Using an increment instead of an absolute target avoids the $\pm\pi$ wrap problem and gives anti-windup when the turret is blocked.

**Launcher.** The flywheel setpoint is $n = v_{\text{proj}} \times k$ with $v_{\text{proj}} = 20.5$ m/s and $k = 310$ rpm per m/s, which gives $6355$ rpm. The flywheels idle at `FRICTION_SB_SPIN` (50 % of that) in standby. The flywheel state machine is `STANDBY → FIRING → CLEARING`, and the feeder has its own states (standby, spin-up, step, jam, overheat, firing, and so on) defined in `typedefs.h`.

---

## Repository layout

```
Calibur_Team3/
├── README.md
├── CLAUDE.md                     Notes for Claude Code (todos 3-8 are learning exercises)
├── .github/workflows/build.yml   CI: cross-build the firmware, run the host tests
├── docs/SPINSPIN_SPEC.md         Design spec for the spinspin feature set
├── tests/                        Host (PC gcc) tests for spin_logic.c; `make -C tests test`
├── tools/ci_build.sh             Headless cross-build mirroring the CubeIDE Debug config
└── darkstd/                      STM32CubeIDE project
    ├── darkstd.ioc               CubeMX configuration
    ├── MOTOR_CONVERSION.md       Notes for the M3508 → Damiao exercise (todo 8)
    ├── STM32F407IGHX_FLASH.ld    Linker script used by CI and CubeIDE
    ├── .project / .cproject      CubeIDE project and build settings
    ├── Core/
    │   ├── Src, Inc              CubeMX-generated code (main.c, freertos.c, can.c, usart.c, ...)
    │   ├── Startup/              startup_stm32f407ighx.s
    │   ├── BSP/                  Drivers: CAN, UART/DBUS, referee, IMU, LED, buzzer, µs timer
    │   ├── utils/                motor_control (PID), motor_config, CAN parsing,
    │   │                         control_remote / keyboard / sbc, spin_logic, filters, typedefs.h
    │   ├── Tasks/                FreeRTOS tasks (see table above)
    │   └── robot_config/         darknus_2026_config.h, darknus_2026_spin.h,
    │                             darknus_2026_hud.h, robot_config.h
    ├── Drivers/                  STM32 HAL / CMSIS
    ├── Middlewares/              FreeRTOS, ST USB device library
    └── USB_DEVICE/               CubeMX USB CDC glue
```

---

## Configuration

Everything robot-specific lives in a handful of headers.

- `Core/robot_config/robot_config.h` includes the active robot config and holds common defaults (control mode, key bit masks, motor timeouts, remote limits).
- `Core/robot_config/darknus_2026_config.h` holds motor IDs and buses, PID gains, speed scales, wheel layout, launcher parameters and feature switches. It includes the two headers below.
- `Core/robot_config/darknus_2026_spin.h` holds every `SPIN_*` and `YAW_FF_*` setting. It contains plain `#define`s only (no HAL or FreeRTOS includes) so the host tests can compile `spin_logic.c` with the PC's gcc. Each define is wrapped in `#ifndef` so tests can override it with `-D`.
- `Core/robot_config/darknus_2026_hud.h` holds the HUD layout settings.

### Switches worth knowing

| Define | Current value | Effect |
|---|---|---|
| `CONTROL_DEFAULT` | `REMOTE_CTRL_MODE` | Startup control mode (`KEYBOARD_CTRL_MODE`, `SBC_CTRL_MODE` are the others) |
| `GIMBAL_MODE` | `1` | `1` = IMU control, `0` = encoder angle control |
| `REF_POWER_LIM` | commented out | Enables referee-buffer chassis current limiting |
| `OVERHEAT_PROTECTION` | on | Limits shots from referee barrel heat |
| `MOTOR_ONLINE_CHECK` | `-1` | `1` beeps on every fault (use for matches), `0` beeps every 3 s, `-1` silent |
| `FRICTION_SB_SPIN_ON` | `2` | `0` off, `1` spin only in competition, `2` always spin at standby |
| `CHASSIS_CAN_SPINSPIN` | on | Enables the spin toggle on the keyboard |
| `WHEELS_OMNI` | default | Wheel layout (45 degree X mount, omni wheels, `OMNI_R`). Alternatives: `WHEELS_MECANUM_45`, `WHEELS_MECANUM_RECT` (exactly one; override with `-D`) |
| `CHASSIS_MOTOR_TYPE` | `TYPE_DM3519_DJI_MODE` | Chassis wheels: DM-S3519 on DM3520 drivers. `TYPE_M3508` only keeps the C620 path compiling (see `darkstd/MOTOR_CONVERSION.md`) |
| `PITCH_SINGLE_PID_LOOP`, `YAW_SINGLE_PID_LOOP` | defined | Use one speed-PID loop per gimbal axis instead of the cascade |
| `HAS_SBC` | not defined | Compiles in SBC (mini-PC) control mode |
| `SENTRY` | not defined | Compiles in `INS_task` and sentry-only paths |
| `ANGLE_FEEDER`, `ACTIVE_GUIDANCE` | not defined | Alternative launcher paths |
| `PITCH_MOTOR_DIR` | `-1` | Maps the pitch controller output ("+ = barrel up") to GM6020 voltage. On this robot positive voltage moves the barrel **down** (measured 14 Nov, PR #51) |
| `PITCH_ENC_LIMITS` | commented out | Encoder-based pitch clamp (PR #50). `PITCH_ENC_SIGN` is -1 (measured); `PITCH_ENC_MIN/MAX` are placeholders until re-measured with `PITCH_CENTER 1087` |

### Gimbal values (tuned on the robot, 14 Nov 2026)

Pitch and yaw each run `speed_pid` on the IMU angle error (`PITCH_SINGLE_PID_LOOP`, `YAW_SINGLE_PID_LOOP`). These are the values in `darknus_2026_config.h` since PR #51.

| Axis | Setting | Value | Notes |
|---|---|---|---|
| Pitch | `PITCHRPM_KP` / `KI` / `KD` | 50000 / 30000 / 0 | The brake is the gyro term, not KD |
| Pitch | `PITCHRPM_INT_MAX`, `PITCH_MAX_CURRENT` | 4000, 20000 | |
| Pitch | `PITCH_GYRO_KD` | 3500 | Gyro-rate brake (PR #49) |
| Pitch | `PITCH_GRAVITY_FF_COS` / `_SIN` | 9850 / -8260 | $u_{ff} = 9850\cos\theta - 8260\sin\theta$, fitted from 40 rest holds after the Dev Board C was refixed. Re-fit if the board, the counterweight or the barrel changes |
| Pitch | `PITCH_CENTER`, `PITCH_MAX_ANG`, `PITCH_MIN_ANG` | 1087, 0.686, -0.35 rad | Limits from the GUI's T6 step a |
| Yaw | `YAWRPM_KP` / `KI` / `KD` | 10000 / 0 / 1500 | Interim. KP is JiaHe's 14 Nov value (PR #56), a compromise between the gimbal alone and with the chassis turning. Plain KD above ~1500 buzzes at 500 Hz |
| Yaw | `YAWRPM_INT_MAX`, `YAW_D_LPF_TAU` | 1000, 0.02 s | D low-pass |
| Both | `REMOTE_YAW_SPEED`, `REMOTE_PITCH_SPEED` | 0.043, 0.020 | Rad per DR16 frame: full stick ≈ value × 70 rad/s (yaw 3.0, pitch 1.4) |
| Both | `MOUSE_X_SENSITIVITY`, `MOUSE_Y_SENSITIVITY` | `700 *` / `750 *` the stick speed | = 30 / +15. The mouse pitch sign is not verified yet (T4) |
| Chassis | `YAW_CENTER` | 6848 | Front = a flat side. With the old 2690 the robot drove reversed relative to the barrel |

New live-tunable terms, all **0 by default** so the robot behaves as tuned above until they are set:

| Term | PR | What it does | Start point when tuning |
|---|---|---|---|
| `YAW_GYRO_KD` | #53 | Yaw brake $-K_g\,\omega_g$ on the world-vertical gyro rate (manual path only) | Yaw KD → 0, then steps of 300 until sweeps stop bouncing |
| `PITCH_GYRO_LPF_TAU`, `YAW_GYRO_LPF_TAU` | #53 | Low-pass on the gyro used by each brake (s) | Only if flywheel spin-up shakes the pitch |
| `PITCH_FRICTION_FF` | #54 | Push in the direction of the target rate (smooth sign, `PITCH_FRICTION_W0` 0.05 rad/s) | 0 → 3000 in steps of 500 (breakaway measured 2500-3500) |
| `PITCH_VEL_FF`, `YAW_VEL_FF` | #54 | Push proportional to the stick/mouse target rate (counts per rad/s) | ≈ `PITCH_GYRO_KD` (3500); ≈ `yaw_gyro_kd` + 960 |

A gyro brake also resists commanded motion: at a steady target rate $\omega$ the P term has to hold a lag of $e \approx (c + K_g)\,\omega / K_P$ (yaw ≈ 0.6 rad at $K_g$ 2200, 3 rad/s, KP 15000). The velocity feedforward cancels it, so tune the two together.

### Setting up the wheel directions

Drive pure forward and fix the `*_VY_MULT` signs, then pure sideways for `*_VX_MULT`, then pure rotation for `*_YAW_MULT`. Fix follow-direction problems in `chassis_center_yaw()` rather than in the `*_YAW_MULT` defines, because those are shared with spinspin.

### Motor health bits

`g_motor_fault` sets one bit per motor when no feedback has arrived for over a second:

| Bit | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|---|
| Motor | FR | FL | BL | BR | L flywheel | R flywheel | Feeder | Pitch | Yaw |

For example `g_motor_fault = 272` is bits 8 and 4: yaw and left flywheel.

---

## Spinspin

Spinspin rotates the chassis continuously so armour plates do not stay pointed at one enemy, while the gimbal stays stabilised on the target. It was built in four phases (design: [`docs/SPINSPIN_SPEC.md`](docs/SPINSPIN_SPEC.md)) and covers todos 4 and 5.

| Phase | Content |
|---|---|
| 0 | Infrastructure: `spin_logic.c/.h` (pure functions, no HAL), `darknus_2026_spin.h`, host tests, CI |
| 1 | Todos 4 and 5: remote side-dial spin and keyboard Q/E spin |
| 2 | Making spin usable: spin-down ramp (`CHASSIS_YAW_BRAKE`), translation brake ramp, interlocks, optional gimbal chassis-rate feedforward (`YAW_FF_*`) and drift lead (`SPIN_ANGLE_LEAD`) |
| 3 | Optional features, each off by default (below) |

**Interlocks.** Spin owns the chassis yaw only when the gimbal is enabled, `GIMBAL_MODE` is 1 (IMU), and the yaw motor is online. `spin_dbg.interlock_bits` reports which condition is missing (`SPIN_LOCK_GIMBAL_OFF`, `SPIN_LOCK_NOT_IMU`, `SPIN_LOCK_YAW_OFFLINE`). The dial must be seen centred once after the chassis is enabled before it can start a spin (`armed`).

**Phase 3 switches** (uncomment in `darknus_2026_spin.h`):

| Define | Effect |
|---|---|
| `SPIN_KB_MAP` | Keyboard: Shift = full spin, Ctrl = slow patrol (`SPIN_KB_PATROL`), C = variable spin on/off |
| `SPIN_PRIORITY_DESAT` | When a wheel saturates, scale translation and keep the spin rate |
| `SPIN_DIAL_ANY_SWITCH` | Dial spins in every left-switch position |
| `SPIN_VARIABLE_ENABLE` | Random spin rate between `SPIN_VAR_MIN` and `SPIN_VAR_MAX`, new value every `SPIN_VAR_T_MIN_MS` to `SPIN_VAR_T_MAX_MS` |
| `SPIN_POWER_AWARE` | Lowers the spin cap as referee buffer energy drops (full at `SPIN_PWR_Z_FULL`, floor at `SPIN_PWR_Z_MIN`); uses the floor if no 0x0202 frame for `SPIN_PWR_STALE_MS` |
| `SPIN_AUTO_ON_HIT` | Spins for `SPIN_HIT_MS` after a projectile hit (0x0206) |
| `SPIN_EXIT_NEAREST_FACE` | After a spin, follow to the nearest $\pi/2$ face instead of 0. Needs mechanical sign-off |
| `YAW_FF_ENABLE` | Gimbal chassis-rate feedforward (`YAW_FF_GAIN` is 0 until fitted on the bench) |
| `BENCH_NO_MOTORS` | Yaw motor treated as online with $\theta = 0$. **Never for a match** |

**Every value in `darknus_2026_spin.h` is a safe default, not a tuned one.** First power-on uses `SPIN_RATE_MAX 0.20`. Direction (`SPIN_DIRECTION`, `SPIN_DIAL_INVERT`, `YAW_REL_SIGN`) and the rate cap are set by on-robot tests; the comment on each line names the test.

**The spin cap is live.** The cap the firmware uses is the variable `g_spin_rate_max` (normalised, defined in `movement_control_task.c`); `SPIN_RATE_MAX` is only its boot value. Write it from the debugger (Live Expressions) or the bench GUI Tune tab (once `tools/bench3` has a row for it) to step the cap while the robot runs; the change is lost on reset. It sets the full-dial rate, the keyboard Q rate (`SPIN_KB_FRAC` × cap), the `SPIN_KB_MAP` Shift and Ctrl rates, the hit spin and the `SPIN_POWER_AWARE` cap, and limits the chassis yaw while spinning. `spin_rate_cap()` reads 0, a negative value or NaN as no spin (there is no fallback to `SPIN_RATE_MAX`) and anything above `SPIN_RATE_HARD_MAX` (2.2, about 1/`OMNI_K`, where a wheel saturates on spin alone) as `SPIN_RATE_HARD_MAX`.

---

## Getting started

### Prerequisites

- **STM32CubeIDE** (the project uses the managed build; there is no Makefile or CMake)
- An **ST-LINK** probe (SWD) wired to the Type C board
- 24 V battery and the power chain for the board and ESCs. Do not run the motors from the probe.
- Git

The build defines `USE_HAL_DRIVER`, `DEBUG`, `STM32F407xx` and `USE_FULL_LL_DRIVER`, and uses the hard-float ABI for the Cortex-M4 FPU (`-mfpu=fpv4-sp-d16 -mfloat-abi=hard`). CI cross-compiles and links the project with `arm-none-eabi-gcc` using those flags (see [Testing and CI](#testing-and-ci)).

### Clone and import

```bash
git clone https://github.com/Darknest-Team3/Calibur_Team3.git   # private: you need access to the Darknest-Team3 organisation
```

In STM32CubeIDE: **File → Import → General → Existing Projects into Workspace**, select the `darkstd` folder, and finish. Do not tick "Copy projects into workspace" if you want git to track your edits in place.

### Build

1. Select the project and choose the **Debug** build configuration.
2. **Project → Build Project** (or `Ctrl+B`). The output is `Debug/darkstd.elf`.

If the build reports missing include paths, the `.cproject` still carries a few stale paths from other machines (for example `System/BRoCo/...` and an absolute `STM32Cube/Repository` path). Make sure your CubeIDE has the STM32F4 firmware package installed and let it re-resolve the HAL paths. See [Findings](#findings).

### Flash and debug

1. Power the board and connect the ST-LINK.
2. Use the debug launch configuration (ST-LINK GDB server, SWD, **connect under reset**, program `Debug/darkstd.elf`).
3. Run. The firmware stops at `main` first, then press resume.

`STOP_WATCHDOG` should be enabled in the debug config, otherwise a watchdog can reset the MCU while you are halted at a breakpoint.

### Bench tests: what the names mean

When Mark says "Test A", "B5", "D2" or "L3", look it up in **[`docs/BENCH_TESTS.md`](docs/BENCH_TESTS.md)**. It explains every bench test we have run or plan to run, how to do each one, the pass criteria, the safety rules, how to read `g_motor_fault`, and the results so far.

| Name | What it checks |
|---|---|
| Test A | A motor going offline sets only its own `g_motor_fault` bit (PR #16) |
| Test B | Referee link rate, duplicates and recovery with the real referee (PR #15) |
| B1 to B10 | Todo 8 chassis steps: feedback, wheel map, byte order, direction, CAN loss, shutdown, top speed, `Imax`, wheel hand and signs, `MECANUM_45_R` |
| D1 to D5 | Motor directions: flywheels, feeder, pitch, yaw |
| L1 to L6 | Launcher checks with the real launcher code (no projectiles) |
| A1 to A4 | Board-only checks of open PRs (#29, #30), cold vs warm gyro, battery voltage |

### First bench power-up checklist

Do this **with the wheels off the ground and the flywheels unloaded**.

1. Power the robot with the right switch in its **shutdown** position. Nothing should move.
2. Confirm `g_motor_fault` reads `0` in the debugger. If a bit is set, check that motor's CAN ID, bus and wiring, including the CAN_H/CAN_L cross (see [Wiring rules](#wiring-rules-from-the-29-oct-bench)). If every bit on a bus is set, suspect the cross first.
3. Check the remote: all sticks centred, no stick value above ±50 at start-up. The input task re-starts the DBUS DMA until frames are aligned and beeps while it waits.
4. Choose the control mode with the side dial (right switch still in shutdown).
5. Move the right switch out of shutdown. The gimbal enables. Move the right stick and confirm both axes move the right way and stabilise.
6. Enable the chassis (right switch at its all-on position). Drive pure forward, then pure sideways, then rotate, and fix wheel signs as described above.
7. Test the launcher last, with the barrel pointed somewhere safe and no projectiles loaded.

**Safety note.** In keyboard mode the launcher follows the left switch (finding 17, PR #31): down = off, middle = flywheels at standby speed (`FRICTION_SB_SPIN_ON 2` is 50 %), up = the left mouse button fires. So in keyboard mode, left switch up plus a mouse click fires: pilots must know the left switch has to be **up** to fire from the keyboard. Treat the flywheels as live whenever the left switch is out of down.

---

## Testing and CI

**Host tests.** The spin maths lives in `darkstd/Core/utils/Src/spin_logic.c` with no hardware dependencies, so it is tested on a PC with plain `gcc` (C99, `-Wall -Wextra -Werror`):

```bash
make -C tests test     # build and run every test
make -C tests clean
```

The suite has unit tests (`test_spin_logic`, `test_spin_invert`, `test_spin_phase2`, one per phase 3 feature) and two simulations (`sim_gimbal`, `sim_drift`). Tests that need different config values get their own `-D` flags in `tests/Makefile`. These tests do **not** touch the hardware tasks, so passing them says nothing about wheel signs, gains or CAN.

**Headless firmware build.** `tools/ci_build.sh` cross-builds `darkstd` with the same flags as the CubeIDE Debug configuration (`-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard`, `-std=gnu11 -O0 -Wall`, linker script `STM32F407IGHX_FLASH.ld`). Output goes to `darkstd/build/ci/` (`darkstd.elf`, `.map`, `compile.log`). Needs `gcc-arm-none-eabi` and `libnewlib-arm-none-eabi`.

Since then the pure control helpers have their own host tests too, for example `test_pitch_gravity` (two-term gravity feedforward, PR #51), `test_gyro_brake` (gyro brake and low-pass, PR #53) and `test_target_ff` (target-rate estimate and feedforward, PR #54). Each checks that zero gains give the old output bit for bit. On 16 Nov the suite was 30+ binaries and about 23,000 checks.

**CI.** `.github/workflows/build.yml` runs on every push and pull request (ubuntu-24.04): `tools/ci_build.sh`, then `make -C tests test`, then the bench GUI unit tests (`tools/bench3`, added in PR #52). A green build only means "compiles and links, host tests pass".

---

## Using the robot

### Remote mode (`REMOTE_CTRL_MODE`)

| Input | Action |
|---|---|
| Right switch in shutdown position | Gimbal disabled, chassis and launcher zeroed. Side dial changes control mode here. |
| Right switch not in shutdown | Gimbal enabled |
| Right switch at all-on | Chassis enabled |
| Left stick vertical / horizontal | Forward / sideways, relative to the gimbal |
| Right stick vertical / horizontal | Gimbal pitch / yaw (stick up = barrel up). Full stick ≈ 1.4 rad/s pitch, 3.0 rad/s yaw |
| Left switch at standby | Spin mode, driven by the side dial (centre the dial first; `SPIN_DIAL_INVERT` flips direction). With `SPIN_DIAL_ANY_SWITCH` the dial spins in every left-switch position. |
| Left switch otherwise | Chassis follows the gimbal (`chassis_center_yaw()`) |
| Launcher | Left switch up = fire, middle = flywheels only, down = off (todo 6, `launcher_switch_command()` in `launcher_logic.c`). Up only fires once the switch has been out of up since the last reset, so booting or leaving shutdown with it up does not fire. Right switch in shutdown = launcher off. |

### Keyboard and mouse mode (`KEYBOARD_CTRL_MODE`)

| Input | Action |
|---|---|
| W / S | Forward / back |
| A / D | Strafe left / right |
| Q / E | Spin on / off (requires `CHASSIS_CAN_SPINSPIN`) |
| Shift / Ctrl / C (with `SPIN_KB_MAP`) | Full spin / slow patrol / variable spin on-off |
| Mouse move | Gimbal yaw and pitch |
| Left mouse | Fire, only with the left switch **up**. Left switch middle = flywheels at standby, down = launcher off (finding 17, PR #31) |
| Right mouse | Sets the aimbot flag |
| Shift + Ctrl held 5 s, right switch in shutdown | Reset the MCU |


### Mini-PC mode (`SBC_CTRL_MODE`)

Compiled out unless `HAS_SBC` is defined. Packets are framed as `0x7F`, packet ID, fixed-length payload. Fire commands from the PC only act while the left switch is in its unsafe position.

---

## Debugging

- **Motor online state:** read `g_motor_fault`.
- **Referee traffic:**
  - The referee task keeps a `*_txno` counter per message type. These count decoded frames, so compare each against its protocol rate: the MC02 sends 0x0201 and 0x0202 at 9.74 Hz each (measured on the bench). A counter rising faster than that means duplicated bytes (finding 3, fixed).
  - `g_ref_rx_bytes` counts bytes received on USART6.
  - `g_ref_link_resets` counts full UART and parser resets; a silent line resets every 2 s.
  - If both stay at 0 with the referee connected, check that the Tx/Rx lead is crossed.
- **FreeRTOS:**
  - Stack overflow checking is on. On an overflow, `vApplicationStackOverflowHook` in `freertos.c` zeroes the motors on both CAN buses, records the task in `g_stack_overflow_task`, and signals the fault on the LED and buzzer (PR #22).
  - Run-time stats still use weak stubs that return 0.
  - Enabling the debugger's FreeRTOS thread view gives a task list.
- **CubeMX regeneration:** anything outside `USER CODE BEGIN/END` blocks is overwritten when you regenerate from `darkstd.ioc`. Commit `.ioc` changes on their own, because they conflict easily when two people edit it.

---

## Findings

These come from the team's review of the base code against the RoboMaster 2025 University Series Robot Building Specifications Manual V2.0.0 and the Referee System Serial Port Protocol V1.9.0. Some items first came from the earlier reference audit; every row has now been checked in the code. Status in the tables was re-checked against the repository on 30 Oct 2026 (`main` at `372af45`). Rows that could not be checked in the code are marked *(not code-checkable)*. Findings 25-39 and the [14 Nov bench findings](#bench-findings-14-nov-2026) were added on 16 Nov 2026 (`main` at `d260a90`), from the bench recordings and the review of PRs #51-#54.

Tanush (programme lead) has asked that base-code bugs be shared with him, because every team starts from the same base. The programme guidance is that only the eight todos need changing, so open fixes below are recommendations to discuss. Items marked ✅ have since been fixed in the repository. "Fix in PR #N (open, not merged)" means the fix is written and passes CI but is not on `main` yet.

### Bench findings, 14 Nov 2026

First full tuning bench, with bench GUI v3 (`tools/bench3`). The board ran `fix/feeder-fsm-stop` (#44 on #42) plus local edits, which became PR #51. The full report (timeline, every recording, all numbers) is in the team's Claude Project as `hardware/BENCH_14NOV_REPORT.md`.

| Area | Finding | Result / fix |
|---|---|---|
| Pitch | **Output backwards:** positive GM6020 voltage moves the barrel down, so the loop was positive feedback (ran away at level, "spiralled" on the stick). Encoder vs IMU ratio r ≈ -1. | `PITCH_MOTOR_DIR -1`; stick sign flipped (`REMOTE_PITCH_SPEED` +0.020). Finding 25. |
| Pitch | **Dev Board C was loose.** It is the pitch IMU, so every reading moved with it (r = -1.06 loose, -1.005 refixed: direct drive). | Refixed. The IMU now reads ≈ 0.10 rad higher for the same barrel position: re-check "IMU 0 = level" before auto-aim. Finding 36. |
| Pitch | **Gravity needs two terms** (centre of mass off the barrel axis). | $9850\cos\theta - 8260\sin\theta$ from 40 rest holds (rms 290). |
| Pitch | **Jerky sweeps** from stick-slip friction (breakaway ≈ 2500-3500 counts) plus 70 Hz stick steps. | Friction + velocity feedforward (PR #54), to tune. Finding 34. |
| Pitch | Tuned: KP 50000, KI 30000, gyro KD 3500. Holding level costs ≈ 10000 counts. | Flicks 0-10 % overshoot, no bounce, 0.02-0.25 s; hold p-p ≤ 0.007 rad. Watch the motor temperature. |
| Yaw | Raising KP alone made it worse (38 % at 10k → 55 % at 25k): $\zeta \propto 1/\sqrt{K_P}$. Fit $J \approx 255$, $c \approx 960$, needs $K_D \approx 2200$. | Plain KD above ≈ 1500 buzzes (felt on the turret, invisible to the GUI). Interim KP 15000, KD 1500, D low-pass 0.02 s: small flicks 0-10 %, full-stick sweeps 11-18 %. Gyro brake (PR #53) next. |
| Sticks | Full-stick rate is `REMOTE_*_SPEED` × **70** (one increment per DR16 frame), not × 200. | Yaw 0.043 (3.0 rad/s), pitch 0.020 (1.4 rad/s); mouse products kept. Finding 27. |
| Chassis | `YAW_CENTER 2690` drove the robot **reversed** relative to the barrel. A corner front is invalid for the omni 45° X table (45° off, ≈ 29 % slower). | `YAW_CENTER 6848` (flat side), corner IDs unchanged. T1 a/b/c pass. T2 (top speed) needs a big floor over VTM. Finding 26. |
| Chassis | T1 with follow on is meaningless unless follow kp, ki **and kd** are 0: kd 3 alone saturates on encoder noise. | Finding 33. Follow (T7) still to tune. |
| Flywheels | L +6342, R -6351 rpm (target ±6355 ± 300), ripple ≈ 30, spin-up 0.15 s. | **Pass**: #42's flywheel signs confirmed. |
| Feeder | Target 5400 motor rpm, but the rotor doesn't turn. kd 3: output bangs ±10000 and the motor vibrates. kd 0: +10000 steady, rotor still, FIRING→JAM→SPINUP every 50 ms (217 times in 26 s). **C610 calibration fails (fast red blink).** | **Hardware fault** (motor, gearbox, cable or C610): not the firmware or the direction. `FEEDER_INVERT` stays undecided until a recording tracks ±5400 steadily. Findings 28, 29. |

### Needs fixing

| # | Finding | Detail | Where |
|---|---|---|---|
| 1 | **Chassis power limit never active** (partly fixed) | ✅ (a) and (c) fixed: the 0x0202 case exists (`referee_processing_task.c:148-153`) and calls `update_power_limiter()`. (b) still open: `REF_POWER_LIM` is still commented out (`darknus_2026_config.h:47`). The original causes were: (a) the referee switch had no 0x0202 case (this is the case removed for todo 7), so `ref_power_data` never filled; (b) `REF_POWER_LIM` is commented out; (c) `update_power_limiter()` had no caller. **New from the 29 Oct bench:** an offline MC02 sends `buffer_energy` 0, so with `REF_POWER_LIM` on, the limit sits at `BUFFER_MIN` (0.25) for good. ✅ Fixed (PR #28): the limiter ignores the buffer until a fresh 0x0202 frame has carried a non-zero value once (`power_buffer_gate_step()`, `referee_processing_task.c:188`). Follow-up PR #29 (open, draft, needs a frame-simulator bench) handles a link that drops after that: if no fresh 0x0202 arrives for 1 s, it uses a fixed 0.5 instead of the last (frozen) value. | `referee_processing_task.c`, `darknus_2026_config.h` |
| 2 | **Overheat protection was unreliable** ✅ fixed (PR #13) | `check_overheat()` multiplied `FEEDER_SPEED` by a µs time in 32-bit unsigned maths, which overflowed after 3.58 s without a 0x0202 frame. It also added cooling to a projectile count without dividing by `BULLET_17_HEAT`, which gave 10× too much cooling. Now `launcher_ammo_estimate()` (`launcher_logic.c:74-92`) does the maths in float, divides cooling by the heat per shot, and is host-tested. Left over: `last_time` (`launcher_control_task.c:225`) still starts at 0, so before the first 0x0202 frame the estimate runs from boot. It errs towards 0 (no firing), which is the safe side. | `launcher_control_task.c`, `launcher_logic.c` |
| 3 | **Referee bytes duplicated** ✅ fixed (PR #15) | `hdma_usart6_rx` is circular, but the RX callback copied `ref_dma_buf[0..size)` as if the DMA were one-shot, so earlier bytes were queued again. On the bench, `main` counted 0x0202 at 12.3 Hz against the real 9.74 Hz. The DMA stays circular; `bsp_usart.c` now keeps a read index (`ref_rx_last`) and copies only the new span (`ring_span_new()`). Bench-tested 29 Oct: 9.74 Hz, no duplicates. Bench-tested again 30 Oct (Test B), with `main` as a whole on `e60678e` (#15 + #16, plus #21): 0x0202 and 0x0201 at 9.726 /s each over 150 s of board time, no duplicates, 49.1 B per frame pair, and `link_resets` +0 while the link was live. | `bsp_usart.c`, `ring_span.c` |
| 4 | **0x0003 returned the wrong team's HP** ✅ fixed (PR #14) | Protocol V1.9.0 lays out red then blue (32 bytes), but the struct was 16 bytes and called the red block `ally_*`. Now `referee_msgs.h:84-88` holds both blocks (size checked by `_Static_assert`), the HUD picks the block by `g_client_team` (`hud_new.c:513`), and the USB packet sends both. | `referee_msgs.h`, `hud_new.c`, `usb_task.c` |
| 5 | **0x0204 rejected** ✅ fixed (PR #14) | The struct was 8 bytes (a `uint16_t` cooling buff) and the task had no case for it. It is now 7 bytes (`referee_msgs.h:159-167`, `_Static_assert`), with a case at `referee_processing_task.c:125-128`. | `referee_msgs.h`, task switch |
| 6 | **0x0207 fields swapped** ✅ fixed (PR #14) | Byte 0 is now `bullet_type` and byte 1 is `launching_mechanism_id` (`referee_msgs.h:183-184`), as in the protocol. | `referee_msgs.h` |
| 7 | **Unjam lasted 50 µs, not 50 ms** ✅ fixed (PR #12) | `launcher_control()` now times the reverse with `HAL_GetTick()` (`launcher_control_task.c:404-405`), like the other two feeder paths. | `launcher_control_task.c` |
| 8 | **RC keyboard bit layout** ✅ fixed | The DBUS decode used to read only byte 14, so keys R, F, G, Z, X, C, V and B could never be read, and `KEY_OFFSET_X`/`KEY_OFFSET_Z` were swapped. Byte 15 is now decoded (`bsp_dbus_input.c:39-40`), and Z/X are bits 11/12 as in the protocol. | `bsp_dbus_input.c`, `robot_config.h` |
| 8a | **False motor faults from a timestamp race** ✅ fixed (PR #16) | `check_motors()` read the clock once, then subtracted each motor's `last_time[0]`. If a CAN ISR stamped a motor in between, the unsigned difference wrapped to about 4.29e9 and the motor was reported disconnected. Now `motor_age_us()` (`error_handler_task.c:229-232`) reads the stamp first, then the clock, for all 13 motors. Bench-tested 29 Oct on CAN1 (launcher bits 4-6) and 30 Oct on CAN2 (chassis bits 0-3, the four DM3520 drivers through the H/L-crossed 4-pin lead). On CAN2, `g_motor_fault` read 496 with all four connected (bits 4-8: launcher, pitch and yaw, not on the bench). Unplugging FL, BL, BR and FR one at a time gave 498, 500, 504 and 497, so each set only its own bit (1, 2, 3, 0), and each went back to 496 on replug. With the whole lead out it read 511. Measured from the drivers' frame stamps, a bit set 1.05-2.16 s after that driver's last frame and cleared 0.20-1.47 s after its frames resumed. That fits the 1 s `MOTOR_TIMEOUT_MAX` (`robot_config.h:56`) checked every 1.5 s (`error_handler_task.c:100`), which allows 1.0-2.5 s to set and 0-1.5 s to clear. Driver temperatures were 23-24 °C. | `error_handler_task.c` |
| 8b | **Leaked `#pragma pack`** ✅ fixed (PR #25) | `referee_msgs.h` pushed `pack(1)` without popping it, so `spin_cmd_t`, `spin_state_t` and `spin_inputs_t` had two layouts depending on include order, which corrupted the stack. It is now popped (`referee_msgs.h:355`), and CI checks that every shared struct has one layout (`tools/check_struct_layout.py`). | `referee_msgs.h` |
| 8c | **Referee frame overflow** ✅ fixed (PR #26) | A 120-byte frame overran `protocol_packet` by one byte. | `bsp_referee.c` |
| 8d | **Referee link never recovered from a stuck parser or a silent line** ✅ fixed (PRs #15, #24) | `ref_link` now resets the UART and the parser after 3 s of silence, then every 2 s. On the bench it recovered about 1.4 s after the lead was replugged. On 30 Oct (Test B, the same `e60678e` image as finding 3), the UART lead was out for 15.6 s. The first link reset came 2.99 s after the last byte, then one every 2.00 s (+7 in all). The frame counters resumed in the same sample as the bytes, and there were 0 resets after the replug. | `ref_link.c`, `referee_processing_task.c` |
| 8e | **Spin power cap and remote/nav timeouts used stale data** ✅ fixed (PRs #20, #23) | The spin power cap now ignores a stale `txno` after a reset (#20). The remote and navigation timeout checks now read the stamp before the clock (#23). | `spin_logic.c`, `control_input_task.c`, `control_sbc.c` |
| 8f | **Status LED inverted, and red/green swapped** ✅ fixed (PR #27) | TIM5 CH3 is `TIM_OCPOLARITY_LOW` (`tim.c:192`), but `bsp_led.c` assumed "IO high == on", and it treated CCR2 as red and CCR3 as green. Both assumptions were measured wrong on 29 Oct. On 30 Oct, at CubeIDE breakpoints on `8d84597`, `status_led()` 3 / 4 / 5 showed blue / cyan / dark, and dark after `status_led(3, off)`. The old code at the same breakpoints showed yellow / green / white / white. Status 1 (green) is untested because there was no remote. | `bsp_led.c`, `tim.c` |
| 8g | **Gyro bias never calibrated** ✅ fixed (PR #21) | `G_X/Y/Z_OFFSET` were defined as 0, which compiled out `gyro_offset_cali()` (`bsp_imu.c` `imu_init()`). That function could also hang if the robot moved. On the 29 Oct bench the bias was +3.6 / -2.7 / +7.3 LSB and the yaw drifted 6.5 °/min. Now `G_OFFSET_CALI` runs `gyro_cal` at power-on, and the result is in `g_gyro_cal_status`. On the 30 Oct bench (`e60678e`), a still boot gave status 1 and 0.37 °/min of drift. A boot rocked through the calibration gave status 4 (rejected) with offsets 0 after 3.0 s, and no hang. | `bsp_imu.c`, `darknus_2026_config.h` |
| 8h | **IMU heater never driven** (fix in PR #30, open, not merged, off by default) | TIM10 CH1 (PF6, `IMU_HEAT_TIM`) is initialised, but its PWM is never started. The BMI088 temperature is never read: `get_bmi_temp()` is unused and reads the wrong registers (PR #30 deletes it). | `tim.c`, `bsp_imu.c` |
| 8i | **A hung IMU SPI read would hang its interrupt for good** ✅ fixed (PR #38, not bench-tested yet) | The BMI088 reads in the accel and gyro data-ready ISR (`HAL_GPIO_EXTI_Callback()`, `bsp_imu.c`) were blocking HAL SPI calls with a 100 ms timeout. That timeout counts `HAL_GetTick()`, which comes from TIM6 at priority 15 (`TICK_INT_PRIORITY`, `stm32f4xx_hal_conf.h:151`). TIM6 can't preempt the priority-5 EXTI interrupts (`gpio.c:135-145`), so inside the ISR the tick never advanced and a stuck transfer never timed out. Now `imu_spi_txrx()` bounds every wait with the DWT cycle counter (`IMU_SPI_TIMEOUT_US` 200 µs per call), aborts and counts `g_imu_spi_timeouts` on a timeout, and the ISR drops a sample whose read was aborted. Bench check: `g_imu_spi_timeouts` stays 0 in Live Expressions with the IMU running. Still open from the PR's flagged list: the IST8310 I2C read in the same ISR has the same frozen-tick wait, and `gyro_offset_cali()` ignores a failed read. | `bsp_imu.c` |
| 25 | **Pitch motor output backwards** ✅ fixed (PR #51) | Positive GM6020 voltage moves the barrel down, but the code assumed up, so the pitch loop was positive feedback. Now `#define PITCH_MOTOR_DIR -1` is applied once to the final IMU-path output, after the clamp. The controller, gravity feedforward and gyro brake all keep "+ = barrel up". `REMOTE_PITCH_SPEED` became positive. | `gimbal_control_task.c`, `darknus_2026_config.h` |
| 26 | **Chassis front reversed** ✅ fixed (PR #51) | With `YAW_CENTER 2690`, driving was reversed relative to the barrel. The wheel table's front is the opposite flat side: `YAW_CENTER 6848`. The corner IDs (FR 1, FL 2, BL 3, BR 0) stay as they are. | `darknus_2026_config.h` |
| 27 | **Stick-rate formula wrong in the comments** ✅ fixed (PR #51) | The comments (and PR #47) assumed one increment per 5 ms `CONTROL_DELAY` (× 200). `control_input_task` actually waits on `ulTaskNotifyTake` from the DR16 ISR, so there is one increment per ≈ 14 ms frame: full stick ≈ value × 70 rad/s. Values and mouse multipliers re-chosen. | `darknus_2026_config.h`, `control_remote.c` |
| 28 | **`FEEDER_KD 3` with the per-second D** (open) | `speed_pid` takes D as `kd·Δe/dt`, the launcher loop is 5 ms, and the feeder has no `d_lpf_tau` (`launcher_control_task.c:122-126`). So 1 rpm of jitter is 600 counts, and the output bangs ±10000 (it also keeps rpm above the jam threshold, which blinds the jam check). `FEEDER_KI 0.02` is per second too. To keep the old per-cycle behaviour, `FEEDER_KD` ≈ 3 × 0.005 = 0.015, or run it as PI, or add a `FEEDER_D_LPF_TAU`. | `darknus_2026_config.h:117` |
| 29 | **Feeder jam loop has no retry limit** (open) | After the 50 ms unjam it always goes back to SPINUP, then FIRING (`launcher_control_task.c:373-378, 402-407`). A hard jam or a dead motor cycles forever at up to 10000 counts (seen 14 Nov: 217 cycles in 26 s), which heats the M2006 (≈ 3 A continuous). Fix: N jams in a time window → fault / standby until the trigger is released, and show it on the HUD. | `launcher_control_task.c` |
| 30 | **Buzzer: keyboard tone never stops, `not_ok` tone never sounds** (open) | `buzzing_task.c:204` ends the keyboard case with `buzzer(BUZZ_TIME)` instead of `buzzer(0)`. At `:176-178` the `not_ok` low tone is followed straight by `buzzer(0)` with no delay. Fix: `buzzer(0)`; add `vTaskDelay(BUZZ_TIME)`. | `buzzing_task.c` |
| 31 | **Gimbal targets written without the semaphores** (open) | `gimbal_set_ang()` (`control_input_task.c:536-537`, SBC path) and `control_reset()` (`:391-393`) write `gimbal_ctrl_data.pitch` / `delta_yaw` without taking the axis semaphores, while the gimbal task changes the same fields under them. One write can be lost (a stale target for one cycle; each store is 32-bit, so nothing tears). Fix: the same take/give as `gimbal_turn_ang()`. Matters before relying on SBC auto-aim. | `control_input_task.c` |
| 32 | **HUD angles come from the stick** (open, cosmetic) | `hud_new.c:1280-1283` draws `stick/660 × REMOTE_*_SPEED × π` as an angle, and reads `left_y` for yaw. `REMOTE_*_SPEED` is a per-frame increment, so the drawing follows the stick, not the robot. Fix: use the measured pitch and the chassis-relative yaw (yaw encoder minus `YAW_CENTER`). | `hud_new.c` |

### Tuning and design observations

| # | Finding |
|---|---|
| 9 | **Gimbal gains were not tuned.** ✅ Pitch tuned, yaw on interim gains (14 Nov bench, PR #51; see [Gimbal values](#gimbal-values-tuned-on-the-robot-14-nov-2026)). `PITCH_SINGLE_PID_LOOP` and `YAW_SINGLE_PID_LOOP` are defined, so the cascade gains (`PITCH_ANGLE_KD`, `YAW_ANGLE_KD`) are compiled out. The active loops run `speed_pid` on the angle error. Pitch now has a two-term gravity feedforward and a gyro brake instead of KD. Yaw uses a filtered KD for now; the gyro brake and velocity feedforward (PRs #53, #54) are merged at 0 and still to be tuned. |
| 10 | **PID reset did not clear `initialized` or `last_time`.** ✅ Fixed. The gimbal's `gimbal_pid_reset()` calls `pid_reset()`, which sets `initialized = 0`. Re-checked for the chassis: `movement_control_task.c` resets all four wheel `rpm_pid`s, `control_input_task.c` resets `yaw_pid_data` (chassis-follow) on spin entry/exit and in `control_reset()`, and `speed_pid()` re-seeds any PID idle for more than 100 ms (`PID_STALE_US`), which covers the other places chassis-follow stops (right switch not in its all-on position). |
| 11 | **Chassis-follow integral was dead.** ✅ Fixed: `yaw_pid_data.int_max = CHASSIS_YAW_INT_MAX` is now set in `control_input_task.c`, so `CHASSIS_YAW_KI` takes effect. |
| 12 | **`int_max` meant two different things.** ✅ Fixed: `speed_pid()` now stores the integral with `ki` already applied, so `int_max` is in output units, the same as in `imu_angle_pid` and `direct_angle_pid`. The config values were chosen for the old meaning, so re-check them during tuning (todo 3). |
| 13 | **Derivative is on error, unfiltered, on raw integer rpm.** Partly fixed: `speed_pid()` now low-pass filters D with time constant `d_lpf_tau` (the chassis wheels use `CHASSIS_D_LPF_TAU` = 0.02 s; every other loop leaves it at 0, i.e. unfiltered) and works in `float`. D is still on the error on purpose, because several callers pass `(error, 0)`, which would make D on the measurement zero. Yaw now filters D too (`YAW_D_LPF_TAU` 0.02 s, PR #51), and both gimbal axes have a gyro-rate brake as the D-on-measurement alternative (PRs #49, #53). **Note:** D and I in `speed_pid` are per second (`kd·Δe/dt`, `ki·e·dt`). Gains chosen before that change, such as `FEEDER_KD 3` and `CHASSIS_YAW_KD 3`, are now far too strong or too weak (findings 28, 33). |
| 14 | **Double precision on a single-precision FPU.** ✅ Fixed for `speed_pid()`, which does all its maths in `float`; its parameters are still `double`, so each call converts `setpoint` and `curr_pt` once. `imu_angle_pid()` and `angle_pid()` still compute the angle error in `double`. |
| 15 | **`angle_pid` is not exercised by the current config.** Still true: with `GIMBAL_MODE 1` the gimbal task calls `gimbal_control()`, and `gimbal_angle_control()` (which calls `angle_pid`) runs only in the non-IMU branch. To test it, set `GIMBAL_MODE 0` and undefine both `*_SINGLE_PID_LOOP`, otherwise its gains are 0. **Also (16 Nov):** `gimbal_angle_control()` (`gimbal_control_task.c:649-670`) writes the pitch output without `PITCH_MOTOR_DIR`, so on this robot stick up would drive the barrel down in that mode. Apply the DIR there before using it. |
| 16 | **No conditional-integration anti-windup** in `speed_pid`. ✅ Fixed: the integral is held when the output would saturate and the error pushes further into the limit. |
| 17 | **Keyboard-mode launcher is enabled unconditionally** once the right switch leaves shutdown (see the safety note under [First bench power-up checklist](#first-bench-power-up-checklist)). ✅ Fixed (PR #31, merged 6 Nov; launcher bench check still owed): `mouse_launcher_control_input()` set `launcher_ctrl_data.enabled = 1` with no condition, and the left mouse button fired in every left-switch position, while remote mode (todo 6) and SBC mode both gate the launcher on the left switch. Now `launcher_keyboard_command()` (`launcher_logic.c`, host test `tests/test_launcher_keyboard.c`): down = off, middle = flywheels at standby, up = the left mouse button fires; right switch shutdown or a corrupted switch value = off. |
| 18 | **SBC fire has no timeout.** Still open, re-checked in the code: `g_aimbot_cmd.fire` is only written in `usb_task.c` when a firing packet arrives, and `control_sbc.c` checks it with no age check, so a USB drop with fire = 1 keeps firing while the switch is in its unsafe position. Add a last-update timestamp like the navigation command has (`control_sbc.c:66`). This only matters with `HAS_SBC` defined, and it isn't by default. |
| 33 | **Chassis-follow KD 3 was too strong for the per-second D.** Addressed by PR #56 (merged 16 Nov), pending the T7 follow test: `CHASSIS_YAW_KD` is now 0.25 (`darknus_2026_config.h:316`), with KP 1 and KI 0 (JiaHe's 14 Nov bench values), which the config's comment puts at a 0.39 s follow time constant. The old `CHASSIS_YAW_KD 3` with KP 0.7 (≈ 4.5 s) saturated the follow output on encoder noise; on the 14 Nov bench it spoilt T1 until kp, ki and kd were all zeroed. Confirm with the GUI's T7 (return < 0.8 s, overshoot < 0.1 rad proposed). The wheel speed loop is now PI (`CHASSIS_KI 1`, `CHASSIS_KD 0`), so its D term is gone. |
| 34 | **Pitch has noticeable static friction.** The output has to cross ≈ 2500-3500 counts before the barrel breaks away, so sweeps go fast-slow-fast. The firmware option is `PITCH_FRICTION_FF` and `PITCH_VEL_FF` (PR #54); a mechanical fix (bearing preload, cable drag) would help more. |
| 35 | **A gyro brake adds lag on commanded motion.** It opposes the measured rate, including the rate the operator asks for. At a steady stick rate $\omega$ the P term must hold $e \approx (c + K_g)\,\omega / K_P$ (yaw ≈ 0.6 rad at $K_g$ 2200, 3 rad/s, KP 15000). The target-velocity feedforward (PR #54) cancels it; tune them together. With both, the effect is like D on the error, but with a smooth target rate instead of 70 Hz steps, so there is no buzz. |
| 36 | **The Dev Board C is the pitch IMU.** It sits on the pitch stage, so a loose or remounted board shifts every pitch reading and invalidates the gravity fit, the limits and the "IMU 0 = level" assumption. Check the mounting before every pitch tuning session, and re-fit after any remount. *(found on the bench)* |

### Tooling findings

| # | Finding |
|---|---|
| 19 | **Stale include paths in `.cproject`** from other machines and projects (`System/BRoCo/...`, `System/Threads/...`, an absolute `C:/Users/wx/STM32Cube/Repository` path). Still open (re-checked). |
| 20 | **No optimised C build.** Still open, re-checked: both C build configurations in `.cproject` use `-O0` (Release C++ is `-Os`). |
| 21 | **Run-time stats and stack-overflow hook were stubs.** ✅ The hook is fixed (PR #22): `vApplicationStackOverflowHook()` (`freertos.c:133-176`) zeroes the motors and signals the fault. `getRunTimeCounterValue()` is still a stub that returns 0 (`freertos.c:87-90`), although `configGENERATE_RUN_TIME_STATS` is 1. |
| 22 | **No CI.** ✅ Fixed: `.github/workflows/build.yml` cross-builds on every push and PR and runs the host tests. Note the build is `-O0` to mirror Debug (finding 20). |
| 23 | **Teams were exchanging files over chat instead of git.** We moved to the shared repo with feature branches and pull requests. *(not code-checkable)* |
| 24 | **README advises `STOP_WATCHDOG`, but there is no watchdog** (still open). [Flash and debug](#flash-and-debug) says to enable `STOP_WATCHDOG` so a watchdog can't reset the MCU at a breakpoint. But `HAL_IWDG_MODULE_ENABLED` and `HAL_WWDG_MODULE_ENABLED` are both commented out (`stm32f4xx_hal_conf.h:58`, `:72`), and nothing in `Core/` starts IWDG or WWDG. The setting is harmless, but the sentence implies a watchdog protects the robot, and nothing resets a hung MCU. Decide whether to add an IWDG (and then keep the advice) or to drop the sentence. |
| 37 | **The bench GUI can't see gimbal buzz.** The gimbal loop runs at 500 Hz (`GIMBAL_DELAY 2`), but `tools/bench3` samples at ≈ 130-200 Hz, so anything above ≈ 100 Hz (the yaw KD buzz) is invisible in recordings. Trust touch and sound for that. |
| 38 | **Bench GUI read the build macros only at session start** ✅ fixed (PR #52). After a flash, T1 and T6 used stale `YAW_CENTER`, IDs and limits. The GUI now re-reads them after Flash ELF or whenever the ELF hash changes, and a test checks every watched macro against the checked-out config. PR #52 also: two-term gravity hints, × 70 rate warning, T6 limits reported as "measured", feeder stalled / chatter checks, demo runs that never touch the real output folder, and the bench3 tests in CI. |
| 39 | **Bench GUI baseline fed only when referee rows were pruned** ✅ fixed (PR #52). In `tools/bench3/benchlib/app.py`, `base.feed()` and the reset check sat inside the referee-row pruning loop (from 18e92f3), so baselines settled late and board resets were noticed late. They now run on every sample, with tests that fail on the old code. |

### Values and rules

- Read the chassis power limit from the 0x0201 `chassis_power_limit` field at runtime and manage the buffer from 0x0202. Do not hard-code a number: the internal battle's server can set any value, and the "45–100 W" range is not in the Robot Building Specifications Manual.
- `BUFFER_FULL = 45` J is correct (confirmed by Tanush).
- The three 24 V rails (gimbal, ammo-booster, mini PC) must stay isolated, and the referee daisy-chain has to cross the yaw axis because the SMM and VTM are on the gimbal. Both matter for the slip-ring PCB, not for this firmware, but they limit what the firmware can assume about wiring.

---

## TODO

### Junior programme todos

| # | Task | Where | Status |
|---|---|---|---|
| 1 | Implement `speed_pid()` | `motor_control.c` | ✅ Done. First version by Jia He, reviewed and revised by Mark. Builds and unit-tested on the host (wrap, reset and `int_max` cases). |
| 2 | Implement `angle_pid()` | `motor_control.c` | ✅ Done. Wraps the error to ±π, then cascades angle → rpm. |
| 3 | Tune the gains in `darknus_2026_config.h` | config | 🟡 In progress. **Pitch tuned** and **yaw on interim gains** (14 Nov bench, PR #51; [Gimbal values](#gimbal-values-tuned-on-the-robot-14-nov-2026)). Still to tune: the yaw gyro brake and the velocity / friction feedforward (PRs #53, #54, merged at 0), chassis follow (T7, finding 33), and the feeder once its motor works (finding 28). |
| 4 | Remote side-dial spinspin | `control_remote.c`, `spin_logic.c` | ✅ Done (spin phase 1, PR #6), extended in phases 2 and 3 (PRs #7, #8). Host-tested; on-robot sign and rate tests still to do. |
| 5 | Keyboard spinspin logic | `control_keyboard.c`, `spin_logic.c` | ✅ Done (same PRs). On-robot tests still to do. |
| 6 | Launcher switch logic (`enabled` and `firing` from switches) | `control_remote.c:86`, `launcher_logic.c` | ✅ Done and merged (PR #10, `cbd8f90`). |
| 7 | Referee 0x0202 case | `referee_processing_task.c` | ✅ Done and merged. Copy-out by Shuhe checked against protocol Table 2-9; `update_power_limiter()` is called from the case. `REF_POWER_LIM` is still off pending a bench test. |
| 8 | Motor config for the Damiao conversion | `motor_config.h`, see `MOTOR_CONVERSION.md` | 🟡 In progress. Part 1 (DM3519 type, safety gates, 45° mecanum tables) is merged (PR #19). **Bench B1-B7 done 30 Oct** on blocks, CAN2 through the crossed lead (`bench/2026-10-30/RESULTS.md` on the `bench/2026-10-30` branch). Feedback, wheel mapping, big-endian `0x200` commands and direction are all as configured. **B5 (CAN loss) and B6 (shutdown frame) passed**: the wheel stops. **B7: the driver's `MAX_SPD 1200` is not a rotor-rpm cap**; no-load top speed is ~8,500 rotor rpm against `DM3519_MAX_RPM` 8353. **B8 answered 16 Nov** (Tanush): ±16384 = ±20 A, C620 scale, 1 count = 1.22 mA. Open: B9 (hand and signs) and B10 (`MECANUM_45_R` tape check), which need the assembled robot on the floor with the same-hand wheels. Then PR 2 (hand, signs, `DM3519_MAX_RPM`) and re-tuning (todo 3). **Update:** the robot now runs omni wheels (`WHEELS_OMNI`, PR #46); on 14 Nov the GUI's T1 passed forward, sideways and spin with `YAW_CENTER 6848` (finding 26). Top speed (T2) is still open. |

### Follow-up work beyond the todos

- [x] Merge the 0x0202 PR (todo 7)
- [x] Spinspin phases 0 to 3 merged (PRs #5 to #8)
- [ ] Bench-test with the referee connected and switch on `REF_POWER_LIM`
- [ ] On-robot spin tests: `SPIN_DIRECTION`, `SPIN_DIAL_INVERT`, `YAW_REL_SIGN`, `SPIN_RATE_MAX`, then the Phase 3 features one at a time
- [x] Fix the circular-DMA duplication on USART6 (finding 3): PR #15
- [x] Fix `check_overheat()` overflow and the 10× cooling error (finding 2): PR #13
- [x] Fix the unjam time base (finding 7): PR #12
- [x] Correct the 0x0003, 0x0204 and 0x0207 structs and add the missing 0x0204 case (findings 4–6): PR #14
- [x] Fix the false motor faults from the `check_motors()` timestamp race (finding 8a): PR #16
- [x] Cross CAN_H/CAN_L on the 4-pin CAN2 lead (pins 3-4 only), then run Test A on CAN2 (30 Oct, finding 8a)
- [x] Run todo 8 bench B1-B7 on CAN2, on blocks (30 Oct): B5 and B6 passed, `MAX_SPD` is not a cap
- [x] Todo 8 B8: ±16384 = ±20 A, C620 scale, 1 count = 1.22 mA (`Imax`; Tanush, 16 Nov)
- [ ] Todo 8 B9 and B10 on the floor (assembled robot, same-hand wheels), then PR 2
- [ ] Buzz the CAN leads with a multimeter to find which side's pinout differs, and decide where the slip-ring PCB does its one cross
- [x] Fix the offline `buffer_energy` 0 for `REF_POWER_LIM` (finding 1): PR #28
- [ ] Bench the stale-0x0202 follow-up with the frame simulator (PR #29)
- [x] Bench and merge the gyro calibration (finding 8g): PR #21
- [x] Bench and merge the status LED fix (finding 8f): PR #27
- [ ] Bench the IMU heater (PR #30)
- [x] Reset `initialized` and `last_time` in the gimbal PID reset (finding 10); [x] re-check the chassis PIDs
- [x] Set `yaw_pid_data.int_max` so `CHASSIS_YAW_KI` takes effect (finding 11)
- [x] Decode DBUS byte 15 and correct the X and Z key bits (finding 8)
- [x] Gate keyboard-mode launcher enable on a switch position (finding 17): PR #31, merged 6 Nov
- [ ] Share the confirmed base-code bugs with Tanush so other teams get them
- [ ] Remove stale `.cproject` include paths
- [ ] Set `MOTOR_ONLINE_CHECK 1` before any match
- [x] Add a build check on push (finding 22)
- [x] Switch the repository to private
- [x] Fix the pitch motor direction, two-term gravity feedforward, tuned pitch/yaw values, stick rates, `YAW_CENTER` (findings 25-27): PR #51
- [x] Yaw gyro brake and gyro low-pass (default 0): PR #53
- [x] Target-velocity and pitch friction feedforward (default 0): PR #54
- [x] Bench GUI fixes from the 14 Nov bench (findings 38-39): PR #52
- [ ] Tune the yaw gyro brake and the feedforward terms on the robot, then one PR with the values
- [ ] Feeder motor: free it, recalibrate the C610, reseat cables, swap the M2006 or C610 until calibration passes
- [ ] Launcher PR after the feeder works: `FEEDER_KD` (finding 28), jam retry limit (finding 29), `FEEDER_INVERT` from a steady T5 recording; then merge #42 and #44
- [ ] Buzzer fixes (finding 30)
- [x] Chassis-follow gains from the 14 Nov bench (KP 1, KI 0, KD 0.25): PR #56; [ ] confirm with the T7 follow test (finding 33)
- [ ] T4: DR16 key bit order (#37) and the mouse pitch sign
- [ ] T2 top speed on a big floor over VTM
- [ ] Check "IMU 0 = level" after the Dev Board C remount, and fix finding 31, before SBC auto-aim

### Next bench (after 16 Nov)

1. `git pull` on `main`, CubeIDE Clean + Build, bench GUI **Flash ELF**. Repeat the 14 Nov pitch and yaw flicks: they should match, because every new gain is 0.
2. Pitch: `pitch_friction_ff` 0 → 3000 in steps of 500 (until slow sweeps stop stick-slipping), then `pitch_vel_ff` 0 → ≈ 3500.
3. Yaw:
   - `YAWRPM_KD` → 0.
   - `yaw_gyro_kd` in steps of 300 until full-stick sweeps stop bouncing (expect lag, finding 35).
   - `yaw_vel_ff` → ≈ `yaw_gyro_kd` + 960 until the lag is gone.
   - KP towards 20-25k.
   - Target: sweep overshoot < 5 %, no buzz.
4. Write the tuned values into the config in one small PR.
5. Feeder fix, then T5 and the launcher PR; T7 follow; T4 keys; T2 on a big floor.

### Week plan: 2-8 Nov 2026 (past, kept for reference)

**Goal:** every system online and functional by Wed 4 Nov, then start PID tuning on Thu 5 Nov. Targets, not deadlines; the battle is in December. Sunday is a buffer day. Full timeline: `plans/FIRMWARE_TIMELINE.md` in the project docs.

**Where we are (2 Nov):** chassis (4 DM3520 on CAN2), left flywheel, pitch and yaw were online together on 31 Oct (`g_motor_fault` 96: only the right flywheel and feeder absent). Still open: right flywheel and feeder, pitch IMU sign and stops, motor directions D1-D5, launcher run L1-L6, B9/B10 on the floor, the same-hand wheels, and the LI01 clash with the barrel (spin only).

| Day | Goal | Main tasks | Exit |
|---|---|---|---|
| Mon 2 Nov | Finish the turret, launcher on real code | Detach the LI01. Right flywheel (ID 1) and feeder (ID 2, M2006 calibration): online 96 → 64 → 0. Test A bits 5, 6. D1-D5, L1-L6 with no projectiles. Pitch sign, `PITCH_CENTER` and stops with the barrel on. Open the config PR and the 8i PR. | `g_motor_fault` 0, directions recorded |
| Tue 3 Nov | Gimbal first closed loop | Merge the config PR. Low-gain loop with a hand on the kill switch. Gyro cal and drift on the robot. DR16 and keyboard checks. Fit same-hand wheels, mechanical gate. A1 (#29 frame-sim) and A4 (battery). | Gimbal holds heading at low gain |
| Wed 4 Nov | Chassis on the floor | B9a/c/d, B10 (tape check $2R = 506.6$ mm), top speed on blocks. Open todo 8 PR 2. Coarse chassis speed-PID on blocks. | PID gate passed |
| Thu 5 Nov | Tuning starts | Merge PR 2. Stage 1 chassis wheel speed on the floor. Pitch started (gravity term first). #31 bench, then merge. | Chassis loop settled, pitch level |
| Fri 6 Nov | Yaw and referee | Stage 3 yaw. Referee on the robot (crossed UART lead), link check. Merge #29, bench #30. | Stages 2-3 done, link verified |
| Sat 7 Nov | Driveable robot | Chassis follow, driving feel, `REF_POWER_LIM` with a live referee. Spin only with the LI01 detached or the corner tower fitted. | Stages 5-6 done |
| Sun 8 Nov | Buffer | none | none |

**PID gate (before any gains change):** B9 and B10 done and PR 2 signs in; D4, D5 and `IMU_PITCH_INVERT` settled; centres and pitch stops set; kill switch practised from every mode with a spotter; battery voltage logged with each set of gains.

**Checklist, bench**
- [ ] LI01 detached for bench week
- [ ] Right flywheel ID 1 and feeder ID 2 set, M2006 calibrated, online (96 → 64 → 0)
- [ ] D1-D5 directions and L1-L6 launcher recorded
- [ ] Pitch IMU sign, `PITCH_CENTER` and pitch stops with the barrel on
- [ ] Gimbal low-gain closed loop; gyro cal and 60 s drift on the robot
- [ ] DR16 sticks, switches and keyboard verified
- [ ] Same-hand wheels fitted; mechanical gate passed
- [ ] B9a/c/d, B10 and top speed (floor)
- [ ] Referee on the robot, link verified

**Checklist, PRs**
- [ ] Config PR: `YAW_CENTER` 2631, `PITCH_CENTER`, `IMU_PITCH_INVERT`, pitch limits, any invert flips
- [x] Finding 8i PR: bound the IMU SPI wait in the EXTI ISR (PR #38, merged 6 Nov; bench check `g_imu_spi_timeouts` stays 0)
- [ ] #29 merge after the frame-sim bench
- [ ] #30 heater decision after the heater bench and the cold vs warm gyro test
- [x] #31 merged 6 Nov (launcher bench check in keyboard mode still owed)
- [ ] Todo 8 PR 2 (hand, signs, `DM3519_MAX_RPM`)

**Checklist, tuning (todo 3, in this order)**
- [ ] Stage 1: chassis wheel speed (`CHASSIS_KP/KI/KD`)
- [ ] Stage 2: pitch (`PITCHRPM_*`, `PITCH_CONST`)
- [ ] Stage 3: yaw (`YAWRPM_*`)
- [ ] Stage 5: chassis follow (`CHASSIS_YAW_KP/KI/KD`)
- [ ] Stage 6: driving feel (`MAX_SPEED`, `MAX_ACCEL`)
- [ ] Stages 4 and 7-9 (cascade if needed, spin, gimbal while spinning, launcher) follow next week

**Chase**
- [ ] Electrical: where in the slip-ring path the single CAN_H/CAN_L cross lives
- [ ] Seniors: what `MAX_SPD` limits (B8 `Imax` answered 16 Nov: ±16384 = ±20 A)
- [ ] Mechanical: LI01 corner-tower bracket dimensions and fabrication
- [ ] Share the confirmed base-code fixes with Tanush

**Watch-outs:** finding 17 is fixed (#31): in keyboard mode the left switch must be up to fire. A solid orange GM6020 LED means current mode (it ignores our voltage frames). Spin (todos 4-6) has only been host-tested.

---

## References

- RoboMaster 2025 University Series Robot Building Specifications Manual V2.0.0 (2025-07-03)
- RoboMaster Referee System Serial Port Protocol V1.9.0 (2025-07-04)
- RoboMaster Referee System User Manual V1.4
- DJI Development Board Type C user manual, C610 / C620 ESC manuals, M3508 and GM6020 datasheets
- DR16 / DT7 remote system user manual
- `docs/SPINSPIN_SPEC.md` and `MOTOR_CONVERSION.md` in this repository, and the team Notion pages on Damiao motors

---

## Credits

**Team 3:** Mark, Bjorn, Jun Jie, Jia He, Azka and Shuhe.

The firmware builds on the DarkSTD base code from the NUS Calibur Robotics DarkNUS junior programme. Original file headers credit wx, cwx, gskang and cw. Thanks to Tanush for guidance on the base code.
=======
# PompadourMiniTank
>>>>>>> b9d83b47bbd28478dd13c13fd3166aa1c569f2fe
