# Bench tests: what they are and how to run them

This page explains every bench test we have run or plan to run on the robot, what the names mean ("Test A", "B5", "D2", "L3" and so on), and how to do each one. If Mark says "do B9" or "we passed Test B", this is where to look it up.

Written 2 Nov 2026 against `main` `a4d4e5c`. Results so far are in section 5. The long originals (with extra detail and the record sheets) live in the team's project docs; the raw logs are on the branches `bench/2026-10-29` and `bench/2026-10-30`.

**Contents**

1. [What a bench test is, and how the names work](#1-what-a-bench-test-is-and-how-the-names-work)
2. [Rules for every session](#2-rules-for-every-session)
3. [Setup: builds, tools, how to read values](#3-setup-builds-tools-how-to-read-values)
4. [The tests](#4-the-tests)
5. [Results so far](#5-results-so-far)
6. [What to send back](#6-what-to-send-back)

---

## 1. What a bench test is, and how the names work

A bench test is a short, scripted check on real hardware with a pass/fail answer. We run them before trusting code that has only been tested on a PC (host tests and CI cannot talk to a motor). Most of them need the robot **on blocks** (wheels off the ground) and a laptop attached through an ST-Link.

Names you will hear:

| Name | Meaning | Section |
|---|---|---|
| **Test A** | Does the firmware notice a motor going offline (and only that motor)? Proves PR #16. | [4.1](#41-test-a-motor-offline-detection-pr-16) |
| **Test B** | Does the referee UART link decode frames at the right rate with no duplicates, and recover after a cut? Proves PR #15. | [4.2](#42-test-b-referee-link-pr-15) |
| **Referee extras** | Offline referee values, team mapping, `REF_POWER_LIM` dry run. | [4.3](#43-referee-extras) |
| **IMU baseline / #21** | Gyro drift before and after the gyro calibration. | [4.4](#44-imu-baseline-and-gyro-calibration-pr-21) |
| **LED check** | Which RGB channel is which colour, and is 0 or 255 "on". | [4.5](#45-led-colour-check) |
| **B1 to B10** | The todo 8 chassis bench steps (DM-S3519 wheels on DM3520 drivers). | [4.6](#46-todo-8-chassis-steps-b1-to-b10) |
| **ID setup and termination** | Setting motor IDs on the C620/C610/GM6020 and the CAN terminators. | [4.7](#47-motor-ids-and-can-termination) |
| **Online check** | Plug motors in one at a time and watch `g_motor_fault` fall. | [4.8](#48-turret-online-check) |
| **D1 to D5** | Motor **d**irection checks (flywheels, feeder, pitch, yaw). | [4.9](#49-directions-d1-to-d5) |
| **L1 to L6** | **L**auncher checks with the real launcher code. | [4.10](#410-launcher-l1-to-l6) |
| **Centres, stops, IMU signs** | Gimbal reference angles and sign checks. | [4.11](#411-gimbal-centres-stops-and-imu-signs) |
| **A1 to A4** | Board-only checks of open PRs (#29, #30), the cold vs warm gyro test, battery voltage. | [4.12](#412-board-only-checks-a1-to-a4) |
| **Mechanical gate / top speed** | Checks before the robot drives on the floor, and the top-speed reading. | [4.13](#413-mechanical-gate-and-top-speed-check) |

Two naming traps: the "A1 to A4" board-only checks are **not** Test A, and the top-speed check (called "section D" in an old runbook) is **not** D1 to D5.

---

## 2. Rules for every session

- **Your stop is the remote's right switch UP (shutdown).** In shutdown the firmware sends zero current to the wheels. Practise flicking it before anything turns. Backup stop: the battery switch, with a hand near it for any step that turns a motor.
- **Keep the remote on and paired the whole time** for any step that uses a raw command. The raw-command hooks do not notice a dead remote the way the normal driving code does.
- **Robot on blocks, all four wheels clear of the ground**, except the floor steps (B9, B10 and the top-speed check).
- **Hands and cables away from wheels and flywheels.** A wheel can reach several hundred rpm; mecanum rollers grab cables and fingers.
- **Set raw commands back to 0** as soon as a step is done.
- **No projectiles** in the hopper during any bench test. Point the barrel somewhere safe.
- **Do not commit bench settings.** The defines in section 3.2 are local edits. When you finish, run `git restore darkstd/Core/robot_config/darknus_2026_config.h` (and `darknus_2026_spin.h` if you edited it).
- **ST-Link order:** battery ON before you plug the USB in; USB OUT before the battery goes OFF. (Our ST-Link is a clone whose 3.3 V pin is an output.)
- **CubeIDE and the logger/GUI cannot share the ST-Link.** Terminate the CubeIDE debug session before using pyOCD or the GUI, and the other way round.
- **Do not press Suspend** in CubeIDE during tests that depend on the error task running (Test A in particular): halting stops it.
- **Keyboard mode is not safe yet** (finding 17, fixed by open PR #31): the left mouse button fires with the left switch in any position. Keep the hopper empty.
- **Never press and hold SET** on a C620/C610 unless you mean to: "press once, then press and hold" is Quick ID Setting and reassigns every ESC on the bus.

---

## 3. Setup: builds, tools, how to read values

### 3.1 What you need

- Laptop with STM32CubeIDE and Git, this repo checked out.
- ST-Link (V2 or V3) and the DJI SWD cable. A DAPLink/CMSIS-DAP probe is refused by CubeIDE.
- Remote (DT7) and its receiver, charged battery, blocks to lift the chassis.
- For referee tests: the MC02 and PM02, the M8 cable between them, a 24 V lead, and the **crossed** 3-pin UART lead.
- A multimeter (CAN termination and lead checks).

### 3.2 Bench builds (local edits, never committed)

Build from `main` unless a test says another branch. Uncomment these in `darkstd/Core/robot_config/darknus_2026_config.h`:

| Define | Effect | When |
|---|---|---|
| `CHASSIS_BENCH_LIMITS` | Keeps chassis speed and the top-speed ceiling low | Any chassis motion |
| `CAN_UNCLAIMED_SNIFF` | Fills `g_can_unclaimed` with frames no motor claims | Whenever you are adding or checking motors |
| `BENCH_NO_MOTORS` (in `darknus_2026_spin.h`) | Fixes the gimbal yaw angle at 0 when the yaw motor is not powered | Chassis driving tests with no yaw motor |
| `MOTOR_BENCH_RAW` | Raw turret motor commands from the GUI | Only on PR #33's branch `bench/turret-raw-cmd` (not on `main`) |
| `REF_POWER_LIM` | Turns the referee power limiter on | Only for the dry run in 4.3 and for A1 |

Build from CubeIDE: select the project, F5 (refresh), Project, Clean, Project, Build (expect 0 errors and the usual 6 warnings). First time: Run, Debug Configurations, STM32 C/C++ Application, `darkstd Debug`; Debug probe = ST-LINK (ST-LINK GDB server), Interface = SWD, Reset behaviour = Connect under reset, "Enable live expressions" ticked. After that F11 to flash and F8 to resume. The target sits halted at `main()` after F11, so Live Expressions show zeros until you press F8.

Wrong build symptoms: a Live Expressions value like `0xe4000004`, or a variable "no symbol", means the `.elf` does not match what is flashed (or the branch does not have that variable). Rebuild and reflash.

### 3.3 How to read values

Either of:

1. **CubeIDE Live Expressions** (Window, Show View, Live Expressions). Add the variables a test names.
2. **The bench logger and GUI** (`bench_log.py` on the `bench/2026-10-29` branch; the GUI under `tools/bench/` on PR #33). The logger reads the same firmware variables over the ST-Link with pyOCD without halting, and writes one folder per run (`data.csv`, `events.csv` with typed notes, `meta.json`). Commands: `setup`, `check`, `flash`, `run PROFILE -l LABEL -d SECONDS`, `profiles`, `pack`. Profiles used so far: `testA` (chassis), `turretA` (turret online and Test A), `turretdir` (directions and centres). Type a note in the GUI **at the moment** you do something physical (unplug a lead, tilt the barrel), not before, or the timing cannot be checked afterwards.

Register read without halting the CPU (CAN error status; CAN1 `0x40006418`, CAN2 `0x40006818`):

```
py -m pyocd commander -t cortex_m -M attach -f 1800000 -c "read32 0x40006418 4"
```

In the ESR value, LEC is bits 6 to 4: **3 = ACK error** (nobody answers: power, lead, ID, termination), **5 = bit dominant error** (something is driving the wire the opposite way: CAN_H and CAN_L reversed). TEC is bits 16 to 23, REC bits 24 to 31; both should be 0 on a healthy bus.

### 3.4 `g_motor_fault`: the number to learn

The error task checks every motor's last-seen time every 1.5 s and sets one bit per **missing** motor. A change takes up to about 2.5 s to show.

| Bit | Value | Motor | Bus |
|---|---|---|---|
| 0 | 1 | Chassis FR | CAN2 |
| 1 | 2 | Chassis FL | CAN2 |
| 2 | 4 | Chassis BL | CAN2 |
| 3 | 8 | Chassis BR | CAN2 |
| 4 | 16 | Left flywheel | CAN1 |
| 5 | 32 | Right flywheel | CAN1 |
| 6 | 64 | Feeder | CAN1 |
| 7 | 128 | Pitch | CAN1 |
| 8 | 256 | Yaw | CAN2 |

Read it as "which motors are missing". All nine absent is $511$. A robot with only the four chassis drivers connected reads $496 = 16 + 32 + 64 + 128 + 256$. Everything online reads **0**. With the chassis, left flywheel, pitch and yaw online (right flywheel and feeder absent) it reads $32 + 64 = 96$.

### 3.5 Wheel and motor index maps

Chassis (`chassis_wheel[i]` and `g_chassis_raw_cmd[i]`):

| Index | Driver | CAN ID | Corner |
|---|---|---|---|
| 0 | #1 | 1 | FL (front-left) |
| 1 | #2 | 2 | BL (back-left) |
| 2 | #3 | 3 | BR (back-right) |
| 3 | #4 | 4 | FR (front-right) |

Turret IDs the firmware expects:

| Device | Controller | ID | Bus | Feedback frame | Fault bit |
|---|---|---|---|---|---|
| Right flywheel M3508 | C620 | 1 | CAN1 | 0x201 | 5 |
| Feeder M2006 | C610 | 2 | CAN1 | 0x202 | 6 |
| Left flywheel M3508 | C620 | 3 | CAN1 | 0x203 | 4 |
| Pitch GM6020 | built in | 4 | CAN1 | 0x208 | 7 |
| Yaw GM6020 | built in | 1 | CAN2 | 0x205 | 8 |
| Chassis DM-S3519 | DM3520 #1 to #4 | 1 to 4 | CAN2 | 0x201 to 0x204 | 1, 2, 3, 0 |

### 3.6 Two wiring rules found on the bench

(Details are in the README section "Wiring rules from the 29 Oct bench".)

- The Dev Board C to DM3520 CAN link only works with CAN_H and CAN_L **crossed** compared with the leads we first used. The single cross belongs **in the slip-ring path**, never at the Dev Board C end, because the yaw GM6020 shares those pins and must not be crossed.
- The referee UART lead must be **crossed** (PM02 Tx to board Rx). A straight lead passes nothing.

---

## 4. The tests

Each entry says why we run it, what it needs, how to do it, and what counts as a pass.

### 4.1 Test A: motor-offline detection (PR #16)

**Why:** before PR #16 the firmware could raise false motor faults from a timestamp race. Test A proves that unplugging one motor sets exactly that motor's bit and nothing else, and that replugging clears it.

**Needs:** the robot on blocks, drivers on CAN, `main` build, no remote needed (without the remote the wheels get no commands). Do **not** Suspend the debugger.

**Steps**

1. Flash `main` (add `CAN_UNCLAIMED_SNIFF` if you want to see stray frames). Live Expressions: `g_motor_fault`, `chassis_wheel` (expand `[0]..[3]` and `last_time[0]`).
2. Healthy check: all four `last_time[0]` change constantly. After about 3 s `g_motor_fault` is the **baseline** for whatever is connected (chassis only on CAN2: **496**; see 3.4).
3. Unplug one driver's 2-pin CAN lead at the ESC centre board. Within about 1 to 2.5 s the matching bit sets. Plug it back in; it clears within about 1.5 s.
4. Repeat for each driver. Expected, from a chassis-only baseline of 496:

| Driver unplugged | Corner | Expected `g_motor_fault` |
|---|---|---|
| #1 | FL | 498 |
| #2 | BL | 500 |
| #3 | BR | 504 |
| #4 | FR | 497 |
| Whole CAN2 lead at the board | all four | 511 |

5. When the turret is connected, repeat with each turret motor from its own baseline (see 4.8). Type the note in the GUI **when you pull the lead**.

**Pass:** the right single bit sets and clears every time, nothing else changes, no spurious faults over a few minutes.

### 4.2 Test B: referee link (PR #15)

**Why:** the referee UART used a circular DMA buffer that was processed twice, so frames were counted about 1.3 to 1.7 times too often (the "duplicate bug"). PR #15 fixed that and added a link reset when the line goes silent or the parser gets stuck. Test B measures the rate against the real referee.

**Needs:** the MC02 and PM02 linked by the M8 cable, 24 V into the PM02, the PMM powering the robot, MC02 **Offline Mode on** (Debug Option menu), and the **crossed** 3-pin UART lead from the PM02 student serial port to the board's 3-pin port (silkscreened "UART1" on the case, which is USART6 in the firmware). Wire by signal: PM02 G to board GND, PM02 Tx to board Rx, PM02 Rx from board Tx. Buzz the lead with a multimeter first.

**Steps**

1. Power on. The MC02 will show missing modules (armour, light indicator and so on). That is expected.
2. MC02: Robot ID Setup, **Red 3** (Standard).
3. Flash `main`. Live Expressions: `ref_power_data_txno`, `ref_robot_data_txno`, `g_ref_rx_bytes`, `g_ref_link_resets`, `ref_robot_data` (expand `robot_id`), `ref_power_data` (expand `buffer_energy`).
4. **Rate check, 60 s on a stopwatch.** Write down `ref_power_data_txno`, `ref_robot_data_txno`, `g_ref_link_resets`. Wait 60 s. Write them down again.
5. **Silence and recovery:** note `g_ref_link_resets`, unplug the UART lead at the board for about 10 s, replug.

**Pass**

| Check | Expected |
|---|---|
| `g_ref_rx_bytes` | rises steadily |
| `ref_power_data_txno` over 60 s | about +600 (the MC02's true rate is 9.74 Hz); **not** about +1200 |
| `ref_robot_data_txno` over 60 s | about +600 |
| `ref_robot_data.robot_id` | 3 |
| `g_ref_link_resets` over the 60 s | +0 |
| `g_ref_link_resets` during the 10 s unplug | about +5 (one per 2 s) |
| After the replug | counters resume within a few seconds; resets stop rising |

**Not covered by the real referee:** 0x0003 (HP) only comes from a server and 0x0207 only when a projectile passes the speed monitor. The frame simulator `tools/ref_frame_sim.py` (on `main`) covers those through a 3.3 V USB-UART adapter: GND to board pin 1, adapter TX to pin 3 (board RX), VCC not connected. Modes: `--mode stream`, `--mode burst`, `--pause-at N --pause-for M`.

### 4.3 Referee extras

Run these with the referee connected (same setup as Test B).

**a. Offline values.** Write down `ref_robot_data` (`robot_id`, `robot_level`, `current_HP`, `maximum_HP`, `shooter_barrel_cooling_value`, `shooter_barrel_heat_limit`, `chassis_power_limit`, the three `power_management_*_output` flags) and `ref_power_data.buffer_energy`. These are sanity values for decoding, not match limits. Known offline values (Red 3): robot_id 3, level 1, HP 200/200, cooling 40, heat limit 240, chassis power limit 80, all PM outputs on, **buffer_energy 0**.

**b. Team mapping.** MC02: Blue 3. Reset the board (the HUD reads the ID once at start-up). Expect `ref_robot_data.robot_id` 103 and `g_client_team` 1. Back to Red 3 and reset: 3 and 0. Changing the MC02 robot ID power-cycles the whole robot, so unplug the ST-Link USB first.

**c. `REF_POWER_LIM` dry run.** Local edit: uncomment `REF_POWER_LIM`. Live: `g_referee_limiters` (`wheel_buffer_limit`), `ref_power_data.buffer_energy`. With the buffer at 45 J or more (`BUFFER_FULL`) the limit should be 1.0. Below that it falls linearly to a floor of 0.25:

$$
\text{limit} = \frac{E_{buf}}{45}\,(1 - 0.25) + 0.25, \qquad E_{buf} < 45\ \text{J}
$$

An offline MC02 reports $E_{buf} = 0$, which pins the limit at 0.25 (found 29 Oct; fixed by PR #28 by ignoring the buffer until a non-zero value has been seen). The real test (limit dips under load and recovers) needs the chassis driving with a live referee. Restore the config afterwards.

### 4.4 IMU baseline and gyro calibration (PR #21)

**Why:** the gyro had no bias calibration, so yaw drifted several degrees a minute. PR #21 averages the gyro while still at boot.

**Needs:** the board untouched and the bench still. Do not touch it while it runs.

**Steps**

1. Live: `imu_heading` (`yaw`, `pit`), `g_gyro_cal_status`, and `imu_data` (`gx`, `gy`, `gz` and the offsets in `bsp_imu.c`).
2. Status values: 255 not run, **0** running, **1** OK (a still window was found), **2** degraded (timed out; kept the quietest window's offsets), **3** failed (timed out before one full window; offsets 0), **4** rejected (timed out and the bias was over the limit; offsets forced to 0).
3. At rest: status should reach **1** within about 0.5 s; the offsets match the bias; `gx`, `gy`, `gz` sit near 0.
4. Drift: write `imu_heading.yaw` at 0 and 5 min. Pass is clearly less drift than the uncalibrated build.
5. Moving at boot: reset while rocking the board for the first 3 to 4 s. Expect status 2 (degraded) or 4 (rejected, offsets 0) after about 3 s, **not a hang**. Reset again, still: back to 1.

Conversions: $1\ \text{LSB} = 2.66\times10^{-4}$ rad/s and $\omega\,[°/\text{s}] = \omega\,[\text{rad/s}] \times 57.3$.

### 4.5 LED colour check

**Why:** the status LED looked inverted. Halt the CPU in pyOCD and write the TIM5 channels: CCR1, CCR2, CCR3. Note each channel's colour and whether 0 or 255 is "on". Result (29 Oct): **0 is on**, CCR1 = blue, CCR2 = **green**, CCR3 = **red**. Fixed by PR #27.

### 4.6 Todo 8 chassis steps B1 to B10

The DM-S3519 wheels are driven by DM3520 drivers running Damiao's 1-to-4 firmware, which looks like a C620 to the Dev Board C. B1 to B10 prove that mapping.

**Setup:** robot on blocks (B1 to B8) with `CHASSIS_BENCH_LIMITS` and `CAN_UNCLAIMED_SNIFF`; `BENCH_NO_MOTORS` if the yaw motor is not powered. Live Expressions: `chassis_wheel` (`raw_data.angle[0]`, `raw_data.rpm`, `raw_data.temp`, `last_time[0]`), `g_chassis_raw_cmd`, `g_motor_fault`, `g_chassis_fb_stale`, `g_chassis_tx_errors`, `g_can_unclaimed`, `g_remote_cmd.right_switch` (1 = up/shutdown, 3 = middle, 2 = down). To change a raw command, type a new value in Live Expressions; if it will not accept it, Suspend, edit, Resume (only with the wheels stopped).

| Step | What it checks | How | Pass |
|---|---|---|---|
| **B1** feedback | All four drivers talk, byte order of feedback is right | Right switch up. Check `last_time[0]` changes on all four, `g_chassis_fb_stale` 0, no 0x201 to 0x204 in `g_can_unclaimed`. Turn each wheel by hand. | Angle climbs or falls smoothly through 0 to 8191 on the right index; temp is a room temperature; by hand clockwise from outside gives positive rpm |
| **B2** which wheel | Index to corner map | Right switch middle. `g_chassis_raw_cmd[0] = 257` (try 514, 771 if nothing). Right switch up, back to 0. Repeat for 1, 2, 3. | 0, 1, 2, 3 turn FL, BL, BR, FR |
| **B3** command byte order | Big-endian `0x200` frame | One wheel: 257 vs 256 (or 514 vs 512, 771 vs 768) | Both turn about the same. If 256 barely moves it is little-endian: stop |
| **B4** direction | Sign of a positive command | Small positive command per wheel | Wheel turns clockwise looking from outside the robot and rpm reads positive |
| **B5** CAN loss | Does the driver stop if CAN goes away? **Gate for all driving.** | One wheel at a slow command, unplug the chassis CAN lead at the Dev Board C | Wheel stops within a fraction of a second. If it keeps turning, battery off and tell Mark |
| **B6** shutdown frame | Right switch up stops the wheel | Wheel turning, flick right switch up | Stops straight away |
| **B7** top speed | Does the driver's `MAX_SPD` cap the speed? | One wheel, raw command 300, 600, 900, 1200, 1500, a few seconds each | Records the highest steady rotor rpm |
| **B8** `Imax` | What does ±16384 mean in amps? | A question for the seniors. Nothing to do on the robot | Done 16 Nov 2026 (Tanush): ±20 A full scale, C620 scale, 1 count = 1.22 mA |
| **B9** signs (and hand, mecanum only) | Sign of the VX, VY and YAW columns | Floor. See below | Spin, forward and right all go the right way |
| **B10** `OMNI_R` | Centre-to-wheel radius | Tape measure | Done 12 Nov 2026 for the omni wheels: $R = 21.8$ cm, wheel 154 mm |

**B9 in detail (floor, lots of space):**

**Omni wheels (the robot since 12 Nov 2026, `WHEELS_OMNI`):** skip step a; omni wheels have no hand. In the table, a sideways or diagonal result means a wheel on the wrong corner (check #1 = BR, #2 = FR, #3 = FL, #4 = BL) or a single wrong sign, not a hand to switch. The `OMNI` table's VX column was derived for `rel_horizontal` = +left, so D / stick-right should already strafe right.

a. *Hand check (mecanum only).* Stand so the wheel's axle runs left to right in front of you, look down at the rollers on top. Write `\` or `/` for each wheel. All four must match. `\` is hand A (the default); `/` is hand B (set `MECANUM_45_HAND` to `MECANUM_45_HAND_B` in `darknus_2026_wheels.h` and rebuild).

b. *Turn chassis-follow off* (local edit): set `CHASSIS_YAW_KP`, `KI` and `KD` to 0, so a wrong yaw sign does not spin the chassis away from the gimbal.

c. *Drive*, right switch down, small short stick inputs, video each move:

| Order | Motion | Right way | Opposite way | Sideways |
|---|---|---|---|---|
| 1 | Spin (spinspin dial, lowest rate) | YAW column OK | negate all four `*_YAW_MULT` | n/a |
| 2 | Pure forward | VY column OK | negate all four `*_VY_MULT` | **wrong hand**: switch `MECANUM_45_HAND`, never single signs |
| 3 | Pure right | VX column OK | negate all four `*_VX_MULT` | wrong hand |

Always flip a **whole column**, never a single wheel. Rebuild and retest after each change.

d. *Chassis-follow back on:* restore the two gains. The chassis must turn **towards** the gimbal. If it turns away, stop and tell Mark.

**B7 background:** the driver's `MAX_SPD 1200` is **not** a rotor-rpm cap (measured about 8,500 rotor rpm no load against `DM3519_MAX_RPM` 8353).

### 4.7 Motor IDs and CAN termination

Do this with each controller powered **alone**, its CAN lead unplugged, 24 V into its XT30, motor connected.

**C620 (flywheels) and C610 (feeder), "Separate ID Setting":**

1. Wait for the normal green blink.
2. Press SET **once** (short press). The LED goes **off**.
3. Press SET N more times (short presses): N = the ID. The LED blinks orange per press.
4. Leave it alone for 3 s (it saves).
5. Power-cycle. It should blink green N times, pause, repeat.

IDs: right flywheel C620 = **1** (one extra press), feeder C610 = **2**, left flywheel C620 = **3**.

**Feeder only:** calibrate the M2006 on first use (feeder unloaded, hands clear): from normal, press and **hold** SET until the LED blinks green quickly, release; the motor turns itself, then stops. Blinking red quickly means it failed.

**GM6020 (pitch, yaw):** four DIP switches on the motor, power off to set them. Switches 1, 2, 3 are ID bits 0, 1, 2 (ID 000 is invalid); switch 4 is the 120 Ω terminator. Pitch = ID **4** (switch 3 ON, 1 and 2 OFF). Yaw = ID **1** (switch 1 ON, 2 and 3 OFF). Check the blink count on power-up (4 and 1). A **solid orange** LED later means the motor is in current mode and ignores our voltage frames (fix in RoboMaster Assistant, not the DIP switch).

Do not give any ESC an ID of 5 to 8: it would share the `0x1FF` command frame with the GM6020s.

**Termination (each bus needs exactly two 120 Ω, one at each end):**

- Current decision: both GM6020 switch 4 **OFF** (assuming the Dev Board C terminates its own end), the **left flywheel C620 ON** (far end of CAN1), the right flywheel C620 and feeder C610 OFF. The chassis end of CAN2 is left as it is (it works).
- If a bus is flaky (a fault bit flickers on a plugged-in motor, or TEC/REC climb), flip that bus's GM6020 switch 4 ON.
- Meter check, everything powered off, across CAN_H and CAN_L at a spare centre-board port: about **60 Ω** is correct, about 120 Ω means one terminator, about 40 Ω means three.

### 4.8 Turret online check

Add the turret motors one at a time and watch the bit clear. Start with the chassis on CAN2 (baseline **496**).

| Plug in | Expected `g_motor_fault` |
|---|---|
| (nothing on CAN1) | 496 |
| Right flywheel C620 (ID 1) | 464 |
| Feeder C610 (ID 2) | 400 |
| Left flywheel C620 (ID 3) | 384 |
| Pitch GM6020 (ID 4) | 256 |
| Yaw GM6020 (ID 1), second CAN2 port, **straight** DJI lead | 0 |

(If you plug them in a different order, just subtract each motor's bit value from the previous number.)

How to read a surprise:

- **The wrong bit clears:** the ID is wrong. The firmware decodes by ID. Redo 4.7.
- **An entry in `g_can_unclaimed`:** the device is on a bus or ID nothing claims. The bus and frame ID say which.
- **Nothing changes and nothing is unclaimed:** no frames arrive. Stop the GUI (it holds the ST-Link) and read the CAN ESR (3.3).
- **Orange double blink on a controller:** two devices share an ID.

The yaw step is the robot's real CAN2 wiring (yaw straight at the Dev Board C, chassis behind the crossed lead). If any chassis bit sets, or the yaw bit stays set, unplug the yaw lead at once.

### 4.9 Directions D1 to D5

**Why:** the firmware assumes a sign for each motor. A row that comes out the other way is a **config change**, never a PID sign flip.

**Needs:** PR #33's branch `bench/turret-raw-cmd` (`MOTOR_BENCH_RAW`), remote on and paired, GUI. In this build each turret motor gets exactly the GUI value or 0. Before any motor row: with the remote on, `g_remote_rx_count` climbs; switch the transmitter OFF and it must stop and `g_turret_raw_dbg.reason` must show "no remote". Chassis wheel rows stay at 0. **If the LI01 light bar is fitted, detach it** (or keep yaw clear): the barrel sweeps into it.

| # | Motor | Command | Look at | Needs | If the other way |
|---|---|---|---|---|---|
| D1 | Right flywheel (ID 1) | +500 | which way the wheel surface moves at the gap where the ball passes | + moves the gap surface **towards the muzzle** | see D2 |
| D2 | Left flywheel (ID 3) | -500 | same | - moves the gap surface towards the muzzle | both wrong: `FRICTION_INVERT 1`; one wrong: not mirror-mounted (mechanical) |
| D3 | Feeder (ID 2) | +300 | which way it turns | + feeds towards the flywheels | `FEEDER_INVERT -1` |
| D4 | Pitch (ID 4) | +800, short pulse | barrel up or down; `imu_heading.pit` | + must make `imu_heading.pit` **increase** | flip `IMU_PITCH_INVERT` (decide with Mark) |
| D5 | Yaw (ID 1) | +800 | gimbal CW or CCW from above; `imu_heading.yaw` | + must make `imu_heading.yaw` **increase** (CCW positive) | decide with Mark (touches `IMU_YAW_INVERT`) |

Caps enforced in firmware: flywheels ±1500, feeder ±1000, GM6020 ±3000. Start the gimbal motors at ±800 and raise only if nothing moves. Pitch has hard stops: short pulses.

### 4.10 Launcher L1 to L6

**Why:** runs the real launcher code (todo 6 switch logic and the flywheel speed loop) on the real motors. **No projectiles, no hopper loaded.** Unplug or power off both GM6020s first, because the gimbal loop runs as soon as the right switch leaves "up" with untuned gains.

| # | Do | Expect |
|---|---|---|
| L1 | Remote on, right switch out of up, left switch **down** | Nothing turns |
| L2 | Left switch **middle** | Both flywheels spin up: right to about +6355 rpm, left to about -6355 rpm; feeder still |
| L3 | Hold 30 s in L2 | Both within `LAUNCHER_MARGIN` (300 rpm) of 6355 and of each other; no oscillation |
| L4 | Left switch **up** (fire) | Feeder turns only once both flywheels are in range, towards the flywheels |
| L5 | Jam the feeder with a **stick** for about 1 s | Reverses for 50 ms, then tries forward again |
| L6 | Right switch **up** from L4 | Current goes to about 0 within about 50 ms; coast down |

Starting gains: `FRICTION_KP 5`, `KI 0`, `KD 0`. If L2 oscillates or sits well below 6355, write it down: that is tuning, not a failed test.

### 4.11 Gimbal centres, stops and IMU signs

Remote off (the GM6020s are sent zero, so they drag a little: move slowly).

1. **Yaw centre:** point the barrel straight forward; read `yaw_motor.raw_data.angle[0]`; that is `YAW_CENTER`.
2. **Pitch centre:** barrel level (phone level on the barrel); read `pitch_motor.raw_data.angle[0]`; that is `PITCH_CENTER`.
3. **Pitch stops:** gently to each stop, read `angle[0]`. Convert each to radians after wrapping the difference into $[-4096, 4096)$ ticks:

$$
\theta = (e - e_c)\cdot\frac{2\pi}{8192}\ \text{rad}
$$

   Set `PITCH_MAX_ANG` and `PITCH_MIN_ANG` about 0.05 rad inside each stop.
4. **IMU signs** (Dev Board C mounted on the tilting part): tilt the barrel up, `imu_heading.pit` should rise; turn the gimbal left (CCW from above), `imu_heading.yaw` should rise. Do one clean 5 s tilt for pitch.
5. Gyro calibration boot on the mounted board: keep it still for about 1 s at power-on, `g_gyro_cal_status` should be 1.

### 4.12 Board-only checks A1 to A4

These need only the Dev Board C and the ST-Link (no motors).

**A1: stale power-limit fallback (PR #29, branch `fix/power-limit-stale-0202`).** Local edit: `#define REF_POWER_LIM`. Live: `g_ref_power_limit_applied`, `g_referee_limiters.wheel_buffer_limit`, `g_ref_link_resets`. Run `python tools/ref_frame_sim.py --mode stream --pause-at 20 --pause-for 3`.

| Time | `g_ref_power_limit_applied` |
|---|---|
| First frame to 19.9 s | 1.0 (60 J, above the 45 J full threshold) |
| From 19.9 s plus the stale time (20.4 s at 500 ms) | 0.5 |
| First frame after the pause (about 23 s) | 1.0 |

Also stop the sim for 30 s: it must sit at 0.5 the whole time and never return to 1.0.

**A2: IMU heater (PR #30, branch `feat/imu-heater`).** Local edit: uncomment `IMU_HEATER`. Live: `g_imu_temp_c`, `g_imu_heater_duty`, `g_imu_temp_errors`, `g_imu_temp_reads`. Pass: temperature rises from room temperature to about 40 °C and holds within about ±0.5 °C; duty starts at 0.5 and falls to a steady value; `g_imu_temp_errors` stays 0; the heater area is warm, not hot. Record the minutes to get within 1 °C of 40.

**A3: gyro calibration cold vs warm** (same build as A2). Board unpowered for 15 min and untouched. Cold calibration, log yaw for 10 min and compute drift for minutes 0 to 2 (warming) and 8 to 10 (warm). Then, without powering off, restart the debug session (warm calibration) and log 5 min. If the cold-calibrated drift once warm is clearly worse than the warm-calibrated drift, a warm re-calibration is worth building.

**A4: battery voltage.** Multimeter on the DJI battery: model, voltage before and after a session, and under load during the top-speed check. Used to interpret top speed and set low-battery thresholds.

### 4.13 Mechanical gate and top-speed check

**Mechanical gate (before the chassis drives on the floor).** All of these must pass; if any fails, stop and the floor tests wait.

- Every motor mount screw present and tight (threadlocker where the design calls for it).
- Every wheel hub fastened; wheel retention (collar or end screw) on all four.
- Frame and plate fasteners all present; nothing held by a single screw "for now".
- Battery strapped, cannot slide or fall out.
- Dev Board C, centre boards and drivers mounted, not hanging by their cables.
- All cables tied away from wheels and rollers.
- **Lift test:** lift the robot 5 cm by the frame, hold 5 s, gently shake. Nothing shifts, sags or rattles loose.
- **Push test (unpowered):** push it a metre forward and sideways. All wheels roll, rollers spin, nothing rubs.
- Stops in reach: right switch practised, battery switch reachable, a spotter ready.

**Top-speed check** (on blocks, same setup as B7). One wheel, raw command **1500**, a few seconds. Record the steady `raw_data.rpm` and the battery voltage at that moment. Do the same on one more wheel. Keep `DM3519_MAX_RPM` at 8353 if the reading stays above about 8,350 at the battery voltage you would start a match with; if lower, the constant comes down to roughly that reading. Never raise it: 1.0 must be a speed every wheel can always reach, or the mecanum mix loses its ratios when one wheel saturates.

---

## 5. Results so far

| Date | Test | Result |
|---|---|---|
| 29 Oct | Test A on CAN1 (flywheel, feeder slots) | Pass, correct single bit each time |
| 29 Oct | Test B, real referee, offline | Pass: 9.74 Hz each for 0x0201 and 0x0202, no duplicates, resets +0 live, one per 2 s silent, recovery about 1.4 s. The old `main` counted 12.27/s and 16.43/s (duplicate bug confirmed) |
| 29 Oct | CAN H/L finding | DM3520s only work with H/L crossed; UART lead also had to be crossed |
| 29 Oct | LED | Inverted and red/green swapped (fixed by PR #27) |
| 29 Oct | IMU baseline vs #21 | 6.5 °/min uncalibrated vs 0.4 to 0.6 °/min calibrated; moving at boot gives status 2, no hang |
| 30 Oct | Test A on CAN2 (chassis) | Baseline 496, all four chassis bits clear |
| 30 Oct | #21 re-bench | Still boot: status 1, drift 0.37 °/min; rocked: status 4, offsets 0, no hang |
| 30 Oct | Test B re-run on `main` | Pass |
| 30 Oct | B1 to B7 | **Pass.** B5 (CAN loss) and B6 (shutdown) stop the wheel; B7: about 8,500 rotor rpm no load, `MAX_SPD` is not a cap |
| 31 Oct | Turret IDs, online (partial) | Left flywheel (3), pitch (4), yaw (1) online with the chassis: `g_motor_fault` 96 |
| 31 Oct | Turret Test A (bits 4, 7, 8) | Pass, one bit per pull |
| 31 Oct | CAN H/L cross location | Settled: in the slip-ring path, not at the Dev Board C |
| 31 Oct | Centres and signs | `YAW_CENTER` 2631; `PITCH_CENTER` 1112 (provisional, no barrel); yaw signs match config; pitch IMU sign open |
| 16 Nov | B8 `Imax` | Answered by Tanush: ±16384 = ±20 A full scale (C620 scale), 1 count = 1.22 mA |

**Not yet done (as of 2 Nov):** B8 (a question; answered 16 Nov), B9, B10, top speed, right flywheel and feeder online, D1 to D5, L1 to L6, pitch sign and stops with the barrel on, A1 to A4, gimbal closed loop, referee on the robot. Today's plan is in the README under "Week plan: 2-8 Nov 2026".

---

## 6. What to send back

After any session, send Mark: the GUI run folders (the GUI's "Pack runs" button), or the Live Expressions values you wrote down; the pass/fail for every numbered step you did; the values the test asks you to record (rpm at each raw command, `g_motor_fault` per step, drift in °/min and so on); photos of any wiring you changed; and anything odd (noises, faults, `g_chassis_tx_errors`, `g_chassis_fb_stale`, `g_can_unclaimed` entries). Then `git restore` the config files so no bench defines are committed.
