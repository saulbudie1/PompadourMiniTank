# Chassis motor conversion: M3508 to Damiao

This was the brief for todo 8. The chassis wheels have since been converted
to Damiao DM-S3519s (see "Done (todo 8)" at the bottom); the flywheels still
run on DJI M3508s through C620 ESCs. The M3508 trainer no longer exists.

## Read this first

Everything about the Damiao motors themselves is on the team Notion, on the
**Damiao Motors** page and its **DM Multi-mode** sub-page: control modes, the
CAN protocol, wiring, the DM tool, flashing the motors and setting their IDs,
and how a DM motor differs from a DJI one on the bus. Start there, not here.

This file only lists where this codebase assumes an M3508, so you know what
you are changing.

## Where the code assumes an M3508

- `Core/utils/Inc/motor_config.h`
  Motor limits (`M3508_MAX_OUTPUT`, `M3508_MAX_RPM`, `M3508_GEARBOX_RATIO`),
  the list of `TYPE_` defines, and the CAN id defines.

- `Core/utils/Src/motor_config.c`
  `set_motor_config()` sets a motor's limits and encoder range from its type.
  `CAN_set_motor_output()` picks which CAN frame a command is sent in, and
  which two bytes of that frame the motor reads.

- `Core/utils/Src/can_msg_processor.c`
  `parse_can_message()` decides which feedback ids belong to which motor.
  `convert_raw_can_data()` unpacks the feedback bytes into the motor struct.

- `Core/Tasks/Src/movement_control_task.c`
  `chassis_init()` sets the wheel motor type, limits and gear ratio.
  `send_chassis_current_to_motor()` sends the four wheel commands.
  `chassis_motion_control()` caps the wheel RPM.

- `Core/robot_config/darknus_2026_config.h`
  The speed and acceleration scale note, `CHASSIS_MAX_CURRENT`, and the motor
  ID and CAN section.

- `Core/Tasks/Src/launcher_control_task.c`
  `launcher_init()` sets the flywheel motor type, if the flywheels are changed
  over as well.

## Already in the codebase

Damiao motors are an option for pitch and yaw, and since todo 8 for the
chassis wheels (see below). Search for `TYPE_DM4310_DJI_MODE`,
`TYPE_DM3519_DJI_MODE` and `CAN_DM_` to see what a DM motor needs in this
code, and compare that against what the Notion pages describe.

## Afterwards

Expect to redo the PID tuning. A different motor means a different current
scale and a different top speed, so the old gains will not fit.

## Done (todo 8)

The chassis wheels are DM-S3519 motors on DM3520-1EC drivers, and the default
build is this robot (the M3508 trainer no longer exists). Flywheels stay
M3508, gimbal stays GM6020.

**Firmware naming.** All four drivers run Damiao's **1-to-4 firmware**
(`APP_DM3519_V6641_06.bin`, FW REV 6.6.4.1 read back on all four). On our
drivers that firmware speaks the **C620 format**, so in code it is
`DM3519_PROTO_3508_CLONE`. `DM3519_PROTO_1TO4` is the vendor note's
description of 1-to-4 (`0x3FE` / `0x301`, output rpm x 100), which these
drivers do **not** use; it stays selectable until PR 2.

### Switches (`Core/robot_config/darknus_2026_config.h`, `darknus_2026_wheels.h`)

| Define | Default | What it does |
|---|---|---|
| `CHASSIS_MOTOR_TYPE` | `TYPE_DM3519_DJI_MODE` | `TYPE_M3508` only keeps the C620 path compiling (CI); same IDs and layout. |
| `DM3519_PROTOCOL` | `DM3519_PROTO_3508_CLONE` | Command `0x200`, feedback `0x201-0x204`. `DM3519_PROTO_1TO4` = vendor note (`0x3FE`, `0x301-0x304`). |
| `DM3519_FB_RPM_SCALE` | `1.0` (clone), `19.2/100` (1-to-4) | Raw speed field * this = rotor-equivalent rpm. Clone value proven. |
| `FR/FL/BL/BR_MOTOR_ID` | `1 / 2 / 3 / 0` | Array index = driver CAN ID - 1: BR #1, FR #2, FL #3, BL #4 (confirmed 12 Nov 2026; was FL #1, BL #2, BR #3, FR #4 until then). |
| `WHEELS_OMNI` | on | 45 degree X mount, omni wheels (the robot since 12 Nov 2026). `-DWHEELS_MECANUM_45` / `-DWHEELS_MECANUM_RECT` pick another layout. |
| `OMNI_WHEEL_DIA`, `OMNI_R` | `15.4`, `21.8` | cm, measured 12 Nov 2026: omni wheel diameter (`WHEEL_CIRC` = pi * d = 48.38) and chassis centre to the middle of a wheel. `OMNI_R` only scales the `YAW` column. |
| `WHEELS_MECANUM_45` | off | 45 degree X mount, four mecanum wheels of one hand. Kept for reference. |
| `MECANUM_45_HAND` | `MECANUM_45_HAND_A` | Top rollers `\` = A, `/` = B. Hand B is a different table, not a sign flip. Set from step B9. |
| `MECANUM_45_R` | `25.33` | cm, chassis centre to the middle of a wheel's contact patch, from CAD (wheel hubs at radius 253.3 mm); tape check pending (B10). Only scales the `YAW` column; translation and wheel directions don't depend on it. |
| `CHASSIS_BENCH_LIMITS` | off | Caps wheel targets at `CHASSIS_BENCH_RPM` (600, ~31 output rpm) and current at `CHASSIS_BENCH_MAX_CURRENT` (1500), and enables `g_chassis_raw_cmd[4]`. |
| `CAN_UNCLAIMED_SNIFF` | off | Records frames no motor claims in `g_can_unclaimed[8]`. |

Speeds stay in rotor rpm (rotor-equivalent for the DM3519: output rpm * 3591/187),
so the normalised speed scale and the gains keep their meaning. With DM3519,
1.0 = 8353 rpm = 435 output rpm = 3.46 m/s at the rim (M3508: 3.73 m/s). The
45 degree table uses translation multipliers of sqrt(2), so `MAX_SPEED` keeps
its m/s meaning; the physical top speed in that mount is 2.45 m/s. Its yaw
multiplier `MECANUM_45_R / WHEEL_CIRC` makes one unit of yaw the same rotation
rate as in `WHEELS_MECANUM_RECT`: with R = 25.33 cm, 1.0 yaw = u_max / WHEEL_CIRC ~= 7.25 rad/s,
and the wheels saturate at u_max / R ~= 13.7 rad/s. In a 45 degree mecanum X only two wheels
drive each pure translation; the other two freewheel on their rollers.

`WHEELS_OMNI` (the robot since 12 Nov 2026) uses translation multipliers of
1/sqrt(2) and yaw `OMNI_R / WHEEL_CIRC`, so `MAX_SPEED`, spin rates and the
chassis-follow gains keep the same meaning. With 154 mm wheels 1.0 = 3.51 m/s;
1.0 yaw = u_max / WHEEL_CIRC ~= 7.25 rad/s, and with R = 21.8 cm the wheels
saturate at ~16.1 rad/s. All four wheels drive every translation. Its VX column
is derived for `rel_horizontal` = +left (see the comment in
`darknus_2026_wheels.h`); the MECANUM_45 tables were written for +right and
are probably reversed in strafe (not fixed, not the active layout).

With DM3519 the **feedback gate** is on: if any wheel has not reported for
50 ms, all four outputs go to 0 and the PIDs reset (`g_chassis_fb_stale`
counts trips). DM temperature is D6 only (D7 is a constant 13 on V6641).

Live Expressions: `chassis_wheel[i].raw_data`, `chassis_wheel[i].last_time[0]`,
`g_can_unclaimed`, `g_chassis_raw_cmd`, `g_chassis_fb_stale`,
`g_chassis_tx_errors`, `g_motor_fault`.

### Bench procedure (before driving)

Build the default with `CHASSIS_BENCH_LIMITS` and `CAN_UNCLAIMED_SNIFF` on.
Robot **on blocks, wheels off the ground**, chassis battery, right switch
**up** to start.

Driver setup (already done, for re-flashing): flash and configure each
driver **alone** in the DM tool (Notion *DM Multi-mode*), CAN ID = its label.
Corners since 12 Nov 2026: BR #1, FR #2, FL #3, BL #4. Read back. **ExportParam** before changing
anything.

1. **B1 Feedback:** all four `last_time[0]` update; `g_motor_fault` bits 0-3
   clear; `g_chassis_fb_stale` stays 0; nothing from `0x201-0x204` in
   `g_can_unclaimed`. Turn each wheel by hand: its `raw_data.angle[0]` climbs
   smoothly.
2. **B2 Which wheel is which:** right switch out of shutdown, sticks centred.
   `g_chassis_raw_cmd[0] = 257` (0x0101, same in either byte order): **FL**
   turns slowly. Back to 0. Index 1 -> BL, 2 -> BR, 3 -> FR. Any mismatch:
   stop and fix the `*_MOTOR_ID`s, don't swap cables.
3. **B3 Command byte order:** one wheel, 257 then 256 (0x0100). Big-endian:
   both turn about the same. Little-endian: 256 reads as 1 and barely moves.
   Big-endian confirms the `0x200` clone format.
4. **B4 Direction:** positive raw command on each wheel: note which way it
   turns and that `raw_data.rpm` goes positive. Needed in B9.
5. **B5 CAN loss:** one wheel turning slowly, unplug the chassis CAN lead at
   the dev board. It must stop within a fraction of a second (`TIMEOUT: 1`).
   If not, the driver has no watchdog: **blocker for driving**, raise with
   seniors.
6. **B6 Shutdown frame:** wheel turning, right switch up: it stops.
7. **B7 Top speed and `MAX_SPD`:** one wheel, raw command in steps up to 1500
   (the hook's clamp). Record the highest `raw_data.rpm`. Near 8353 rotor rpm:
   fine. Flat at ~1200: the driver's `MAX_SPD 1200` is a cap; ask seniors for
   its unit, then raise it one driver at a time (ExportParam first, change
   only `MAX_SPD`, write at 1M baud, power-cycle, read back, check `ESC_ID`).
   Note whether the wheel accelerates slowly (`ACC 2`).
8. **B8 Imax:** answered 16 Nov 2026 by Tanush: +/-16384 = +/-20 A full
   scale (C620 scale), 1 count = 1.22 mA. Nothing to do on the robot.
9. **B9 Hand and signs.** With omni wheels (`WHEELS_OMNI`) skip the hand
   check: do spin, forward, right only; sideways or diagonal = wrong corner or
   a single wrong sign. For mecanum (after the same-hand wheels are fitted): visual check
   on all four (`\` = A, `/` = B). Set `CHASSIS_YAW_KP` and `CHASSIS_YAW_KI`
   to 0 first: chassis-follow runs whenever spinspin is off, the 45 degree
   `YAW` column is `+K` where the old RECT table had `-K`, and with the wrong
   sign follow turns the chassis away from the gimbal and keeps going. Check
   spin first; restore the follow gains once the `YAW` sign is right.
   Then on the floor, bench limits on, gimbal
   straight ahead: pure forward goes forward or backward -> hand right
   (backwards: negate all four `VY` entries); **sideways -> wrong hand**,
   switch `MECANUM_45_HAND`, don't touch signs. Same for pure right (`VX`)
   and spin (`YAW`).
10. **B10 `MECANUM_45_R`:** (omni: done, `OMNI_R` = 21.8 cm measured 12 Nov.) 25.33 cm from CAD. Verify R with a tape (opposite
    wheel centre planes = 506.6 mm). If it differs, set `MECANUM_45_R` and record
    the measured value.

Then (PR 2): set `MECANUM_45_HAND`, the column signs, and `MECANUM_45_R` only
if the B10 tape check disagrees;
delete the 1-to-4 path if B3 confirmed big-endian `0x200`; `DM3519_MAX_RPM`
from B7; fill in the table below. (`Imax` is already in the
`DM3519_MAX_OUTPUT` comment: B8, 16 Nov.)
Then retune (todo 3), starting with `CHASSIS_KD 0` and `CHASSIS_BENCH_LIMITS`
on.

### Bench results so far

| Item | Result |
|---|---|
| Firmware version | 6.6.4.1 (`APP_DM3519_V6641_06.bin`), all four |
| Feedback IDs | `0x200 + CAN ID` (`0x201-0x204`), standard, data, DLC 8, ~1000 frames/s |
| Feedback byte order | Big-endian (like C620) |
| Speed field scale | Rotor rpm, 1.0 (integrated speed = encoder turns within 0.4 %; B1 on 30 Oct: within 1 % on all four) |
| Gear ratio | 19.2032 (driver param `Gr`) |
| D6 / D7 | D6 = temperature; D7 = constant 13 (0x0D), unused |
| D4-D5 | Current, signed, in raw command units: each driver echoes its own command (257 -> 256, 512 -> 511, 1200 -> 1196), so the field reads amps x 819.2 (+/-16384 = +/-20 A, B8) |
| Feedback (B1) | All four online (`g_motor_fault` bits 0-3 clear) for 108 s, `g_chassis_fb_stale` 0, `g_chassis_tx_errors` 0, `g_can_unclaimed` empty, 23-24 °C. Turned clockwise by hand (from outside, looking along the axle to the centre): rpm positive on all four |
| Which wheel is which (B2) | 30 Oct: raw index 0 / 1 / 2 / 3 = FL / BL / BR / FR. **12 Nov (omni wheels fitted): BR / FR / FL / BL**, `*_MOTOR_ID` updated to match |
| Command frame / byte order (B3) | Big-endian `0x200` (C620 clone): 256 (0x0100) reads 256 in the current feedback, not 1 |
| Direction (B4) | +771 on each wheel: clockwise from outside, `raw_data.rpm` positive, all four |
| `Imax` for +/-16384 (B8) | **+/-20 A** full scale (C620 scale): 1 count = 1.22 mA, 819.2 counts per A. Source: Tanush, 16 Nov 2026. The DM-S3519 is rated 9.2 A, peak 20.5 A. The upstream DM 1-to-4 figure (+/-16384 = +/-10.26 A, `Current_To_Out` 16384/10.261194) is for the DM-J4310 on the `0x3FE` / `0x300 + ID` protocol, and does not apply to our V6641 drivers in the `0x200` C620-clone mode |
| Driver comms timeout (B5) | Stops on CAN loss: FL at ~700 rpm, CAN2 pulled at the board, the wheel stopped (observed; the stop time can't be logged with CAN out). `g_motor_fault` read 511 2.5 s after the last frame |
| Shutdown frame (B6) | FL at ~5,065 rpm, right switch up: current ~0 within one 50 ms sample, wheel coasted to 0 in 1.1 s |
| `MAX_SPD` cap? Unloaded top speed, rotor rpm (B7) | **Not a rotor-rpm cap.** ~8,500 rotor rpm (~442 output rpm) no-load, vs `DM3519_MAX_RPM` 8353. Steady FL rpm: 300 -> ~110, 600 -> 780, 900 -> 1,600, 1200 -> 5,380 then 8,495, 1500 -> 8,474-8,525. Current saturates at ~1,100-1,260 (voltage-limited) |
| Wheel hand (B9) | n/a: omni wheels fitted 12 Nov 2026 (`WHEELS_OMNI`) |
| Column signs VX / VY / YAW (B9) | |
| `MECANUM_45_R`, cm (B10) | 25.33 cm, from CAD, tape check pending (mecanum no longer fitted) |
| `OMNI_R`, wheel diameter (B10, omni) | 21.8 cm, 154 mm, measured 12 Nov 2026 |

B1-B7 were run on 30 Oct 2026 on `main` `f503743` with `CHASSIS_BENCH_LIMITS`,
`CAN_UNCLAIMED_SNIFF` and `BENCH_NO_MOTORS` on, robot on blocks; logs and
details in `bench/2026-10-30/RESULTS.md` on the `bench/2026-10-30` branch.
B8 was answered on 16 Nov 2026 (Tanush: +/-16384 = +/-20 A). B9 and B10 are
still open (they need the assembled robot on the floor).

`DM3519_MAX_RPM` stays at 8353 until PR 2, although B7 measured ~8,500 rotor
rpm with no load. On blocks the speed at a fixed current depends strongly on
gearbox temperature (771 gave 1,360 rpm cold and 4,800 rpm after running at
top speed), which is expected for open-loop current. No driver parameters
were changed; B7 shows `MAX_SPD` needs no change.
