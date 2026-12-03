# Bench GUI v3

One window, three tabs (**Tune**, **Tests**, **History**) for tuning and testing the DarkNUS Standard
on the bench. It replaces bench GUI v2 for daily use. Tools only: it works with the normal `main`
build (no bench macros, no firmware hooks) and never changes `darkstd/`.

**The remote's right switch is the stop.** The window has no alarms, no gates, no limits on what
you type and no confirm dialogs. A typed gain is written as typed.

## Install and run

Windows, Python 3.10+ (`py` launcher):

```bash
py -m pip install pyocd pyelftools
```

```bash
py tools\bench3\bench3.py
```

```bash
py tools\bench3\bench3.py --demo
```

- Default ELF: `darkstd/Debug/darkstd.elf` of this checkout (or of the main checkout when you run
  it from a git worktree). Another one: `--elf path\to\darkstd.elf`, or set it in Settings.
- Build the Debug configuration (it is `-g3`), so the ELF carries the `#define`s. Without them the
  window reads the robot_config headers at the ELF's git head and says "from source".
- Close the CubeIDE debug session first: only one program can use the ST-Link. The header says
  "ST-Link busy: close the CubeIDE debug session" when it is taken.
- `--demo` runs a fake board: first-order plants for every loop that respond to the gains you
  write, a remote/switch panel ("Demo panel"), and toggles. The chassis mixes with the build's own
  `*_MULT` table (omni when the build has none) and the robot moves the way its physical wheels say. The
  pitch barrel's gravity is the robot's 14 Nov fit (9850 cos(pit) - 8260 sin(pit)), and the demo firmware adds
  the build's `PITCH_GRAVITY_FF_COS` / `_SIN` (old `PITCH_GRAVITY_FF` as the cos term): main's values hold it
  at every angle, a one-term build sags.
  Toggles: wrong mecanum hand, **wheel on the wrong corner** (FR and FL swapped), **column reversed**
  (drives backwards on forward), feeder inverted, **feeder FSM bug** (PR #44's jam loop), **feeder
  stalled** (the motor doesn't turn: full current, rpm ~0, FIRING -> JAM -> FIRING as on 14 Nov),
  **feeder chatter** (the feeder's D unfiltered, as the firmware: write kd 0 in Tune and it tracks), slow
  (current-limited) wheels, a different build flashed, datasheet key order, **stick drift**, **IMU
  pitch inverted**, **referee unplugged** / **wrong baud**, **YAW_REL_SIGN wrong** (`spin_dbg.omega_c_filt` has the
  wrong sign). Each test step has a "Demo: act it out" button. `--demo --no-elf` takes the build config from this
  checkout's headers instead of the ELF.
  The demo spins like the firmware (keyboard: Q latches, E stops; remote: left switch DOWN, side dial, once it has
  been seen centred), capped by a writable `g_spin_rate_max` and ramped at `SPIN_ACCELERATION` / `CHASSIS_YAW_BRAKE`.
  Its wheels carry a load that grows with speed, so with the P part alone the droop (I_hold / KP) grows with the spin
  rate; the chassis turns at the rate its wheels give it, 0.1 s behind; the gimbal's heading error is
  960 x omega_c / `YAWRPM_KP`; the referee buffer drains above the 0x0201 limit (45 W). The Demo panel shows what a
  watt meter on the chassis supply would read (the estimate's wheel terms x 1.03 + 2.6 W per wheel).
- **A demo run never sets or changes the real output root.** Its History goes to
  `%TEMP%\bench3_demo_runs` (the title bar and the Build line say so); `--out` is used only when it is
  somewhere else than the real root; Settings shows the demo root read-only and saving leaves the real
  `out_root` in `~/.bench3.json` exactly as it was.
- Unit tests: `py -m unittest discover -s tools\bench3\tests` (CI runs them too, in `build.yml`)

## What it writes to the robot

Only three things, all from the Tune tab: a row you typed (Enter: a gain, or the spin loop's `g_spin_rate_max`),
**Clear integrator** (`integral = 0` on every instance of the loop) and **Revert** / **Revert all** (back to the
baseline). Nothing is written on connect. Every write goes into History.

The baseline is the firmware's own gains, read once it has initialised. After a reset (Flash ELF,
the reset button, SHIFT+CTRL) the PID structs read 0 for a moment, so a loop's baseline is only
taken when its gains have been unchanged for 0.5 s and are not all zero (`thresholds.py`
`BASELINE_*`). The window spots a reset from `uwTick` going back and takes a fresh baseline; a plain
reconnect keeps the old one. Until then the baseline column says "waiting" and Revert writes nothing.
Every sample goes through the baseline and the reset check (until 15 Nov they only ran when an old
referee-strip row was dropped: never in the first 6 s, and on one sample per batch).

## Header (always visible)

- Probe state and achieved sample rate.
- Build: ELF path, build time, git hash (+ "dirty"), **ELF hash** (the first 8 of the 16 hex every History
  event carries), where the macros came from and when / why they were read (`[ELF macro info, read 18:47:19:
  Flash ELF]`), and a yellow "ELF older than the source - rebuild?" when a `.c`/`.h` under `darkstd/Core` is
  newer than the ELF.
- **The build macros are re-read** after Flash ELF (always, even if the ELF is the same) and whenever the ELF's
  hash changes: the window looks at the ELF's size and mtime every 2 s (`ELF_POLL_S`) and, once a change has
  stood still for 1 s (`ELF_SETTLE_S`, CubeIDE may still be writing), hashes it. A new hash re-reads the
  macros and symbols, redraws the chips, rebuilds the Tune loops (`*_MOTOR_ID` may have moved), gives the open
  test the new build, and writes a `build_config` event (`reason`, the new `elf_hash`, `old_elf_hash`, the
  macros that `changed`). A connected board is reconnected (the symbol addresses changed) and the board check
  runs again: it goes red until you flash the new build.
- Board check: on connect it compares every flash byte the ELF loads (about 160 KB, a few seconds)
  with the board's flash over SWD: green "flash matches ELF" or red "board is running a DIFFERENT
  build". If that takes longer than 20 s it switches to the vector table plus every 8th 4 KB block
  and says so. Click the text to run it again.
- Build config chips: MAX_SPEED, the wheel layout that is defined (`WHEELS_OMNI`, `WHEELS_MECANUM_45`
  or `WHEELS_MECANUM_RECT`), what that layout depends on (omni: `OMNI_R`, `OMNI_WHEEL_DIA`; 45 deg
  mecanum: `MECANUM_45_HAND`, `MECANUM_45_R`), the corners from `*_MOTOR_ID` ("FR #2" = CAN id 2 =
  index 1), the signs of the 12 `*_MULT` (FR FL BL BR), then FEEDER_INVERT, CHASSIS_MAX_CURRENT,
  YAW_CENTER, CHASSIS_BENCH_LIMITS (red when defined), and **PITCH_MOTOR_DIR** and **YAW_D_LPF_TAU** when the
  build has them (main since #51). Click one for the full list, which starts with the 12 `*_MULT` as a table.
- Nothing reads "(not defined)". A build option (`CHASSIS_BENCH_LIMITS`, `PITCH_ENC_LIMITS`, `LVL_TUNING`,
  `REF_POWER_LIM`, the `*_SINGLE_PID_LOOP`s, the `WHEELS_*`) reads **on** / **off**. A name only some builds
  have (another wheel layout's, `PITCH_GRAVITY_FF` before #51, `LFRICTION_DIR` / `RFRICTION_DIR` from PR #42,
  which is not on main) is left out of the chips and the test lines; the full list names them on one line at
  the end ("not in this build"). `macros.FLAGS` / `macros.OPTIONAL` are the two lists; a unit test checks that
  every other watched name is in the checked-out config. Without macro info the window reads
  `robot_config.h` and `utils/Inc/ref_link.h` (for `REF_SILENT_MS` / `REF_STUCK_MS`).
- Robot state: control mode, both switches (UP / MID / DOWN; "none" = no DBUS frame since reset, the
  struct is still 0), remote online/OFFLINE. Online needs the worst frame age (`uwTick -
  g_remote_cmd.last_time`) over the last second to stay under `REMOTE_MAX_AGE_MS`: the firmware also
  stamps `last_time` itself every ~200 ms when nothing arrives (control_input_task.c:145-148), so
  one young reading proves nothing.
- **Referee strip**: `g_ref_rx_bytes` rate (B/s), `g_ref_link_resets` and its rate, the 0x0202
  (`ref_power_data_txno`) and 0x0201 (`ref_robot_data_txno`) frame rates, `robot_id`, `buffer_energy`,
  and `g_ref_power_limit_applied` on a build that has it (PR #29). Rates are over the last 6 s. Then a
  one-line diagnosis from the firmware's own timeouts (`ref_link.c`; `REF_SILENT_MS` 2000 and
  `REF_STUCK_MS` 500 are read from the ELF):

  | rx bytes | link resets | 0x0202 | Diagnosis |
  |---|---|---|---|
  | flat | every ~2 s (`REF_SILENT_MS`, up to +1 s: the task wakes at least every 1000 ms) | - | **no bytes: wiring / TX-RX crossed / PM02 power** |
  | rising | every ~0.5 s (`REF_STUCK_MS`) | 0 | **bytes but no valid frames: baud or lead** |
  | rising | none | ~10 /s (8-12) | **link OK** |
  | rising | none | other | bytes arrive, 0x0202 at x /s |

  A build without `g_ref_rx_bytes` says so.
- Flash ELF (STM32_Programmer_CLI from CubeIDE, then reconnect and re-check), Record/Stop (records
  what the current tab plots), Note (type, Enter).

## Tune tab

Loops: chassis wheels (all 4), yaw, pitch, chassis follow (`yaw_pid_data`), **spin**, flywheels (both), feeder.
Rows kp, ki, kd, int_max, max_out with baseline, live value and an entry; Enter writes to every
instance of the loop (the spin loop has one row, below). One plot (last 10 s, auto-scale, Pause, outputs on a right axis scaled to
max_out), and under it overshoot %, steady-state error (mean of the last 1 s), peak-to-peak ripple
and % of samples at max_out. "Copy as #defines" puts the live gains on the clipboard as
`darknus_2026_config.h` lines. "Compare with..." overlays an earlier recording of the same loop.

What each loop plots:

| Loop | Traces |
|---|---|
| wheels | one wheel's target / actual rpm and output, or all four actual |
| yaw | `imu_heading.yaw` and the **target heading** = `imu_heading.yaw + gimbal_ctrl_data.delta_yaw` (what is left to turn), output. **`yaw_gyro_kd`** and **`yaw_gyro_lpf_tau`** rows (the yaw gyro brake, #53) and **`yaw_vel_ff`** (target-velocity feedforward, #54) appear under the gains when the ELF has those variables |
| pitch | `imu_heading.pit` and its **target** `gimbal_ctrl_data.pitch`, output. **`pitch_gyro_kd`** (main since #49), **`pitch_gyro_lpf_tau`** (#53), **`pitch_vel_ff`** and **`pitch_friction_ff`** (target feedforward, #54) rows appear under the gains when the ELF has those variables |
| chassis follow | the **follow error e** = `wrap_pi(adj_ang - follow_face)` (as `chassis_center_yaw()` feeds the PID), the target 0, `act_yaw`, output |
| spin | commanded, gyro and wheel chassis rate (rad/s), the estimated chassis power P_est (drawn / 10 on the rad/s axis), and `spin_dbg.heading_err` on the right axis (+/-1.5 rad). See "Spin loop" below |
| flywheels | each wheel's **raw** rpm, its **logical** rpm = raw x `LFRICTION_DIR` / `RFRICTION_DIR` (PR #42; 1 / 1 on an older build) and target |
| feeder | rpm, target, output |

**Write-back check.** Every field you write is read back 0.2 s later (`WRITEBACK_S`). If it is no longer
what you wrote, the firmware is rewriting it: the row goes grey, "firmware rewrites this every cycle
(rebuild needed)", and a `write_reverted` event goes into History. That holds for this build (Flash ELF
clears it).

**Follow events** (chassis follow loop). An event starts when |e| > 0.30 rad (you turned the gimbal away)
and ends when |e| < 0.05 rad for 0.3 s, or after 5 s. The return is timed from the largest |e| (the
gimbal is still being turned until then). Per event: start |e|, time to 0.10 and to 0.05 rad,
overshoot (past zero, and only once the error comes back: a turn the other way starts a new event),
peak chassis rate = |`act_yaw`| x the rad/s factor below, % of the return with the output at max_out,
and the live kp / ki / kd. The last 10 are in a table under the plot; each goes into History
(`follow_event`, with its e(t) trace). "Overlay selected" and "Compare with History..." put an event's
trace on the plot (dashed).

The rad/s factor: one unit of `act_yaw` turns the chassis at |`YAW_MULT`| x u_max / R rad/s, u_max =
`CHASSIS_MAX_RPM` as rim speed (`/ CHASSIS_GEARBOX / 60 x WHEEL_CIRC`), R = `OMNI_R` on omni,
`MECANUM_45_R` on 45 deg mecanum (7.25 rad/s on the omni build).

### Read-only fields and why

They are shown greyed, "rebuild to change". That is information, not a limit: the firmware
overwrites them, so a write would be undone within a few ms.

| Field | Why |
|---|---|
| chassis wheels `max_out` | reassigned every cycle in `chassis_motion_control()` (`CHASSIS_CURRENT_LIMIT * wheel_buffer_limit`) |
| chassis follow `kp`, `ki`, `kd` | reassigned every frame by `chassis_centering_config()`, called from `chassis_center_yaw()`. A build with PR #45 (main since 13 Nov; it defines `CHASSIS_YAW_D_LPF_TAU`) sets them once: there they are live |

Anything else the firmware rewrites is caught by the write-back check above.

### Spin loop

One row, **`g_spin_rate_max`** (S1, `feat/spin-rate-runtime`): the spin cap, normalised (1.0 = top wheel speed),
with baseline / live / new value / Revert like a gain row, and under it what it means: x the rad/s factor (7.25 on
omni) = rad/s and rev/s. Revert writes the firmware's own value back; "Copy as #defines" gives
`#define SPIN_RATE_MAX 0.6f` (a float literal, as in `darknus_2026_spin.h`). An ELF without `g_spin_rate_max` (main
before S1) shows `SPIN_RATE_MAX` read-only, "rebuild (needs S1)": the cap is a `#define` there.

| Trace | What |
|---|---|
| cmd rad/s | commanded: `act_yaw` x the rad/s factor |
| gyro rad/s | `spin_dbg.omega_c_filt` (gimbal gyro minus the yaw encoder rate x `YAW_REL_SIGN`) |
| wheel rad/s | mean over the wheels of rpm x sign(`*_YAW_MULT`) / `CHASSIS_GEARBOX` / 60 x `WHEEL_CIRC` / `OMNI_R` (both cm) |
| P_est W/10 | the power estimate (below), / 10 so it shares the rad/s axis |
| heading rad | `spin_dbg.heading_err` (= `gimbal_ctrl_data.delta_yaw`), right axis |

Under the plot, over the last 3 s (`TUNE_SPIN_S`): commanded, gyro and wheel rad/s, wheel / commanded, the mean
droop % over the four wheels ((target - rpm) / target), P_est, and the heading error mean and p-p. Record saves every
signal: all four wheels (target via `error[0]`, rpm, output, max_out, temperature), `act_yaw`, `spin_dbg.*`,
`imu_heading.yaw`, the referee power fields (`buffer_energy`, 0x0201 `chassis_power_limit`, both frame counters,
`g_ref_power_limit_applied` where the build has it) and `g_spin_rate_max`, so the estimate can be refitted later.

### The power estimate (and its limits)

`benchlib/spin.py` `p_est()`, constants in `thresholds.py` (all **proposed**):

    per wheel   I = output x 20/16384 A, w_r = rpm x 2 pi / 60
                P_i = max(0, KT_ROTOR x I x w_r) + K_CU x I^2      KT_ROTOR = 0.38 / 19.2, K_CU = 0.3
    chassis     P_est = sum P_i + 4 x P0                            P0 = 2.0 W

- It is an **estimate from the COMMANDED current**. `rpm_pid.output` is what the firmware asks for; the feedback
  current of the DM3520-1EC drivers only echoes the command (`darkstd/MOTOR_CONVERSION.md`), so there is no measured
  current to use.
- 20 A for 16384 counts is not confirmed (`MOTOR_CONVERSION.md` B8), nor are `KT_ROTOR`, `K_CU` and `P0`.
- A wheel braking (current against its speed) adds only its copper loss; the energy it returns is not counted.
- **A watt meter on the chassis supply is the truth.** T8 takes a typed reading per step and fits `P0` to it.

### Speed-loop tuning recipe

1. Set KD to 0 (and KI to 0).
2. Raise KP until the plot rings (overshoot, oscillation), then back off about 30 %.
3. Add KI until the steady-state error under the plot is gone.
4. Watch "at max_out %": a loop that sits at max_out is current-limited, not under-tuned.
5. Copy as #defines and put the numbers in the config before the next build.

## Tests tab

The six tests from the 11 Nov bench runbook, section 5, plus T7 (follow return) and T8 (spin rate and power). Any
test, any order, any step: Redo and Skip everywhere, nothing locks the Tune tab or another test. Finish saves the result to History, and
`rules.py` turns failed steps into actions. Thresholds are plain numbers in `thresholds.py`, each
marked "docs" or "proposed"; every verdict shows the measured number next to the threshold.

| Test | Steps | Automatic | Actions it can raise |
|---|---|---|---|
| T1 Drive directions | stick up / right, yaw centre, forward / right / spin on the floor, chassis follow | stick channels, YAW_CENTER median, expected wheel sign per `*_MULT` vs measured rpm sign | stick channels, set YAW_CENTER, negate a whole `*_VY` / `*_VX` / `*_YAW_MULT` column, omni: wheel on the wrong corner / wrong sign, mecanum: switch MECANUM_45_HAND, follow sign |
| T2 Speed check | full stick forward for 2 s | per-wheel target / actual / output / saturation, tracking ratio, robot speed from the `*_MULT` table vs theoretical top | bench limits ON, MAX_SPEED-limited, current-limited, gain too soft |
| T3 Kill switch | remote driving, remote flywheels, keyboard driving, keyboard flywheels | right-switch edge to every shutdown output reading 0: pass within 10 ms (2 control cycles), delay per motor | the motor that did not stop |
| T4 Systems | MC02 ticks, referee link, VTM video, keyboard bit order, drive from the client | referee strip + diagnosis, robot_id steady, 0x0202 rate, observed key bits vs repo / datasheet order | no bytes (wiring), no frames (baud / lead), referee link, close / merge PR #37 |
| T5 Launcher | fire 5-10 (and back to MID for 2 s), feed direction, double feeds | flywheel logical rpm vs target, spin-up, ripple, feeder_state timeline, jam count, FEEDER_JAM with fire released, **feeder stalled / chattering**, feeder direction from a steady segment only | **feeder FSM jam loop: merge PR #44**, **feeder stalled: C610 LED + SET-hold calibration**, **feeder chattering: try kd 0**, FEEDER_INVERT (only after a steady segment; or "the board isn't running this ELF"), jam loop, flywheel speed |
| T6 Pitch hold | **pitch limits** (measured, not pass/fail), **sticks untouched**, balance, hold level / +20 deg / **low (PITCH_MIN_ANG + 0.15)** | stops (imu and encoder), stick means vs REMOTE_DEADBAND, mean error, sag, peak-to-peak | PITCH_MIN/MAX_ANG + PITCH_ENC_* lines, IMU_PITCH_INVERT -1, REMOTE_DEADBAND, balance the stage, PITCH_GRAVITY_FF_COS / _SIN at the held angle (or PITCH_GRAVITY_FF on an old build) / pitch kp, lower kp or add kd |
| T7 Follow return | gimbal ~90 deg and hold, x3 each side | follow events (as in the Tune tab): median time to 0.05 rad, max overshoot, output at max_out | never settles (KD brakes it), overshoot (KD up / KP down), slow at max_out: rate-limited (CHASSIS_YAW_MAX_RPM or SPIN_ACCELERATION: the accel ramp also caps the return), slow (KP up / KD down) |
| T8 Spin rate and power | **idle** 5 s; **one step per cap** (`T8_CAPS` 0.2 / 0.4 / 0.6 / 0.8 / 1.0: type it in Tune, Q or full dial >= 8 s, optional watt meter reading); **spin-up** from rest to a cap; **result** | steady window (last 5 s with \|act_yaw\| within 2 % of the cap): commanded / gyro / wheel rad/s and rev/s, per wheel target / rpm / droop / output / amps / at max_out / temperature, P_est, heading error mean and p-p, referee buffer min and 0x0201 limit; spin-up: time to 95 %, peak P_est, E_over; result table and paste-ready `SPIN_RATE_MAX` (ESTIMATE) / `YAW_REL_SIGN` lines, meter vs estimate and the fitted P0 | **current-limited** (a wheel at max_out > 5 %), **droop: raise CHASSIS_KI** (wheel / commanded < 0.85), **gimbal can't hold heading: fit YAW_FF before going faster** (heading p-p > 0.3 rad or \|mean\| > 0.8 rad) |

### T8: spin rate and power

Chips: `SPIN_RATE_MAX`, `SPIN_DIRECTION`, `YAW_REL_SIGN`, `CHASSIS_KP`, `CHASSIS_KI`, `CHASSIS_MAX_CURRENT`, `OMNI_R`,
`WHEEL_CIRC`. Every step records every signal of the Tune spin loop plus the switches, keys, dial and the live wheel
kp / ki.

- **a Idle** (capture 5 s): right switch DOWN, no spin. The baseline P_est (4 x P0 plus whatever the wheels draw
  standing still) and each wheel's output. It fails if it was spinning (`spin_dbg.spin_active`), turning (chassis
  follow after a spin: \|act_yaw\| > 0.01) or the chassis was off.
- **b, one step per cap** (Capture ... Stop). Type the cap in Tune > Spin, spin with Q (keyboard) or the full side dial
  (remote, left switch DOWN), hold at least 8 s. The step analyses the **steady window: the last 5 s of the last run
  where \|act_yaw\| stays within 2 % of the cap** (a sample off the cap, unread, or more than 0.1 s after the previous
  one ends a run). The cap is the `g_spin_rate_max` read during the step (a different value than the step's is said
  and used); a build without it is analysed at the step's cap, and only `SPIN_RATE_MAX` can find a window there. Per
  step: commanded / gyro / wheel rad/s and rev/s, wheel / commanded, per wheel target rpm, rpm, droop %, output in counts
  and amps (x 20/16384), % at max_out, temperature; P_est; heading error mean and p-p; the minimum referee
  `buffer_energy` and the 0x0201 `chassis_power_limit` when their frames arrive. The **watt meter W** field next to
  Capture is optional: typed while it spins (or after Stop, then Enter) it goes into the result.
- **c Spin-up** (Capture ... Stop): from rest straight to a cap (the suggested one), hold 3 s. The spin starts where
  `spin_dbg.spin_active` goes 0 -> 1. Times to 95 % of the cap for `act_yaw` (the ramp), the wheels and the gyro; peak
  P_est; **E_over** = integral of max(0, P_est - P_lim) dt until the spin is stopped, P_lim = 0x0201
  `chassis_power_limit` when the referee link is live, else `T8_P_LIMIT` 45 W (docs: Rules V2.0.0 Table 5-15, level 1
  HP-focused). A chassis still turning when the spin starts is said (the times would be short).
- **d Result** (updates whenever a step finishes): one row per cap, idle and spin-up lines, and paste-ready:
  - `#define SPIN_RATE_MAX 0.60f // ESTIMATE` = the highest step with P_est <= `T8_P_BUDGET` 35 W (proposed);
  - `#define YAW_REL_SIGN -1` (the flashed value negated) when `omega_c_filt` has the opposite sign to `act_yaw` on
    every step with \|omega_c_filt\| >= 0.3 rad/s, else "sign OK". `act_yaw` already carries `SPIN_DIRECTION`
    (`spin_command()`: rate x `SPIN_DIRECTION`) and both are CCW-positive (spin_logic.c), so the check compares
    their signs directly;
  - with meter readings: meter vs estimate per step and the least-squares `P0` (meter = sum P_i + 4 x P0, so
    4 x P0 = the mean of meter - sum P_i).

Step status: pass, or warn with the codes that raise actions (a step can raise several: current-limited and droop at
the same cap open both). The demo board's default run (main's gains): P_est about 10 / 15 / 26 / 43 / 67 W, suggested
cap 0.60, YAW_REL_SIGN OK, heading p-p over 0.3 at 1.0 only.

### Omni (WHEELS_OMNI, since PR #46)

Everything that used to assume `MECANUM_45_HAND` reads the layout from the build, so omni and the
mecanum builds both work.

- **T1 c.** Each answer adds a table: for every wheel, the sign its `*_MULT` asks for (forward: `VY`;
  right: `-VX`, because the VX column is fed `rel_horizontal` = -stick right; spin: `YAW`), which way
  that wheel should turn seen from outside it (+ rpm = clockwise), and the measured rpm sign. Each
  motor follows its own target, so the rpm signs match even when a wheel is on the wrong corner: the
  table is for checking each wheel by eye. Answers: **reversed** = "negate that whole column", all four
  lines ready to paste; **sideways / diagonal** on omni = "a wheel is on the wrong corner or has a wrong
  sign" (no hand to switch); on 45 deg mecanum it still says switch the hand.
- **T2.** Robot speed = v_wheel / |`VY_MULT`|, averaged over the wheels with a non-zero `VY_MULT` (omni:
  all four; 45 deg mecanum: two), v_wheel = rpm / `CHASSIS_GEARBOX` / 60 x `WHEEL_CIRC`. The theoretical
  top speed is the same sum for (MAX_SPEED + CHASSIS_SPEED_BOOST) x `VY_MULT` x `CHASSIS_MAX_RPM` per wheel,
  scaled like `chassis_motion_control()`. No hard-coded sqrt(2).
- **Follow rate.** rad/s per unit of `act_yaw` from `OMNI_R` on omni, `MECANUM_45_R` on mecanum.

### T5 a: the feeder while FIRING (14 Nov)

T5 a now also records `feeder_motor.rpm_pid.output`, `.error[0]` and `.max_out`. The FIRING target is
`error[0] + rpm` (`speed_pid()` stores error = setpoint - measurement). Three checks, on FIRING samples only:
a JAM / SPINUP in between pauses the clock (a gap counts at most 0.02 s), so a feeder that cycles
FIRING -> JAM -> FIRING still adds up.

| Check | Rule (`thresholds.py`) | Verdict and action |
|---|---|---|
| stalled | \|rpm\| < 10 % of the target for > 0.3 s with \|output\| >= 0.9 x max_out, pushing the target's way | "feeder stalled: motor not turning at full current" -> "C610 LED: 2 green blinks/s = OK. Calibrate: motor free, hold SET until fast green blink. Fast red = failed -> reseat 3-phase + 4-pin cables, retry, then swap the M2006 or C610." |
| chattering | over >= 0.3 s with \|rpm\| < 25 % of the target, the output changes sign between >= 30 % of consecutive samples | "feeder chattering: kd too high for the per-second D (try kd 0)", with `#define FEEDER_KD 0` once kd 0 works in Tune |
| steady | \|rpm - target\| < 15 % of the target for >= 0.5 s | the feeder direction (rpm sign vs target sign) comes **only** from these segments |

Stalled is reported ahead of chattering, and both ahead of the jam loop they cause (the FSM jam loop of PR
#44 stays first). **T5 b "no, away"** suggests flipping `FEEDER_INVERT` only when T5 a found a steady segment
in the same run. Otherwise the action is "no FEEDER_INVERT change: fix the feeder first, then redo T5 a and b":
a feeder that doesn't turn doesn't feed either way.

On the 14 Nov bench data: the 16:22 feeder recording is a stall (+10000 for ~50 ms with rpm ~0, JAM at
-10000, again: 2.1 s), the 16:27 one chatters (the output flips on 80 % of the samples, rpm within +/-510 of
a 5220 target); neither has a steady segment. The firmware's feeder PID has no D filter (`d_lpf_tau` 0) and
`FEEDER_KD` 3, so its D is per second and unfiltered. A sampler that ran at exactly half the control rate would
see a chatter as a stall (every sample at the same phase); the Tune plot shows which it is.

### T6 a: pitch limits

Right switch UP (gimbal off). Three clicks, each the median of the last 1 s of `imu_heading.pit` and
`pitch_motor.angle_data.adj_ang`: barrel down until it just touches the armour; up to the top stop;
back down and up a little. The small move gives the signs. Paste-ready lines:
`PITCH_MIN_ANG` (imu bottom + 0.05), `PITCH_MAX_ANG` (imu top - 0.05), `PITCH_ENC_MIN` / `PITCH_ENC_MAX`
(the encoder stops 0.05 inward, raw adj_ang), `PITCH_ENC_SIGN` (+1 / -1), `#define PITCH_ENC_LIMITS`. If
muzzle-up makes `imu_heading.pit` fall: `IMU_PITCH_INVERT -1`, and the limits are given as the build will
read them after that flip. The encoder clamp is in the firmware since PR #50, off unless `PITCH_ENC_LIMITS`
is defined.

The stops are soft (~0.05 rad from one press to the next, 14 Nov), so the step doesn't fail on them: within
0.06 rad (`T6_LIMIT_TOL_RAD`) of the flashed values it passes; further off it says **"measured"** (status
info, blue) with the values and the paste-ready lines, and opens the `T6.pitch_limits` action with the same
lines. The drive-ratio check differences adj_ang through `wrap_pi()` (adj_ang wraps at +/-pi), so a travel
across the wrap still gives r = +/-1; such a travel is still flagged ("check PITCH_CENTER first"), because
linear `PITCH_ENC_MIN` / `PITCH_ENC_MAX` can't span it.

### T6: gimbal feel

- **Sticks untouched**: 2 s mean of left / right x / y against `REMOTE_DEADBAND`, or "no deadband in this
  build" on a build from before PR #47 (then a mean of 2 counts or more is drift, a warning). Main has
  `REMOTE_DEADBAND 10` since #47.
- **Hold low (d_down)** aims inside the flashed limits: `PITCH_MIN_ANG` + 0.15 (`T6_DOWN_ABOVE_MIN_RAD`),
  -0.20 rad on today's build (`PITCH_MIN_ANG` -0.35), not -20 deg (-0.35 rad, on the limit). The step text
  gives the number; the result shows "aim" next to where it held. A build without `PITCH_MIN_ANG` falls back
  to "about -20 deg".
- **Stick rates.** `REMOTE_*_SPEED` is rad per DR16 frame: `remote_gimbal_input()` adds stick / 660 x speed
  once per frame, and `control_input_task` runs once per DR16 frame (~14 ms; its 5 ms `CONTROL_DELAY` is only
  the fastest it could run). So the full-stick rate is **speed x 70 rad/s**: main's `REMOTE_YAW_SPEED` 0.043 =
  3.0 rad/s, `REMOTE_PITCH_SPEED` 0.020 = 1.4 rad/s. The T6 build line shows the pitch rate next to the macro,
  and the build-config window both. The hold steps say "stick pitch rate is high: REMOTE_PITCH_SPEED x 70 = ...
  rad/s at full stick (> 2.5): use the mouse or a light touch" when |`REMOTE_PITCH_SPEED`| x 70 > 2.5 rad/s
  (`T6_PITCH_RATE_HIGH`; `T6_PITCH_SPEED_HIGH` = 2.5 / 70 = 0.036). Main's 0.020 doesn't warn. The
  `t6_pitch_speed_warning` screenshot is from a build before #47 (-0.1 = 7 rad/s).
- **Gravity feedforward.** Since #51 the firmware adds `PITCH_GRAVITY_FF_COS` x cos(pit) +
  `PITCH_GRAVITY_FF_SIN` x sin(pit) (main: 9850 / -8260, the 14 Nov fit), in the controller frame before
  `PITCH_MOTOR_DIR`. The window reads both; a build before #51 with only `PITCH_GRAVITY_FF` gets it as the cos
  term (as `gimbal_control_task.c` does). Every hold result has a line "gravity feedforward where it held:
  COS x cos(pit) + SIN x sin(pit) = ... counts". The **sag** and **sits high** actions show that value at the
  held angle and which way to move each term there: more push up = raise COS, and move SIN the way sin(pit)
  points (nose down: lower SIN; nose up: raise it); less push = the other way. On an old build they say
  raise / lower `PITCH_GRAVITY_FF`.

## History tab

Everything goes to an output root (default `%USERPROFILE%\bench3_runs`, change it in Settings; `--demo` uses
`%TEMP%\bench3_demo_runs` and never the real one):

- `history.jsonl`, append-only, one JSON event per line: session start/end, connect, baseline (per loop,
  after connect / reset / flash), reset, board check, flash (with the hash of the ELF it flashed), build config
  (all watched macros, ELF hash, git head; at start, after Flash ELF and on every ELF hash change, with the
  reason and the macros that changed), gain
  write (loop, field, instances, old, new), revert, clear integrator, recording start/stop, test
  result (steps, measured numbers, thresholds, verdict), note, #define export, action opened/closed,
  follow event (Tune tab), write reverted (write-back check).
  Every event carries the session id, time, ELF hash and git head. Lines are never rewritten or
  deleted; a correction is a new event.
- One folder per recording or test run: `data.csv` (host timestamps) and `meta.json`.

The tab shows "Where we are" (latest verdict per test, live gains vs baseline, config that changed
since a test last passed), the actions list (suggested config lines ready to copy; an action closes
itself when the same step passes on a build where its macro changed, or by hand with a note), and a
filterable timeline (click a result for its numbers, a recording to open it in the Tune plot, two
recordings to overlay them). "Diff sessions" compares build config and gains; "Pack for Claude"
zips `summary.md` plus the selected sessions' results and recordings.

## Files

| File | What |
|---|---|
| `bench3.py` | entry point |
| `thresholds.py` | every number a verdict uses |
| `rules.py` | test result -> action table |
| `benchlib/fw.py` | the firmware variables, loops and read-only fields (the step-0 report) |
| `benchlib/probe.py`, `benchlib/symbols.py` | copied from v2: SWD access, ELF/DWARF lookup, macro reader |
| `benchlib/store.py` | ELF status and hash watch, programmer, git, settings (`~/.bench3.json`), output root (demo: its own) |
| `benchlib/macros.py` | build config from the ELF or the headers, header chips |
| `benchlib/chassis.py` | wheel layout, expected wheel signs, robot speed, follow rad/s factor |
| `benchlib/follow.py` | follow-return events and the T7 verdict |
| `benchlib/spin.py` | T8 and the Tune spin loop: chassis rates, the power estimate, the steady window, the step analyses |
| `benchlib/board.py` | grouped reads, writes, sampler thread, flash check |
| `benchlib/analysis.py`, `benchlib/tests_def.py` | the maths and the eight tests, referee diagnosis, pitch limits |
| `benchlib/history.py` | history.jsonl, actions, diff, pack |
| `benchlib/app.py`, `tune.py`, `testsui.py`, `historyui.py`, `scope.py` | the window |
| `benchlib/demo.py` | the `--demo` board |

## Screenshots (`--demo`)

| File | What |
|---|---|
| `screenshots/t1_omni_sign_table.png` | T1 forward with "wheel on the wrong corner": the expected-sign table |
| `screenshots/t2_omni_speed.png` | T2 on the omni build (four driving wheels) |
| `screenshots/t3_delay_per_motor.png` | T3: delay to 0 per output, 10 ms limit |
| `screenshots/t4_referee_no_frames.png` | T4 b with "wrong baud": referee strip and diagnosis |
| `screenshots/t5_fsm_jam_loop.png` | T5 with "feeder FSM bug": FEEDER_JAM with fire released |
| `screenshots/t5_feeder_stalled.png` | T5 a with "feeder stalled": FIRING -> JAM -> FIRING at full current, no direction verdict |
| `screenshots/t5_feeder_chatter.png` | T5 a with "feeder chatter": the output flips on 0.80 of the samples, try kd 0 |
| `screenshots/t6_pitch_limits.png` | T6 a: the three clicks, "measured" (info) and the paste-ready lines |
| `screenshots/t6_down_aim.png` | T6 d_down: aim -0.20 rad = PITCH_MIN_ANG -0.35 + 0.15 |
| `screenshots/t6_sticks.png` | T6 sticks untouched with "stick drift" |
| `screenshots/t6_pitch_speed_warning.png` | T6 hold step: the REMOTE_PITCH_SPEED warning |
| `screenshots/t7_follow_return.png` | T7 on the demo board with main's follow gains |
| `screenshots/tune_follow_events.png` | Tune, chassis follow: e, target, act_yaw and the events table |
| `screenshots/tune_pitch_gyro_kd.png` | Tune, pitch: target trace and the pitch_gyro_kd row (the demo board has the variable) |
| `screenshots/tune_yaw_target.png` | Tune, yaw: heading and target heading |
| `screenshots/tune_flywheels_raw_logical.png` | Tune, flywheels: raw and logical rpm |
| `screenshots/tune_spin.png` | Tune, spin: g_spin_rate_max 0.6 = 4.35 rad/s, the rates, P_est and heading error, the last-3 s numbers |
| `screenshots/t8_result.png` | T8 d on the demo board: the table across the caps and the paste-ready lines |
