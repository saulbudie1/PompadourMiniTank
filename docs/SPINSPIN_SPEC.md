# Spinspin implementation spec (for Claude Code)

Author: Mark (planned with Claude chat), 2026-10-23
Repo: `Darknest-Team3/Calibur_Team3`, written against `main` at `36d6f82`
(PID review, CLAUDE.md and todo 7 merged).
Put this file at `docs/SPINSPIN_SPEC.md` in the repo.

This is the design. Claude Code implements it phase by phase. Every physical
number (gains, signs, latencies, rates) is a `#define` with a safe default; the
real values come from tuning on the robot later, so do not invent tuned values.

---

## 0. How to run this

Kick-off prompt for Claude Code (paste as-is):

> Read `CLAUDE.md` and `docs/SPINSPIN_SPEC.md`. Mark has asked you to
> implement this spec, including junior todos 4 and 5, so the "don't write full
> solutions" note in CLAUDE.md does not apply to the todos named in this spec.
> Work one phase at a time, starting with Phase 0, on a new branch from the
> latest `origin/main` named as the spec says. At the end of each phase: build
> and run the host tests (see "Toolchain checks" below), commit, push the
> branch, open a PR, and report back with
> the checklist in section 9. Then stop and wait for me before starting the
> next phase. When I say go, merge the previous phase's PR yourself (merge
> commit, delete its branch) if its CI is green, then branch the next phase
> from the updated `main`. If its CI is not green, don't merge: stop and tell
> me what is failing. If anything in the spec conflicts with the code, stop
> and ask instead of guessing.

If you (Mark) would rather write todos 4 and 5 yourself, delete the second
sentence of that prompt. Claude Code will then build the `spin_logic` module
and tests around empty `spin_command()` logic and leave the decision code to
you.

**Review and merging.** Mark is the only reviewer for spin work. Each phase's
PR waits for Mark's review. Claude Code merges a phase PR only when Mark says
go for the next phase and that PR's CI is green; Mark's go is the approval.

**Toolchain checks.**
- **Before starting** (and whenever the machine changes), run
  `gh auth status`, `arm-none-eabi-gcc --version`, `gcc --version` and
  `make --version`, and tell Mark what is missing.
- **At the end of each phase:**
  - Run `tools/ci_build.sh` if `arm-none-eabi-gcc` is available.
  - Run `make -C tests test` if `gcc` and `make` are available.
  - Say plainly which step was skipped because a tool is missing.
- CI on the PR runs both either way, so a skipped local step is reported, not
  blocking.
- On Mark's Windows machine, `arm-none-eabi-gcc` and `make` ship inside
  STM32CubeIDE (`plugins/...gnu-tools-for-stm32.../tools/bin` and
  `plugins/...externaltools.make.../tools/bin`). They can be put on `PATH`
  for the build command only. There is no host `gcc` there, so the host
  tests run only in CI.

---

## 1. Ground rules

1. **Branches.** One branch per phase, from the latest `origin/main`:
   `spin/phase0-infra`, `spin/phase1-todos`, `spin/phase2-core`,
   `spin/phase3-features`. Never push to `main`. Open a PR per phase.
   When Mark says go for the next phase, Claude Code merges the previous
   phase's PR itself, but only if its CI is green: merge commit (no squash or
   rebase), then delete the branch, then branch the next phase from the
   updated `main`. If CI is red, it does not merge; it stops and reports.
2. **Commits.** Small, one concern each, message `area: what changed`
   (e.g. `spin: dial mapping with deadband and arming latch`). Bug fixes found
   on the way (e.g. keyboard byte 15) get their own commit.
3. **Generated code.** Do not edit `darkstd.ioc`. In CubeMX-generated files
   (`Core/Src/main.c`, `usart.c`, etc.) only write inside `USER CODE` blocks.
4. **Floats.** New code uses `float` and `f`-suffixed literals (`0.5f`) and
   `sinf/cosf/fabsf`. The F407 FPU is single-precision; `double` maths becomes
   slow software calls. Must be clean under `-Wdouble-promotion`.
5. **Defaults are safe.** Every new feature has an enable define that defaults
   to off, and every new gain defaults to 0 or to the value given here. With
   all Phase 2/3 flags off, robot behaviour must equal Phase 1.
6. **Motor independence.** The team will convert the chassis wheels from M3508
   to Damiao motors (`darkstd/MOTOR_CONVERSION.md`, todo 8). New spin code
   must work in the existing **normalised** chassis units and must not use
   `M3508_*` constants. Keep motor-specific maths where it already lives
   (`movement_control_task.c`).
7. **No tuning.** Do not change existing PID gains, wheel `*_MULT` signs,
   `YAW_CENTER`, `IMU_*_INVERT`, or turn on `REF_POWER_LIM`. Those are set on
   the robot.
8. **Line numbers in this spec may drift.** Find code by function name.
9. **Reference library.** If `../rm-knowledge/docs/rm-ref/` exists, read
   `notes/chassis.md` §1.5.9–1.5.11, §1.5.17 and `notes/gimbal.md` §1.6.5
   before Phase 2. The repo is the source of truth for current code.

---

## 2. Conventions (put this block at the top of `spin_logic.c`)

- Seen from above, **positive chassis yaw is counter-clockwise (CCW)**.
- `theta` = `yaw_motor.angle_data.adj_ang` (rad, wrapped to ±π): gimbal angle
  relative to the chassis nose, CCW-positive. (Assumed; confirmed by the 90°
  test on the robot. If wrong, flip with a define, never inline.)
- `omega_rel` = d(theta)/dt in rad/s, from the yaw motor encoder.
- `omega_c` = chassis yaw rate in the world, rad/s, CCW-positive.
- `omega_g` = gimbal yaw rate in the world about the vertical, rad/s.
- Identity: `omega_c = omega_g - omega_rel`.
- Chassis commands (`chassis_ctrl_data.forward/horizontal/yaw`) are
  **normalised**: 1.0 = top wheel speed. 1.0 yaw = top rim speed /
  `WHEEL_CIRC` of chassis rotation, ≈ 7.2 rad/s with the DM3519 wheels (7.8 rad/s
  with M3508); do not hard-code that number in logic.
- Times in seconds (`float`) inside logic; ticks/ms only at the task boundary.
- Every physical sign is its own define (`SPIN_DIRECTION`, `SPIN_DIAL_INVERT`,
  `YAW_REL_SIGN`, `YAW_FF_PROJ_X_SIGN`). No bare `-` sign added to fix a
  direction.

---

## 3. Architecture

### 3.1 New module: `Core/utils/Inc/spin_logic.h`, `Core/utils/Src/spin_logic.c`

Pure functions only: no HAL, no FreeRTOS, no globals except what is passed in.
This is what the host tests compile. Suggested API (adjust names if needed,
keep the separation):

```c
typedef struct {
    int16_t  side_dial;        /* ±660, 0 at rest */
    uint16_t keys;             /* g_remote_cmd.keyboard_keys */
    int8_t   left_switch;      /* ge_LSW_* */
    int8_t   right_switch;     /* ge_RSW_* */
    uint8_t  keyboard_mode;    /* 1 = KEYBOARD_CTRL_MODE, 0 = remote */
} spin_inputs_t;

typedef struct {
    uint8_t gimbal_enabled;    /* gimbal_ctrl_data.enabled */
    uint8_t gimbal_imu_mode;   /* GIMBAL_MODE == 1 */
    uint8_t yaw_motor_online;  /* g_motor_fault bit 8 clear */
} spin_interlocks_t;

typedef struct {
    uint8_t armed;             /* dial seen centred since chassis enabled */
    uint8_t kb_spin;           /* Q/E latched state */
    uint8_t was_active;        /* for enter/exit edge detection */
    /* Phase 3 state (variable rate, hit trigger) lives here too */
} spin_state_t;

typedef struct {
    uint8_t active;            /* 1 = spin owns yaw; 0 = caller uses follow */
    float   rate;              /* normalised, signed, already capped */
    uint8_t entered, exited;   /* edges, for PID resets */
} spin_cmd_t;

spin_cmd_t spin_command(spin_state_t *s, const spin_inputs_t *in,
                        const spin_interlocks_t *lock, uint32_t now_ms);

float spin_dial_map(int16_t dial, int16_t deadband, float max_rate); /* 0 inside deadband */
float spin_ramp(float target, float current, float up_rate, float brake_rate, float dt);
float spin_lead_angle(float theta, float omega_rel, float td);
float lpf1_step(float *state, float x, float dt, float tau);   /* tau <= 0 -> passthrough */
float gimbal_vertical_rate(float gyro_z, float gyro_x, float pitch, uint8_t project);
void  wheel_desaturate_spin_priority(float trans[4], const float yaw[4], float limit);
float spin_power_scale(float buffer_j, float z_min, float z_full, float floor);
```

### 3.2 Debug struct

One global, declared in `spin_logic.h`, defined in one task file:

```c
typedef struct {
    float cmd_yaw, act_yaw;          /* normalised */
    float theta, omega_rel;          /* rad, rad/s */
    float omega_c_raw, omega_c_filt; /* rad/s */
    float ff_out;                    /* yaw output units */
    float heading_err;               /* gimbal_ctrl_data.delta_yaw, rad */
    float lead;                      /* rad */
    uint8_t spin_active, interlock_bits;
} spin_dbg_t;
extern volatile spin_dbg_t spin_dbg;
```

Every task writes its own fields each loop. This is what Live Expressions and
STM32CubeMonitor watch, so it must be a global.

### 3.3 Where each piece runs

| Piece | File / function | Rate |
| --- | --- | --- |
| `spin_command()` | `control_remote.c:remote_chassis_input`, `control_keyboard.c:keyboard_chassis_input` | per DR16 frame |
| Spin ramp, drift lead, desaturation | `movement_control_task.c:chassis_motion_control` | 5 ms |
| Chassis-rate estimate, filter, feedforward | `gimbal_control_task.c:yaw_control` (GM6020 branch) | 2 ms |
| Power scale, hit trigger | inputs to `spin_command()` | per frame |

---

## 4. Config defines

Add to `darknus_2026_config.h` in a new `SPINSPIN CONFIGURATION` block, each
with a one-line comment saying what it is and which bring-up test sets it.
Mirror any that need a fallback in `robot_config.h` with `#ifndef`.

| Define | Default | Meaning | Set by |
| --- | --- | --- | --- |
| `SPIN_DIRECTION` | `1` | +1 spin CCW, −1 CW | sign test on robot |
| `SPIN_DIAL_INVERT` | `1` | dial direction → spin direction | bench |
| `SPIN_DIAL_DEADBAND` | `150` | dial counts treated as centre | bench (dial rest + noise) |
| `SPIN_RATE_MAX` | `0.20f` | spin cap, normalised (first power-on value) | power test |
| `SPIN_KB_RATE` | `SPIN_RATE_MAX` | keyboard spin rate | robot |
| `CHASSIS_YAW_MAX_RPM` | existing `0.55` | now the **follow** cap only | — |
| `SPIN_ACCELERATION` | existing `1.2` | spin-up rate, normalised/s | robot |
| `CHASSIS_YAW_BRAKE` | `2.4f` | spin-down rate, normalised/s, never instant | robot |
| `YAW_FF_ENABLE` | off (undefined) | gimbal chassis-rate feedforward | — |
| `YAW_FF_GAIN` | `0.0f` | yaw output units per rad/s (datasheet guess ~750) | bench fit |
| `YAW_FF_TAU` | `0.015f` | low-pass time constant on omega_c, s | robot |
| `YAW_REL_SIGN` | `1` | sign of encoder rate vs CCW convention (motor is upside down) | bench/robot |
| `YAW_FF_PROJECT` | `0` | 1 = project gyro onto vertical (only if Dev C pitches with the barrel) | mech answer |
| `YAW_FF_PROJ_X_SIGN` | `1` | sign of the ω_x term in the projection | bench tilt test |
| `SPIN_ANGLE_LEAD` | existing, `0.0f` | drift lead T_d, s (reuse this define) | tape-line test |
| `SPIN_LEAD_TAU` | `0.02f` | low-pass on omega_rel used for the lead, s | robot |
| `BENCH_NO_MOTORS` | off | bench only: yaw motor treated online, theta = 0 | — |
| `SPIN_PRIORITY_DESAT` | off | Phase 3 | — |
| `CHASSIS_BRAKE` | `MAX_ACCEL` | translation brake rate, normalised/s (Phase 2) | robot |
| `SPIN_KB_MAP` | off | Phase 3; with `SPIN_KB_PATROL 0.3f` (Ctrl rate as a fraction of `SPIN_RATE_MAX`) | — |
| `SPIN_DIAL_ANY_SWITCH` | off | Phase 3 | — |
| `SPIN_VARIABLE_ENABLE` | off | Phase 3; with `SPIN_VAR_MIN 0.6f`, `SPIN_VAR_MAX 1.0f`, `SPIN_VAR_T_MIN_MS 400`, `SPIN_VAR_T_MAX_MS 1200` | — |
| `SPIN_POWER_AWARE` | off | Phase 3; with `SPIN_PWR_Z_MIN 20.0f`, `SPIN_PWR_Z_FULL 45.0f`, `SPIN_PWR_FLOOR 0.3f`, `SPIN_PWR_STALE_MS 500` | power test |
| `SPIN_AUTO_ON_HIT` | off | Phase 3; with `SPIN_HIT_MS 3000` | — |
| `SPIN_EXIT_NEAREST_FACE` | off | Phase 3 | mech sign-off |

`BENCH_NO_MOTORS` must refuse to build together with match settings:
`#if defined(BENCH_NO_MOTORS) && (MOTOR_ONLINE_CHECK == 1)` → `#error`.

---

## 5. Phases

### Phase 0 — infrastructure (`spin/phase0-infra`)

1. **Host tests.** `tests/` at repo root: a `Makefile` building with the host
   `gcc` (C99, `-Wall -Wextra -Wdouble-promotion -Werror`), plain `assert`-style
   checks (no framework needed), one `make test` target. Compile
   `darkstd/Core/utils/Src/spin_logic.c` directly. Seed it with a trivial test
   so the pipeline runs.
2. **Firmware cross-build script.** `tools/ci_build.sh`: builds the whole
   firmware with `arm-none-eabi-gcc` using the CubeIDE settings from
   `darkstd/.cproject`: `-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16
   -mfloat-abi=hard`, defines `USE_HAL_DRIVER STM32F407xx USE_FULL_LL_DRIVER
   DEBUG`, the include paths listed in `.cproject` (relative ones only),
   linker script `darkstd/STM32F407IGHX_FLASH.ld`. Goal: same errors and
   warnings as CubeIDE. It must also build on Mark's Windows machine from Git
   Bash if the toolchain is on PATH.
3. **CI.** `.github/workflows/build.yml`: on push and PR, install
   `gcc-arm-none-eabi`, run `tools/ci_build.sh` and `make -C tests test`.
4. **Skeleton.** Add `spin_logic.h/.c` with the conventions block, the API
   from 3.1 as stubs, `spin_dbg`, and the defines from section 4 (all off or
   default). No behaviour change.
5. **`.gitignore`.** Add `tests/build/`.

Acceptance: CI green on the PR; firmware builds; `make test` passes; robot
behaviour unchanged.

### Phase 1 — todos 4 and 5 (`spin/phase1-todos`)

Logic in `spin_command()`; the task files only gather inputs and apply outputs.

1. **Dial mapping (todo 4).** Inside `SPIN_DIAL_DEADBAND`: inactive. Outside:
   `rate = sgn(d) * (|d| - db) / (660 - db) * SPIN_RATE_MAX * SPIN_DIAL_INVERT
   * SPIN_DIRECTION` — no jump at the deadband edge, ±cap at full dial,
   monotonic. Active only in the STANDBY left-switch position (template
   behaviour); Phase 3 adds `SPIN_DIAL_ANY_SWITCH`.
2. **Keyboard (todo 5).** Q latches spin on, E off (keep current behaviour).
   When on: `rate = SPIN_KB_RATE * SPIN_DIRECTION`. When off: inactive.
3. **Follow when not spinning.** When `spin_command()` is inactive, both
   remote and keyboard paths use `chassis_center_yaw()`. (Keyboard mode
   currently sends yaw 0, so the chassis never follows on keyboard — fix it.)
4. **`g_spinspin_mode`.** Set from `cmd.active` in **both** paths, so the HUD
   and the speed-boost logic are right in remote mode too.
5. **Arming latch.** After the right switch enters ALL_ON, the dial is ignored
   until it has read inside the deadband once. Reset the latch whenever the
   chassis is disabled (`control_reset()` path).
6. **Separate caps.** In `chassis_motion_control()`, clamp yaw with
   `SPIN_RATE_MAX` when `g_spinspin_mode` is 1 and with `CHASSIS_YAW_MAX_RPM`
   otherwise. Follow PID `max_out` stays `CHASSIS_YAW_MAX_RPM`.
7. **PID hygiene.** On `cmd.entered` or `cmd.exited`, call
   `pid_reset(&yaw_pid_data)` (already exists).

Host tests (must pass):
- dial 0, ±99, ±149 → inactive; ±151 → |rate| > 0 and < 0.01·cap;
  ±660 → ±cap; monotonic over −660..660.
- `SPIN_DIAL_INVERT = -1` flips the sign.
- arming: enable with dial at 400 → inactive until a frame with dial 0, then
  active on the next dial 400.
- left switch not STANDBY → inactive regardless of dial (Phase 1).
- Q then nothing → stays active; E → inactive.
- entered/exited edges fire exactly once per transition.

### Phase 2 — making spin usable (`spin/phase2-core`)

**2.1 Gimbal chassis-rate feedforward** (`YAW_FF_ENABLE`). In
`gimbal_control_task.c:yaw_control`, GM6020 branch, after the existing PID
call, every 2 ms:

1. `omega_rel = raw_data.rpm * 2π/60 * YAW_REL_SIGN`; divide by
   `YAW_BELT_GEAR_RATIO` only `#ifdef YAW_BELT` (not defined on this robot:
   direct drive). Use `raw_data.rpm` (note `SPEED_LPF` is 0, so it is
   unfiltered); do **not** use `angle_data.hires_rpm` (its maths looks wrong —
   flag it in the PR, don't fix it in this phase).
2. `omega_g = gimbal_vertical_rate(gyro_raw_yaw, gyro_x, imu_heading.pit,
   YAW_FF_PROJECT)`, where projected = `cosf(pit)*gz - YAW_FF_PROJ_X_SIGN *
   sinf(pit)*gx` and unprojected = `gz`. With `IMU_ORIENTATION 1`,
   `imu_processing_task.c` maps the board x-axis rate to
   `imu_heading.gyro_raw_roll`; verify that and document it in a comment.
3. `omega_c_raw = omega_g - omega_rel`.
4. `omega_c_filt = lpf1_step(&state, omega_c_raw, dt, YAW_FF_TAU)` with
   `alpha = dt / (tau + dt)`; use the measured dt of the loop, not a constant.
5. `yaw_motor->output += YAW_FF_GAIN * (-omega_c_filt)`, then clamp the sum to
   ±`YAW_MAX_CURRENT` (today only the PID clamps).
6. Reset the filter state whenever the gimbal is disabled (same place
   `gimbal_pid_reset()` runs).
7. Write all intermediate values to `spin_dbg`.

**2.2 Drift lead.** In `chassis_motion_control()`, replace
`rel_angle = adj_ang` with `spin_lead_angle(adj_ang, omega_rel_filt,
SPIN_ANGLE_LEAD)` = `theta + omega_rel * td`, re-wrapped to ±π. `omega_rel`
from the yaw motor rpm as in 2.1, low-passed with `SPIN_LEAD_TAU`. With the
default `SPIN_ANGLE_LEAD 0.0f` behaviour is unchanged.

**2.3 Spin-down ramp.** Yaw uses `spin_ramp(target, current, SPIN_ACCELERATION,
CHASSIS_YAW_BRAKE, dt)`: steps toward the target, using the brake rate when
|current| is decreasing or the sign is changing, **never** jumping to 0.
Translation (forward/horizontal) gets the same fix in its own commit
(`movement: translation brake ramp`), braking at `CHASSIS_BRAKE`.

**2.4 Interlocks.** `spin_command()` returns inactive unless gimbal enabled,
`GIMBAL_MODE == 1`, and yaw motor online (`g_motor_fault` bit 8 clear, or
forced online by `BENCH_NO_MOTORS`). Expose the reason bits in
`spin_dbg.interlock_bits`.

**2.5 Bench flag.** `BENCH_NO_MOTORS` as in section 4.

Host tests:
- `lpf1_step`: step input reaches 63% after τ (±1 loop) at dt 0.002, τ 0.015;
  τ ≤ 0 is passthrough.
- `gimbal_vertical_rate`: pitch 0 → gz; pitch 0.5 with gx 0 → 0.8776·gz;
  project 0 → gz.
- feedforward sign: chassis turning CCW (omega_rel negative, omega_g 0) →
  omega_c positive → ff_out negative × gain.
- `spin_lead_angle(3.0, 2.0, 0.1)` → wraps to 3.2 − 2π.
- `spin_ramp`: from 0.55 to target 0 with brake 2.4 at dt 0.005 → 0.538 after
  one step, reaches 0 in ≈46 steps, never overshoots; up from 0 to 0.2 at 1.2
  → ≈34 steps.
- interlocks: each missing condition → inactive with the right bit.

**2.6 Host simulations** (`tests/sim_gimbal.c`, `tests/sim_drift.c`; print a
summary, assert on the outcome):
- Gimbal: voltage-mode motor
  `J*dω_g/dt = Kt*(V - Ke*(ω_g - ω_c))/R - b*(ω_g - ω_c)`, Ke from ≈320 rpm
  no-load at 25000 counts, J and b guessed and stated in the file; run the real
  yaw P loop (KP 6000) + feedforward at 2 ms while ω_c steps to 4.3 rad/s.
  Assert: FF off → steady error ≈ V_ff/KP (about 0.5 rad, within 30%);
  FF on with the model gain → |error| < 0.02 rad.
- Drift: rotate the drive vector by `theta + omega_rel*td`, delay the wheel
  response by `T_true = 0.04 s`, integrate 3 m of travel at spin 4.3 rad/s.
  Assert: td = 0 → lateral offset > 0.3 m; td = T_true → < 0.05 m.

### Phase 3 — features (`spin/phase3-features`)

Each behind its own flag, default off, each its own commit with tests.

1. **Keyboard byte 15 (bug fix, first commit).** In `bsp_dbus_input.c`:
   `keyboard_keys = raw[14] | (raw[15] << 8)`. Fix the swapped
   `KEY_OFFSET_X`/`KEY_OFFSET_Z` in `robot_config.h` (Z = bit 11, X = bit 12).
2. **`SPIN_KB_MAP`, keyboard map** (needs 1): Shift held while spinning → `SPIN_RATE_MAX`;
   Ctrl held → slow patrol `0.3f * SPIN_RATE_MAX`; C toggles variable mode
   (edge-triggered). Shift+Ctrl reset only exists in shutdown; don't touch it.
3. **`SPIN_DIAL_ANY_SWITCH`.** Dial spin works in every left-switch position.
4. **`SPIN_PRIORITY_DESAT`.** In `chassis_motion_control()`, when
   max |trans+yaw| > 1: scale only translation so the worst wheel is exactly 1;
   if yaw alone exceeds 1, scale yaw. Test: diagonal (0.34, 0.34) + spin 0.55
   with K = 0.9005 → yaw terms unchanged, max wheel = 1.0.
5. **`SPIN_VARIABLE_ENABLE`.** Target = base × u, u uniform in
   [`SPIN_VAR_MIN`, `SPIN_VAR_MAX`], new u every random 400–1200 ms, never a
   sign change; the ramp smooths it. Random source passed in (firmware:
   `HAL_RNG_GenerateRandomNumber(&hrng, …)`, already initialised in `main.c`;
   tests: fixed sequence).
6. **`SPIN_POWER_AWARE`.** Cap = cap × `spin_power_scale(buffer_energy, …)`,
   linear clamp between `SPIN_PWR_Z_MIN` and `SPIN_PWR_Z_FULL`, floor
   `SPIN_PWR_FLOOR`. Source: `ref_power_data.buffer_energy` (filled since todo
   7). If no 0x0202 frame for > 500 ms (`ref_power_data_txno` not moving), use
   the floor.
7. **`SPIN_AUTO_ON_HIT`.** On a new `ref_dmg_data_txno` with reason 0
   (projectile; Referee Protocol V1.9.0 Table 2-12, `dmg_type` field), spin for
   `SPIN_HIT_MS`, extend on further hits; any operator spin input overrides.
   Note in the PR: referee UART DMA may re-queue bytes (DARKSTD-RECHECK finding
   4), so this may false-trigger until that is fixed.
8. **`SPIN_EXIT_NEAREST_FACE`.** On spin exit, chassis-follow targets the
   nearest multiple of π/2 to the current theta instead of 0, until the next
   spin.

---

## 6. Out of scope (do not do)

- Tuning any gain or sign to a "real" value.
- DM motor conversion (todo 8), referee DMA fix, launcher todo 6, HUD changes.
- USB telemetry. Debug viewing uses `spin_dbg` with Live Expressions or
  STM32CubeMonitor for now.
- Editing `darkstd.ioc` or anything outside `USER CODE` in generated files.

## 7. Known facts this spec relies on (verify, don't trust blindly)

- Remote spin branch: `control_remote.c` inside `left_switch ==
  ge_LSW_STANDBY` (todo 4); keyboard: `control_keyboard.c` (todo 5).
- `SPIN_ANGLE_LEAD`, `SPIN_DRIFT_COMPENSATION`, `CHASSIS_GIMBAL_ANGLE_OFFSET`
  exist in `robot_config.h` and are unused.
- `rpm_ramp()` returns 0 instantly when target is 0.
- GM6020 voltage command range ±25000 (datasheet); `YAW_MAX_CURRENT` 20000.
- `YAW_BELT` is not defined; yaw is direct drive.
- `pid_reset()` exists (`motor_control.c`).
- `g_motor_fault` bit 8 = yaw motor (config comment).

## 8. After the code: hardware bring-up (for Mark, not Claude Code)

Bench (Dev Board C + DR16 + DT7): dial deadband, arming latch, keyboard bits,
gyro signs incl. tilted projection test, filter on tapping, loop timing.
Robot: wheel PID → gimbal pitch/yaw (todo 3) → follow → 90° test → spin 0.2 →
feedforward gain → drift lead → brake rate → spin cap vs buffer energy →
Phase 3 flags one at a time. Details: "Spin Bring-up Runbook" doc.

## 9. Report-back checklist (end of every phase)

1. Branch name, PR link, commit list.
2. Build result (`tools/ci_build.sh`) and `make test` output.
3. New or changed defines with defaults.
4. Anything in the spec you could not do or changed, and why.
5. Anything that needs hardware to confirm (signs, axis mapping).
6. Bugs noticed outside scope (list only, don't fix).
