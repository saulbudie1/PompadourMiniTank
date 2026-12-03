"""Every number a verdict compares against. Plain numbers, one per line.

"docs" = taken from a document (runbook, protocol PDF, firmware #define).
"proposed" = made up for the bench; change it here if it is wrong.
A verdict always shows the measured number next to the one used here.
"""

# Header and baseline
REMOTE_MAX_AGE_MS = 50       # proposed: worst DBUS frame age over the last second for "online" (frames ~14 ms apart)
BASELINE_STABLE_S = 0.5      # proposed: gains unchanged this long (and not all zero) before they become the baseline
BASELINE_ZERO_OK_S = 5.0     # proposed: a loop whose gains stay all zero this long after boot is taken as really zero
RESET_SLACK_MS = 2000        # proposed: uwTick this far behind where it should be = the board was reset

# T1 drive directions
T1_STICK_ON = 300            # proposed: |stick| above this counts as "pushed" (DBUS range +/-660)
T1_STICK_OFF_AXIS = 100      # proposed: the other axis must stay below this
T1_STICK_HOLD_S = 1.0        # proposed: held for this long
T1_YAW_CENTRE_RAD = 0.15     # proposed: |adj_ang| below this = YAW_CENTER is right
T1_CAPTURE_S = 2.0           # proposed: median over this long
T1_WHEEL_RPM_MOVING = 100    # proposed: |rpm| above this = the wheel drove

# T2 speed check
T2_STICK_FULL = 600          # proposed: left_y above this = full stick
T2_HOLD_S = 2.0              # proposed: full stick for at least this long
T2_TAIL_S = 1.0              # proposed: analyse the last second of the hold
T2_TARGET_MIN_RPM = 500      # proposed: wheels with |target| above this are "driving"
T2_RATIO_OK = 0.90           # proposed: tracking ratio at or above = MAX_SPEED-limited
T2_RATIO_LOW = 0.85          # proposed: tracking ratio below = not keeping up
T2_SAT_LOW_PCT = 20.0        # proposed: saturation below this (with ratio OK)
T2_SAT_HIGH_PCT = 50.0       # proposed: saturation at or above = current-limited
T2_SUGGEST_MAX_SPEED = 0.45  # proposed: MAX_SPEED to suggest
T2_MAX_USEFUL_SPEED = 0.55   # proposed: no point going above
T2_SUGGEST_MAX_CURRENT = 8000  # proposed: CHASSIS_MAX_CURRENT to suggest

# T3 kill switch
T3_AFTER_EDGE_S = 1.0        # proposed: watch this long after the switch edge
T3_ZERO_SAMPLES = 1          # (old rule, kept for reference) outputs read 0 within this many samples of the edge
T3_ZERO_MS = 10.0            # proposed (#41 review): outputs 0 within 2 control cycles (5 ms tasks) of the switch edge
T3_DRIVING_RPM = 200         # proposed: a wheel above this before the edge = "driving"
T3_SPINNING_RPM = 1000       # proposed: a flywheel above this before the edge = "spinning"

# T4 systems / referee strip (ref_link.h: REF_SILENT_MS 2000, REF_STUCK_MS 500 are read from the ELF when it has them)
REF_WINDOW_S = 6.0           # proposed: rates over the last this many seconds
REF_RX_FLAT_BPS = 5.0        # proposed: g_ref_rx_bytes rising slower than this = "flat" (no bytes)
REF_SILENT_FRAC = 0.6        # proposed: resets at least this x REF_SILENT_MS apart = silent-line resets
REF_RESET_RECENT_S = 6.0     # proposed: a link reset within this long counts as "resetting now"
T4_ID_STEADY_S = 3.0         # proposed: robot_id non-zero and unchanged for this long
T4_POWER_RATE_HZ = 9.74      # docs: 0x0202 at 10 Hz nominal, 9.74 measured (Referee protocol V1.9.0)
T4_POWER_RATE_MIN = 8.0      # proposed
T4_POWER_RATE_MAX = 12.0     # proposed
T4_KEY_HOLD_S = 2.0          # proposed: hold each key this long
T4_KEY_GAP_S = 0.5           # proposed: release gap between keys
T4_KEY_FRAC = 0.2            # proposed (v2): a bit high in >= this fraction of a window counts

# T5 launcher
T5_JAM_MAX = 3               # proposed: more FEEDER_JAM entries than this in 10 s = endless jam loop
T5_JAM_WINDOW_S = 10.0       # proposed
T5_STEADY_S = 1.0            # proposed: steady value / ripple over the last second at speed
# T5 feeder while FIRING (14 Nov bench). Times count FIRING samples only: a JAM / SPINUP in between pauses the
# clock (each gap counts at most T5_FEEDER_GAP_S), so a stall that cycles FIRING -> JAM -> FIRING still adds up.
T5_FEEDER_SMALL_FRAC = 0.10  # proposed (14 Nov): |rpm| below this x |target| = the feeder is not turning
T5_FEEDER_FULL_FRAC = 0.90   # proposed (14 Nov): |output| at or above this x max_out = full current
T5_STALL_S = 0.3             # proposed (14 Nov): not turning at full current for longer than this = stalled
T5_CHATTER_S = 0.3           # proposed: window for the chatter check
T5_CHATTER_FLIP_FRAC = 0.3   # proposed: output changes sign between this fraction of consecutive samples (14 Nov: 0.8)
T5_CHATTER_RPM_FRAC = 0.25   # proposed: "|rpm| stays small" for the chatter check: below this x |target| (14 Nov: 0.11)
T5_FEEDER_STEADY_FRAC = 0.15 # proposed (14 Nov): |rpm - target| below this x |target| = tracking
T5_FEEDER_STEADY_S = 0.5     # proposed (14 Nov): tracking this long = a steady segment (the only source of direction)
T5_FEEDER_GAP_S = 0.02       # proposed: a gap between FIRING samples counts at most this long

# T7 follow return (chassis-follow events; also the Tune tab follow events)
FOLLOW_START_RAD = 0.30      # proposed (addendum): an event starts when |e| > this
FOLLOW_END_RAD = 0.05        # proposed (addendum): ... and ends when |e| < this for FOLLOW_END_HOLD_S
FOLLOW_MID_RAD = 0.10        # proposed (addendum): time to this is shown too
FOLLOW_END_HOLD_S = 0.3      # proposed (addendum)
FOLLOW_TIMEOUT_S = 5.0       # proposed (addendum): or the event ends after this long
FOLLOW_KEEP = 10             # proposed: events in the Tune tab table
T7_EVENTS_PER_SIDE = 3       # proposed (addendum): x3 each side
T7_T05_S = 0.8               # proposed (addendum): median time to 0.05 rad below this
T7_OVERSHOOT_RAD = 0.10      # proposed (addendum): max overshoot below this
T7_SAT_FRAC = 0.5            # proposed: events at max_out for at least this fraction = output-limited

# T6 pitch hold
T6_HOLD_S = 3.0              # proposed: hold each angle this long
T6_MEAN_ERR_RAD = 0.02       # proposed: |mean error| below this
T6_PP_RAD = 0.01             # proposed: peak-to-peak below this
T6_ANGLE_RAD = 0.35          # proposed: "about 20 deg" (20 deg = 0.349 rad)
T6_DOWN_ABOVE_MIN_RAD = 0.15 # 14 Nov bench: the low hold aims at PITCH_MIN_ANG + this (inside the flashed limits)
T6_LIMIT_POINT_S = 1.0       # addendum G3: median over this long per click
T6_LIMIT_MARGIN_RAD = 0.05   # addendum G3: limits moved this far inside the measured stops
T6_LIMIT_TOL_RAD = 0.06      # 14 Nov bench: the stops are soft (~0.05 rad spread); a flashed limit within this matches
T6_SIGN_MIN_RAD = 0.01       # proposed: the "a little up" move must change the reading by at least this
T6_DIRECT_DRIVE_TOL = 0.05   # #50 review: |r| within 5% of 1 counts as direct drive (PITCH_ENC_LIMITS assumes 1:1)
T6_STICK_S = 2.0             # addendum G4: mean of the untouched sticks over this long
T6_STICK_DRIFT = 2.0         # proposed: |mean| at or above this (DBUS counts) is drift (no deadband in the build)
# Stick rates: REMOTE_*_SPEED is rad per DR16 frame. remote_gimbal_input() (control_remote.c) adds
# stick / 660 * REMOTE_*_SPEED to the target once per frame; control_input_task runs once per DR16 frame (~14 ms;
# its 5 ms CONTROL_DELAY is only the fastest it could run), so the full-stick rate is REMOTE_*_SPEED x 70 rad/s.
# main (14 Nov): REMOTE_YAW_SPEED 0.043 = 3.0 rad/s, REMOTE_PITCH_SPEED 0.020 = 1.4 rad/s.
DR16_FRAMES_PER_S = 70       # docs (darknus_2026_config.h): one control_input_task pass per DR16 frame, ~14 ms
T6_PITCH_RATE_HIGH = 2.5     # proposed: a full-stick pitch rate above this (rad/s) is hard to hold by stick
# warn when |REMOTE_PITCH_SPEED| x 70 > 2.5 rad/s, i.e. |REMOTE_PITCH_SPEED| > 0.0357 (main's 0.020 doesn't)
T6_PITCH_SPEED_HIGH = T6_PITCH_RATE_HIGH / DR16_FRAMES_PER_S

# T8 spin rate and power (and the Tune tab's spin loop). Caps are normalised: 1.0 = top wheel speed, x the rad/s
# factor (|YAW_MULT| x u_max / R, 7.25 on the omni build) = chassis rad/s.
T8_CAPS = [0.2, 0.4, 0.6, 0.8, 1.0]  # proposed: one T8 b step per g_spin_rate_max value
T8_IDLE_S = 5.0              # proposed: T8 a, chassis on, no spin
T8_HOLD_S = 8.0              # proposed: hold each step's spin at least this long
T8_STEADY_S = 5.0            # proposed: analyse the last this-long of the run with |act_yaw| at the cap ...
T8_STEADY_FRAC = 0.02        # proposed: ... within this fraction of the cap
T8_STEADY_GAP_S = 0.1        # proposed: samples further apart than this end a steady run
T8_SPIN_ON = 0.01            # proposed: |act_yaw| above this = spinning (T8 a: idle; T8 c: the spin started)
T8_SPINUP_HOLD_S = 3.0       # proposed: T8 c holds the cap this long after act_yaw reached it
T8_SPINUP_FRAC = 0.95        # proposed: T8 c times the rates to this fraction of the cap's rad/s
T8_P_LIMIT = 45.0            # docs: Rules V2.0.0 Table 5-15, level 1 HP-focused chassis power limit, W (when 0x0201 is
                             # not live)
T8_P_BUDGET = 35.0           # proposed: suggested SPIN_RATE_MAX = the highest step with P_est at or below this, W
T8_MAXOUT_PCT = 5.0          # proposed: a wheel at max_out for more than this % of the window = current-limited
T8_RATIO_LOW = 0.85          # proposed: wheel rad/s / commanded rad/s below this = droop
T8_HEADING_PP_RAD = 0.3      # proposed: heading error p-p above this = the gimbal can't hold heading ...
T8_HEADING_MEAN_RAD = 0.8    # proposed: ... or |mean| above this
T8_GYRO_MIN_RADS = 0.3       # proposed: |omega_c_filt| below this says nothing about YAW_REL_SIGN
T8_DEMO_SPINUP_CAP = 0.6     # proposed: the cap "Demo: act it out" uses for T8 c
TUNE_SPIN_S = 3.0            # proposed: the numbers under the Tune spin plot, over the last 3 s
TUNE_SPIN_HEADING_RAD = 1.5  # proposed: the spin plot's right axis (heading error), +/- rad

# Chassis power estimate (benchlib/spin.py p_est), from the COMMANDED current: the DM3520 feedback current echoes the
# command (darkstd/MOTOR_CONVERSION.md), so this is not a measurement. A watt meter on the chassis supply is the truth.
# Per wheel: P_i = max(0, KT_ROTOR x I x w_r) + K_CU x I^2, I = output x AMPS_PER_COUNT, w_r = rpm x 2 pi / 60;
# P_est = sum P_i + 4 x P0.
AMPS_PER_COUNT = 20.0 / 16384  # proposed: +/-16384 = +/-20 A (MOTOR_CONVERSION.md B8 still open)
KT_ROTOR = 0.38 / 19.2       # proposed: 0.38 Nm/A at the output shaft / the 19.2:1 gearbox = Nm/A at the rotor
K_CU = 0.3                   # proposed: copper + driver loss, ohm (W per A^2)
P0 = 2.0                     # proposed: per-wheel draw at rest (driver, encoder), W

# Build
ELF_POLL_S = 2.0            # proposed: look at the ELF (size, mtime) this often; a new hash re-reads the macros
ELF_SETTLE_S = 1.0           # proposed: ... once the file has stood still this long (CubeIDE may still write it)

# Tune tab
WRITEBACK_S = 0.2            # addendum: read every written field back after this long
WRITEBACK_REL = 1e-4         # proposed: read-back differs from the write by more than this (relative) = reverted

# Tune tab metrics
TUNE_STEADY_S = 1.0          # proposed: steady-state error / ripple over the last second
TUNE_SAT_MARGIN = 1.0        # proposed: |output| >= max_out - this counts as saturated

# Remote
REMOTE_FRAME_AGE_MS = 100    # docs: control_input_task.c restarts the DBUS UART after 100 ms without a frame
