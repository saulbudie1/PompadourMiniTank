"""Test result -> action. A plain table, pure functions, no AI, no network.

Each row: (test id, step id, verdict code) -> action id, text template, related
macro(s), suggested config line(s). Templates are filled from ctx:
  ctx["macros"]  {name: body text as in the flashed build, e.g. "0.34", "MECANUM_45_HAND_A"}
  ctx["m"]       the step's measured numbers ({"median_raw": 2702, ...})
  ctx["steps"]   every step of the same run ({sid: {"code", "measured", ...}}), for `when`
  ctx["board_ok"] True / False / None (board check result)
  ctx["live"]    live gains ({"wheels.kp": 6.0, ...}; in templates {wheels_kp})
The first matching row whose `when` is true wins.

An open action closes automatically when the same test step later passes on a
build where one of its related macros changed, or (no related macros) when the
step passes again. Or by hand, with a note.

A step result can carry more than one verdict code ("codes", T8 b: current-limited and droop at the same cap): each
code gets its own rule. Without "codes" the step's "code" is the only one.
"""
import math
import string

import thresholds as th


class _Fill(dict):
	def __missing__(self, k):
		return "<%s?>" % k


def _neg(text):
	t = (text or "").strip()
	if t.startswith("-"):
		return t[1:].strip()
	if t.startswith("(-") and t.endswith(")"):
		return t[2:-1].strip()
	if t in ("0", "", "0.0"):
		return t or "0"
	return ("-" + t) if all(c.isdigit() or c == "." for c in t) else "(-%s)" % t


def _is_def(macros, name):
	t = (macros or {}).get(name)
	return t is not None and t != "(not defined)"


def layout_of(macros):
	"""'omni' / 'mecanum45' / 'rect' / 'unknown' from a macro snapshot ({name: text})."""
	if _is_def(macros, "WHEELS_OMNI"):
		return "omni"
	if _is_def(macros, "WHEELS_MECANUM_45"):
		return "mecanum45"
	if _is_def(macros, "WHEELS_MECANUM_RECT"):
		return "rect"
	if _is_def(macros, "OMNI_R"):
		return "omni"
	if _is_def(macros, "MECANUM_45_HAND"):
		return "mecanum45"
	return "unknown"


def _omni(ctx):
	return layout_of(ctx.get("macros")) == "omni"


def _not_omni(ctx):
	return not _omni(ctx)


def _limit_lines(ctx):
	m = ctx.get("m") or {}
	out = []
	if "suggest_IMU_PITCH_INVERT" in m:
		out.append("#define IMU_PITCH_INVERT	%s" % m["suggest_IMU_PITCH_INVERT"])
	for k in ("PITCH_MIN_ANG", "PITCH_MAX_ANG", "PITCH_ENC_MIN", "PITCH_ENC_MAX", "PITCH_ENC_SIGN"):
		if "suggest_" + k in m:
			out.append("#define %-18s %s" % (k, m["suggest_" + k]))
	out.append("#define PITCH_ENC_LIMITS")
	return out


def _deadband_line(ctx):
	m = ctx.get("m") or {}
	try:
		worst = abs(float(str(m.get("worst", "0 0")).split()[-1]))
	except ValueError:
		worst = 0.0
	return ["#define REMOTE_DEADBAND		%d	// DBUS counts; untouched sticks rest at up to %.1f" % (int(worst) + 3, worst)]


def _other_hand(ctx):
	h = ctx["macros"].get("MECANUM_45_HAND", "")
	return "MECANUM_45_HAND_A" if h.strip() in ("MECANUM_45_HAND_B", "2") else "MECANUM_45_HAND_B"


def _negate_lines(kind):
	def f(ctx):
		mac = ctx["macros"]
		return ["#define %s_%s_MULT\t\t\t%s" % (w, kind, _neg(mac.get("%s_%s_MULT" % (w, kind), "?")))
			for w in ("FR", "FL", "BL", "BR")]
	return f


def _fields(ctx):
	f = _Fill()
	f.update(ctx.get("macros") or {})
	f.update({k: _num(v) for k, v in (ctx.get("m") or {}).items()})
	f.update({k.replace(".", "_"): _num(v) for k, v in (ctx.get("live") or {}).items()})
	f["FEEDER_INVERT_NEG"] = _neg(f.get("FEEDER_INVERT", "1"))
	f["a_auto_why"] = _a_auto_why(ctx)
	m = ctx.get("m") or {}
	f["GRAVITY_AT"], f["GRAVITY_UP"] = _gravity(m, True)
	f["GRAVITY_DOWN"] = _gravity(m, False)[1]
	f["OTHER_HAND"] = _other_hand({"macros": f})
	lay = layout_of(ctx.get("macros"))
	f["LAYOUT"] = {"omni": "WHEELS_OMNI", "mecanum45": "WHEELS_MECANUM_45 %s" % f.get("MECANUM_45_HAND", ""),
		"rect": "WHEELS_MECANUM_RECT"}.get(lay, "the WHEELS_*")
	return f


def _num(v):
	if isinstance(v, float):
		return "%.4g" % v
	return v


def _max_speed_low(ctx):
	try:
		return float(ctx["macros"].get("MAX_SPEED", "0")) < th.T2_SUGGEST_MAX_SPEED
	except ValueError:
		return True


def _feeder_steady(ctx):
	"""True when T5 a (in the same run) found a steady FIRING segment: only then is a 'feeds away' answer a
	FEEDER_INVERT question. A stalled or chattering feeder doesn't feed at all, whatever the sign."""
	a = (ctx.get("steps") or {}).get("a_auto") or {}
	return bool((a.get("measured") or {}).get("feeder_steady"))


def _a_auto_why(ctx):
	a = (ctx.get("steps") or {}).get("a_auto") or {}
	code = a.get("code")
	if not a or code == "skip":
		return " (T5 a not run)"
	return {"feeder_stalled": " (it found the feeder stalled)", "feeder_chatter": " (it found the feeder chattering)"
		}.get(code, " (%s)" % code if code else "")


_GRAVITY_MACROS = ["PITCH_GRAVITY_FF_COS", "PITCH_GRAVITY_FF_SIN", "PITCH_GRAVITY_FF"]


def _gravity(m, up):
	"""(feedforward at the held angle, which way to change it) for a T6 hold result m (tests_def.gravity_measured):
	COS x cos(pit) + SIN x sin(pit) at pit = where it held. up: the barrel sags, it needs more push up there."""
	src, pit = m.get("gravity_ff_source"), m.get("mean_pit")
	if src is None or pit is None:
		return "unknown (no hold reading)", "redo the hold step"
	at = m.get("gravity_ff_text") or "?"
	word = "raise" if up else "lower"
	if src == "cos_sin":
		c, s_ = math.cos(float(pit)), math.sin(float(pit))
		sin_word = ("raise" if (s_ > 0) == up else "lower") if abs(s_) > 1e-3 else None
		out = "%s PITCH_GRAVITY_FF_COS (x cos = %.2f)" % (word, c)
		if sin_word:
			out += " or %s PITCH_GRAVITY_FF_SIN (x sin = %+.2f)" % (sin_word, s_)
		return at, out
	if src == "old":
		return at, "%s PITCH_GRAVITY_FF (a build before #51: PITCH_GRAVITY_FF_COS / _SIN fit both terms)" % word
	return at, ("add PITCH_GRAVITY_FF_COS / _SIN (#51)" if up else "check the pitch PID: there is no feedforward")


# T6 hold steps: (step id, how the action names it)
_HOLDS = (("b_level", "level"), ("c_up", "+20 deg"),
	("d_down", "low (PITCH_MIN_ANG + %.2f)" % th.T6_DOWN_ABOVE_MIN_RAD))


class Rule:
	def __init__(self, test, step, code, action, text, macros=(), lines=(), when=None, live=False):
		"""live=True: the fix can be made in the Tune tab, so a pass closes it whatever the build."""
		self.test, self.step, self.code, self.action = test, step, code, action
		self.text, self.macros, self.lines, self.when, self.live = text, tuple(macros), lines, when, live


R = Rule
RULES = [
	# T1 drive directions
	R("T1", "a_up", "fail", "T1.stick_channels", "stick channels wrong (bsp_dbus_input.c): up gave "
		"left_y {left_y}, left_x {left_x}"),
	R("T1", "a_right", "fail", "T1.stick_channels", "stick channels wrong (bsp_dbus_input.c): right gave "
		"left_x {left_x}, left_y {left_y}"),
	R("T1", "b_yaw_centre", "fail", "T1.yaw_center", "set YAW_CENTER {median_raw} (now {YAW_CENTER})",
		["YAW_CENTER"], ["#define YAW_CENTER \t\t\t\t{median_raw}"]),
	# omni: no hand to choose; a sideways / diagonal / wobbly motion is one wheel, not a column
	*[R("T1", s, "sideways", "T1.omni_corner", "%s went sideways / diagonal on omni (WHEELS_OMNI): a wheel is on "
		"the wrong corner (*_MOTOR_ID now FR {FR_MOTOR_ID}, FL {FL_MOTOR_ID}, BL {BL_MOTOR_ID}, BR {BR_MOTOR_ID}; "
		"index = CAN id - 1) or has a wrong sign: see the expected-sign table in the result, check each wheel's turn"
		% w, ["FR_MOTOR_ID", "FL_MOTOR_ID", "BL_MOTOR_ID", "BR_MOTOR_ID"] + ["%s_%s_MULT" % (x, c) for x in
		("FR", "FL", "BL", "BR") for c in ("VX", "VY")], when=_omni) for s, w in (("c_forward", "forward"),
		("c_right", "right"), ("c_spin", "spin"))],
	R("T1", "c_forward", "sideways", "T1.mecanum_hand", "switch MECANUM_45_HAND (now {MECANUM_45_HAND}) to the "
		"other hand", ["MECANUM_45_HAND"], ["#define MECANUM_45_HAND\t\t{OTHER_HAND}"], when=_not_omni),
	R("T1", "c_right", "sideways", "T1.mecanum_hand", "switch MECANUM_45_HAND (now {MECANUM_45_HAND}) to the "
		"other hand", ["MECANUM_45_HAND"], ["#define MECANUM_45_HAND\t\t{OTHER_HAND}"], when=_not_omni),
	R("T1", "c_forward", "reversed", "T1.vy_mult", "forward is reversed: negate that whole column, all four "
		"*_VY_MULT (darknus_2026_wheels.h, {LAYOUT} block)", ["FR_VY_MULT", "FL_VY_MULT", "BL_VY_MULT", "BR_VY_MULT"],
		_negate_lines("VY")),
	R("T1", "c_right", "reversed", "T1.vx_mult", "right is reversed: negate that whole column, all four "
		"*_VX_MULT (darknus_2026_wheels.h, {LAYOUT} block)", ["FR_VX_MULT", "FL_VX_MULT", "BL_VX_MULT", "BR_VX_MULT"],
		_negate_lines("VX")),
	R("T1", "c_spin", "reversed", "T1.yaw_mult", "spin is reversed: negate that whole column, all four "
		"*_YAW_MULT (darknus_2026_wheels.h, {LAYOUT} block)", ["FR_YAW_MULT", "FL_YAW_MULT", "BL_YAW_MULT",
		"BR_YAW_MULT"], _negate_lines("YAW")),
	R("T1", "d_follow", "away", "T1.follow_sign", "follow sign: chassis turns away from the barrel - flip the "
		"sign of follow_ang in chassis_center_yaw() (control_input_task.c), not the *_YAW_MULTs"),
	# T2 speed check
	R("T2", "speed", "bench_limits", "T2.bench_limits", "bench limits are ON: comment it out "
		"(CHASSIS_BENCH_LIMITS, darknus_2026_config.h)", ["CHASSIS_BENCH_LIMITS"], ["//#define CHASSIS_BENCH_LIMITS"]),
	R("T2", "speed", "max_speed_limited", "T2.max_speed", "MAX_SPEED-limited: MAX_SPEED {MAX_SPEED} -> %s "
		"(max useful %s)" % (th.T2_SUGGEST_MAX_SPEED, th.T2_MAX_USEFUL_SPEED), ["MAX_SPEED"],
		["#define MAX_SPEED \t\t    %s" % th.T2_SUGGEST_MAX_SPEED], when=_max_speed_low),
	R("T2", "speed", "current_limited", "T2.max_current", "current-limited: CHASSIS_MAX_CURRENT "
		"{CHASSIS_MAX_CURRENT} -> %d (rebuild), then add CHASSIS_KI in Tune" % th.T2_SUGGEST_MAX_CURRENT,
		["CHASSIS_MAX_CURRENT"], ["#define CHASSIS_MAX_CURRENT %d" % th.T2_SUGGEST_MAX_CURRENT]),
	R("T2", "speed", "gain_soft", "T2.chassis_kp", "gain too soft: raise chassis kp in Tune (now {wheels_kp})",
		["CHASSIS_KP"], live=True),
	# T3 kill switch (one action per row)
	*[R("T3", "row%d" % i, "fail", "T3.kill_row%d" % i, "kill switch (%s): {motor} not zero {delay_ms} ms after "
		"the switch edge (resolution {period_ms} ms)" % name)
		for i, name in enumerate(("remote, driving", "remote, flywheels", "keyboard, driving",
			"keyboard, flywheels"), 1)],
	# T4 systems
	R("T4", "a_modules", "fail", "T4.modules", "MC02 / modules not ready: {missing}"),
	R("T4", "b_referee", "no_bytes", "T4.ref_no_bytes", "referee: no bytes on the UART (g_ref_rx_bytes flat, "
		"link resets every {reset_every_s} s): wiring / TX-RX crossed / PM02 power"),
	R("T4", "b_referee", "no_frames", "T4.ref_no_frames", "referee: bytes ({rx_bps} B/s) but no valid frames (link "
		"resets every {reset_every_s} s, REF_STUCK_MS): baud or lead"),
	R("T4", "b_referee", "no_robot_id", "T4.ref_link", "referee: robot_id {robot_id}, not non-zero and steady "
		"for %ss - check the referee UART cable and the MC02" % th.T4_ID_STEADY_S),
	R("T4", "b_referee", "power_rate", "T4.power_rate", "referee 0x0202 rate {rate_hz} /s, expected %s-%s "
		"(docs %s Hz)" % (th.T4_POWER_RATE_MIN, th.T4_POWER_RATE_MAX, th.T4_POWER_RATE_HZ)),
	R("T4", "c_vtm", "no", "T4.vtm", "VTM / client video not working: {note}"),
	R("T4", "d_keys", "repo", "T4.close37", "repo key order correct: close PR #37"),
	R("T4", "d_keys", "datasheet", "T4.merge37", "receiver sends the datasheet key order: merge PR #37"),
	R("T4", "d_keys", "mixed", "T4.keys_mixed", "key bit order mixed: see the T4 table"),
	R("T4", "e_client", "no", "T4.client_drive", "driving/aiming from the client view failed: {note}"),
	# T5 launcher
	R("T5", "a_auto", "fsm_jam_loop", "T5.fsm_jam", "feeder FSM jam loop: FEEDER_JAM entered {jams_not_firing} "
		"time(s) with fire released (launcher_ctrl_data.firing == 0): merge PR #44"),
	R("T5", "a_auto", "jam_loop", "T5.jam_loop", "endless jam loop: {jams} FEEDER_JAM entries in %ds "
		"(FEEDER_JAM_TORQUE / feeder path)" % th.T5_JAM_WINDOW_S),
	R("T5", "a_auto", "flywheel_off", "T5.flywheel_speed", "flywheels not at speed: L {l_rpm} R {r_rpm}, target "
		"+/-{target} within {margin} (logical rpm = raw * DIR, DIR {dirs}) - check FRICTION_INVERT, LFRICTION_DIR / "
		"RFRICTION_DIR and the flywheel gains (Tune)", ["FRICTION_INVERT", "LFRICTION_DIR", "RFRICTION_DIR"]),
	R("T5", "a_auto", "feeder_stalled", "T5.feeder_stall", "feeder stalled: motor not turning at full current "
		"(|rpm| < %d %% of the target {feeder_target_rpm} for {feeder_stall_s} s with |output| >= %s x max_out "
		"{feeder_max_out}). C610 LED: 2 green blinks/s = OK. Calibrate: motor free, hold SET until fast green "
		"blink. Fast red = failed -> reseat 3-phase + 4-pin cables, retry, then swap the M2006 or C610." % (
		th.T5_FEEDER_SMALL_FRAC * 100, th.T5_FEEDER_FULL_FRAC)),
	R("T5", "a_auto", "feeder_chatter", "T5.feeder_chatter", "feeder chattering: the output flips sign on "
		"{feeder_flip_frac} of the samples while |rpm| stays small: kd too high for the per-second D (speed_pid, "
		"d_lpf_tau 0 on the feeder). Try kd 0 in Tune (FEEDER_KD now {FEEDER_KD})", ["FEEDER_KD"],
		["#define FEEDER_KD  \t\t\t0"], live=True),
	R("T5", "b_feeds", "no", "T5.flash_first", "the board isn't running this ELF: flash it, then redo T5",
		when=lambda ctx: ctx.get("board_ok") is False),
	R("T5", "b_feeds", "no", "T5.feeder_no_steady", "no FEEDER_INVERT change: the direction is only judged from a "
		"steady FIRING segment (|rpm - target| < %d %% for %s s) and T5 a had none{a_auto_why}. Fix the feeder "
		"first (T5 a's action), then redo T5 a and b" % (th.T5_FEEDER_STEADY_FRAC * 100, th.T5_FEEDER_STEADY_S),
		when=lambda ctx: not _feeder_steady(ctx)),
	R("T5", "b_feeds", "no", "T5.feeder_invert", "FEEDER_INVERT is {FEEDER_INVERT} in the flashed build: change "
		"to {FEEDER_INVERT_NEG}", ["FEEDER_INVERT"], ["#define FEEDER_INVERT\t\t\t{FEEDER_INVERT_NEG}"]),
	R("T5", "c_double", "yes", "T5.double_feed", "double feeds: {note}"),
	# T6 pitch hold
	R("T6", "a_limits", "imu_inverted", "T6.imu_invert", "muzzle-up makes imu_heading.pit fall: IMU_PITCH_INVERT "
		"{suggest_IMU_PITCH_INVERT}, then the pitch limits; {ratio_note}", ["IMU_PITCH_INVERT"], _limit_lines),
	R("T6", "a_limits", "measured", "T6.pitch_limits", "pitch limits measured at the stops (soft, ~0.05 rad from "
		"press to press): PITCH_MIN_ANG {suggest_PITCH_MIN_ANG}, PITCH_MAX_ANG {suggest_PITCH_MAX_ANG} (flashed "
		"{flashed_PITCH_MIN_ANG} / {flashed_PITCH_MAX_ANG}, more than %s rad apart), encoder limits (PITCH_ENC_LIMITS); "
		"{ratio_note}" % th.T6_LIMIT_TOL_RAD, ["PITCH_MIN_ANG", "PITCH_MAX_ANG", "PITCH_ENC_MIN", "PITCH_ENC_MAX",
		"PITCH_ENC_SIGN", "PITCH_ENC_LIMITS"], _limit_lines),
	R("T6", "a_sticks", "over_deadband", "T6.deadband", "untouched sticks rest outside REMOTE_DEADBAND "
		"({deadband}): {worst}", ["REMOTE_DEADBAND"], _deadband_line),
	R("T6", "a_sticks", "drift", "T6.deadband", "no deadband in this build and the untouched sticks rest at {worst}: "
		"add REMOTE_DEADBAND (needs the firmware that reads it)", ["REMOTE_DEADBAND"], _deadband_line),
	R("T6", "a_balance", "swings", "T6.balance", "balance the pitch stage (counterweight / move the axis)"),
	*[R("T6", s, "sag", "T6.sag", "pitch sags at %s (mean error {mean_err} rad, pit {mean_pit}): the gravity "
		"feedforward there is {GRAVITY_AT}; it needs more push up at this angle: {GRAVITY_UP}, or more pitch kp in "
		"Tune" % a, _GRAVITY_MACROS + ["PITCHRPM_KP"], live=True) for s, a in _HOLDS],
	*[R("T6", s, "high", "T6.high", "pitch sits above its target at %s (mean error {mean_err} rad, pit "
		"{mean_pit}): the gravity feedforward there is {GRAVITY_AT}, too much at this angle: {GRAVITY_DOWN}" % a,
		_GRAVITY_MACROS, live=True) for s, a in _HOLDS],
	*[R("T6", s, "ripple", "T6.ripple", "pitch ripple/buzz at %s ({pp} rad p-p): lower pitch kp or add kd "
		"(Tune)" % a, ["PITCHRPM_KP", "PITCHRPM_KD"], live=True) for s, a in _HOLDS],
]


RULES += [
	# T7 follow return
	R("T7", "a_return", "never_settles", "T7.never", "chassis follow never got within 0.05 rad in 5 s "
		"({never_settled} events): speed_pid's D is per second, so CHASSIS_YAW_KD {CHASSIS_YAW_KD} brakes the return; "
		"lower CHASSIS_YAW_KD or raise CHASSIS_YAW_KP (live in Tune on a build with PR #45), check CHASSIS_YAW_MIN",
		["CHASSIS_YAW_KP", "CHASSIS_YAW_KD", "CHASSIS_YAW_MIN"], live=True),
	R("T7", "a_return", "overshoot", "T7.overshoot", "chassis follow overshoots {overshoot_max_rad} rad (> %s "
		"proposed): raise CHASSIS_YAW_KD or lower CHASSIS_YAW_KP (now {CHASSIS_YAW_KP} / {CHASSIS_YAW_KD})" %
		th.T7_OVERSHOOT_RAD, ["CHASSIS_YAW_KP", "CHASSIS_YAW_KD"], live=True),
	R("T7", "a_return", "slow_saturated", "T7.max_rpm", "follow return {t05_median_s} s to 0.05 rad with the output "
		"at max_out (peak {peak_rate_max_rads} rad/s): rate-limited: raise CHASSIS_YAW_MAX_RPM (now "
		"{CHASSIS_YAW_MAX_RPM}) or SPIN_ACCELERATION (now {SPIN_ACCELERATION}) - the accel ramp also caps the return",
		["CHASSIS_YAW_MAX_RPM", "SPIN_ACCELERATION"]),
	R("T7", "a_return", "slow", "T7.slow", "chassis follow slow (median {t05_median_s} s to 0.05 rad, < %s proposed): "
		"raise CHASSIS_YAW_KP (now {CHASSIS_YAW_KP}) or lower CHASSIS_YAW_KD ({CHASSIS_YAW_KD})" % th.T7_T05_S,
		["CHASSIS_YAW_KP", "CHASSIS_YAW_KD"], live=True),
]


# T8 spin rate and power: one b step per cap (tests_def.b_sid)
_T8_B = ["b_%03d" % round(c * 100) for c in th.T8_CAPS]
RULES += [
	*[R("T8", s, "current_limited", "T8.current_limited", "spin at cap {cap}: {maxout_wheels} at max_out "
		"{maxout_pct_max} %% of the steady window (> %s %%): current-limited (CHASSIS_MAX_CURRENT {CHASSIS_MAX_CURRENT}, "
		"x the referee buffer scale). Spin no faster than the step below, or raise CHASSIS_MAX_CURRENT if the power "
		"budget allows (P_est {p_est_w} W here)" % th.T8_MAXOUT_PCT, ["CHASSIS_MAX_CURRENT"]) for s in _T8_B],
	*[R("T8", s, "droop", "T8.droop", "spin at cap {cap}: wheel / commanded {ratio} (< %s; mean droop {droop_pct_mean} "
		"%%): droop: raise CHASSIS_KI (Tune, wheels loop: ki {wheel_ki} live, CHASSIS_KI {CHASSIS_KI} flashed)" %
		th.T8_RATIO_LOW, ["CHASSIS_KI"], live=True) for s in _T8_B],
	*[R("T8", s, "heading", "T8.heading", "spin at cap {cap}: heading error {heading_mean} rad mean, {heading_pp} p-p "
		"(limits |mean| %s, p-p %s): gimbal can't hold heading: fit YAW_FF before going faster (YAW_FF_ENABLE, "
		"YAW_FF_GAIN {YAW_FF_GAIN}; T8 b's spin_dbg.omega_c_filt and heading error are the data)" % (
		th.T8_HEADING_MEAN_RAD, th.T8_HEADING_PP_RAD), ["YAW_FF_GAIN", "YAW_FF_ENABLE"]) for s in _T8_B],
]


def match(test, step, code, ctx):
	"""The rule for one step result, or None."""
	for r in RULES:
		if (r.test, r.step, r.code) == (test, step, code) and (r.when is None or r.when(ctx)):
			return r
	return None


def render(rule, ctx):
	f = _fields(ctx)
	lines = rule.lines(ctx) if callable(rule.lines) else list(rule.lines)
	return {"id": rule.action, "test": rule.test, "step": rule.step, "code": rule.code,
		"text": string.Formatter().vformat(rule.text, (), f),
		"macros": list(rule.macros), "live": rule.live,
		"lines": [string.Formatter().vformat(l, (), f) for l in lines]}


def actions_for(test, steps, ctx):
	"""steps: {step id: {"code":..., "measured": {...}}} -> [rendered action]. Each rule also sees the other steps
	of the same run as ctx["steps"] (T5 b looks at T5 a's feeder verdict)."""
	out = []
	for sid, s in steps.items():
		c = dict(ctx)
		c["steps"] = steps
		c["m"] = dict(s.get("measured") or {})
		if s.get("note"):
			c["m"]["note"] = s["note"]
		for code in s.get("codes") or [s.get("code")]:
			r = match(test, sid, code, c)
			if r is not None:
				out.append(render(r, c))
	return out


def should_close(action, test, step, status, cfg_now):
	"""True if this new step result closes the open action. action carries 'test', 'step',
	'macros' and 'config' (the macro texts when it was opened)."""
	if (action["test"], action["step"]) != (test, step) or status != "pass":
		return False
	if not action.get("macros") or action.get("live"):
		return True
	then = action.get("config") or {}
	return any(then.get(m) != cfg_now.get(m) for m in action["macros"])
