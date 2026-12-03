"""The six tests (hardware/BENCH_11NOV_RUNBOOK.md section 5, as given in the v3 brief), T7 (follow return,
the v3 addendum) and T8 (spin rate and power).

A test is a list of steps. Step kinds:
  auto     - evaluates the live samples since the step started until it has a verdict
  capture  - Capture records capture_s seconds (None = until Stop), then evaluates
  buttons  - the person answers with a button (optional note / number fields)
  ticks    - check boxes, then Done
  points   - one Capture button per named point (median of the last second); evaluate(points, ctx) once all
             are in
  summary  - no samples: evaluate(the other steps' results, ctx), again whenever a step of the test finishes
A capture step's fields (T8: the watt meter) are typed next to Capture; evaluate sees them as ctx.fields.
evaluate(rows, ctx) -> None (still waiting) or {"status", "code", "text", "measured", "thresholds", "table"}.
Every step can be redone or skipped; tests never lock each other.
"""
import thresholds as th

from . import analysis as an
from . import chassis, follow, fw, macros, spin


class Step:
	def __init__(self, sid, title, do, kind, evaluate=None, buttons=(), ticks=(), capture_s=None, fields=(),
			warn="", demo=None, demo_lead=0.0, watch=(), prompt=None, points=(), motion=None):
		self.sid, self.title, self.do, self.kind = sid, title, do, kind
		self.points = list(points)  # points: [(point id, what to do, button text)]
		self.motion = motion  # T1 c: 'forward' / 'right' / 'spin' -> wheel sign table on answer
		self.evaluate, self.buttons, self.ticks, self.capture_s = evaluate, buttons, ticks, capture_s
		self.fields, self.warn, self.demo, self.demo_lead = fields, warn, demo, demo_lead
		self.watch = watch  # keys shown live
		self.prompt = prompt  # capture: f(seconds since start) -> text

	def warning(self, ctx):
		"""warn may depend on the flashed build: a string or f(ctx) -> string."""
		return self.warn(ctx) if callable(self.warn) else self.warn

	def text(self, ctx):
		"""do may depend on the flashed build too (T6 d_down aims inside PITCH_MIN_ANG)."""
		return self.do(ctx) if callable(self.do) else self.do

	def demo_script(self, ctx):
		"""demo: [(seconds, {rc field: value})] or f(ctx) -> that list."""
		return (self.demo(ctx) if callable(self.demo) else self.demo) or []


class Test:
	def __init__(self, tid, title, chips, steps, keys):
		self.tid, self.title, self.chips, self.steps, self.keys = tid, title, chips, steps, keys


def R(status, code, text, measured=None, thresholds=None, table=None):
	return {"status": status, "code": code, "text": text, "measured": measured or {},
		"thresholds": thresholds or {}, "table": table or []}


def _dur(rows):
	return rows[-1][0] - rows[0][0] if len(rows) > 1 else 0.0


# ---------------------------------------------------------------------------
# T1 drive directions
# ---------------------------------------------------------------------------
def _stick(axis, other, word):
	def ev(rows, ctx):
		r = an.stick_held(rows, axis, other, 1)
		thr = {"on": th.T1_STICK_ON, "off_axis": th.T1_STICK_OFF_AXIS, "hold_s": th.T1_STICK_HOLD_S}
		if r:
			return R("pass", "pass", "%s: %s %+d, %s %+d for %.1f s" % (word, axis, r[1][axis], other, r[1][other],
				r[1]["held_s"]), r[1], thr)
		bad = an.stick_fail_hint(rows, axis, other, 1)
		if bad:
			return R("fail", "fail", "pushing %s moved the wrong channel: %s %s, %s %s" % (word, axis, bad.get(axis),
				other, bad.get(other)), bad, thr)
		return None
	return ev


def _yaw_centre(rows, ctx):
	r = an.yaw_centre(rows)
	if r is None:
		return None
	st, m = r
	m["YAW_CENTER"] = ctx.macro("YAW_CENTER")
	return R(st, st, "median adj_ang %.3f rad (raw %d, YAW_CENTER %s)" % (m["median_adj_rad"], m["median_raw"],
		m["YAW_CENTER"]), m, {"abs_adj_rad_below": th.T1_YAW_CENTRE_RAD})


def _signs(rows, ctx):
	s = an.wheel_signs(rows)
	drove = [w for w, v in s.items() if v != "0"]
	return {"wheel_signs": " ".join("%s%s" % (w, v) for w, v in s.items()), "drove": ",".join(drove) or "none"}


def _motion_buttons(ok_text):
	return [("OK (" + ok_text + ")", "ok", "pass"), ("reversed", "reversed", "fail"),
		("sideways / diagonal", "sideways", "fail")]


def motion_check(step, rows, ctx, r):
	"""T1 c: add the expected-vs-measured wheel sign table to an answered result r (in place). Expected signs
	come from the *_MULT in the flashed build; forward/right use the stick's sign, spin the sign that fits best
	(the spin direction itself is your answer)."""
	if not step.motion:
		return r
	moved = [(t, v) for t, v in rows if any(abs(v.get("%s.rpm" % w) or 0) >= th.T1_WHEEL_RPM_MOVING for w in fw.WHEELS)]
	signs = an.wheel_signs(rows)
	m = ctx.mults
	col = {"forward": "VY", "right": "VX", "spin": "YAW"}[step.motion]
	if step.motion == "spin":
		a = chassis.sign_table(m, "spin", signs, 1)
		b = chassis.sign_table(m, "spin", signs, -1)
		code, rows_, wrong = min((a, b), key=lambda x: len(x[2]))
	else:
		k = "left_y" if step.motion == "forward" else "left_x"
		stick = an.median([v.get(k) for _, v in moved if v.get(k) is not None])
		code, rows_, wrong = chassis.sign_table(m, step.motion, signs, -1 if stick is not None and stick < 0 else 1)
	r["measured"]["layout"] = chassis.LAYOUT_TEXT[ctx.layout]
	r["measured"]["sign_check"] = code
	r["measured"]["wrong_wheels"] = ",".join(wrong) or "-"
	r["table"] = ["expected sign per wheel (%s_MULT in the build) vs measured rpm sign: %s" % (col, {
		"match": "all as expected", "reversed": "every driven wheel the other way (that whole column)",
		"mixed": "some wheels wrong: a wheel on the wrong corner or a wrong sign", "none": "no wheel moved"}[code])]
	r["table"] += chassis.sign_lines(rows_, col)
	return r


T1 = Test("T1", "Drive directions", ["WHEELS_OMNI", "MECANUM_45_HAND", "YAW_CENTER"], [
	Step("a_up", "Stick up", "Remote: push the LEFT stick UP and hold it for 1 s.", "auto", _stick("left_y", "left_x", "up"),
		watch=["left_x", "left_y"], demo=[(0.3, {"left_y": 500}), (1.8, {"left_y": 0})]),
	Step("a_right", "Stick right", "Remote: push the LEFT stick RIGHT and hold it for 1 s.", "auto",
		_stick("left_x", "left_y", "right"), watch=["left_x", "left_y"],
		demo=[(0.3, {"left_x": 500}), (1.8, {"left_x": 0})]),
	Step("b_yaw_centre", "Yaw centre", "Right switch UP. Turn the barrel by hand to point straight over the chassis "
		"front, then click Capture (median over 2 s).", "capture", _yaw_centre, capture_s=th.T1_CAPTURE_S,
		watch=["adj", "raw"], demo=[(0, {"rsw": 1})]),
	Step("c_forward", "Forward", "On the floor, right switch DOWN: small left stick FORWARD (about a quarter) for 1-2 s. "
		"Which way did the robot go?", "buttons", buttons=_motion_buttons("forward"), watch=["FR.rpm", "FL.rpm",
		"BL.rpm", "BR.rpm"], demo=[(0, {"rsw": 2, "lsw": 2, "mode": 2}), (0.3, {"left_y": 180}), (2.3, {"left_y": 0})],
		motion="forward"),
	Step("c_right", "Right", "Small left stick RIGHT for 1-2 s. Which way did the robot go?", "buttons",
		buttons=_motion_buttons("right"), watch=["FR.rpm", "FL.rpm", "BL.rpm", "BR.rpm"],
		demo=[(0, {"rsw": 2}), (0.3, {"left_x": 180}), (2.3, {"left_x": 0})], motion="right"),
	Step("c_spin", "Spin", "Turn the side dial a little to spin (spinspin), 1-2 s. Did it spin the way the dial "
		"says (dial right = clockwise seen from above, per the spin spec)?", "buttons",
		buttons=[("OK", "ok", "pass"), ("reversed", "reversed", "fail")], watch=["FR.rpm", "FL.rpm", "BL.rpm", "BR.rpm"],
		demo=[(0, {"rsw": 2}), (0.3, {"side_dial": 500}), (2.3, {"side_dial": 0})], motion="spin"),
	Step("d_follow", "Chassis follow", "Right switch DOWN, barrel turned about 30 deg off the chassis front: does "
		"chassis-follow turn the chassis TOWARDS the barrel?", "buttons",
		buttons=[("yes, towards", "towards", "pass"), ("away", "away", "fail")], watch=["yaw_ang", "follow_out"],
		demo=[(0, {"rsw": 2, "_barrel": 0.52})]),
], lambda ctx: {**{"left_x": "g_remote_cmd.left_x", "left_y": "g_remote_cmd.left_y",
	"side_dial": "g_remote_cmd.side_dial", "adj": "yaw_motor.angle_data.adj_ang", "raw": "yaw_motor.raw_data.angle[0]", "yaw_ang": "yaw_motor.angle_data.adj_ang",
	"follow_out": "yaw_pid_data.output"}, **{w + ".rpm": "chassis_wheel[%d].raw_data.rpm" % i
	for w, i in ctx.wheels.items()}})


# ---------------------------------------------------------------------------
# T2 speed check
# ---------------------------------------------------------------------------
def _t2(rows, ctx):
	win = an.full_stick_window(rows)
	if win is None:
		return None
	t0, t1 = win
	released = rows[-1][0] > t1 + 0.05
	if not released and t1 - t0 < th.T2_HOLD_S + 1.0:
		return None
	sel = [r for r in rows if t1 - th.T2_TAIL_S <= r[0] <= t1]
	mo = lambda w: an.mean(an.vals(an.col(sel, w + ".max"))) or ctx.value("CHASSIS_MAX_CURRENT")
	code, m, table = an.t2_analyse(sel, mo, {"MAX_SPEED": ctx.value("MAX_SPEED"),
		"CHASSIS_SPEED_BOOST": ctx.value("CHASSIS_SPEED_BOOST"), "max_rpm": chassis.max_rpm(ctx.ms),
		"gearbox": chassis.gearbox(ctx.ms), "WHEEL_CIRC": chassis.wheel_circ_m(ctx.ms) * 100, "mults": ctx.mults,
		"bench_limits": ctx.defined("CHASSIS_BENCH_LIMITS")})
	m["held_s"] = round(t1 - t0, 2)
	m["MAX_SPEED"] = ctx.macro("MAX_SPEED")
	m["CHASSIS_MAX_CURRENT"] = ctx.macro("CHASSIS_MAX_CURRENT")
	thr = {"ratio_ok": th.T2_RATIO_OK, "ratio_low": th.T2_RATIO_LOW, "sat_low_pct": th.T2_SAT_LOW_PCT,
		"sat_high_pct": th.T2_SAT_HIGH_PCT, "target_min_rpm": th.T2_TARGET_MIN_RPM}
	lines = ["%-3s target %7s  actual %7s  output %7s / %-6s  sat %5s %%  ratio %s" % (r["wheel"], _f(r["target"], 0),
		_f(r["actual"], 0), _f(r["output"], 0), _f(r["max_out"], 0), _f(r["sat_pct"], 0), _f(r["ratio"], 3))
		for r in table]
	lines.append("speed estimate %s m/s, theoretical top (MAX_SPEED + BOOST) %s m/s  [%s: v = rim speed / "
		"|VY_MULT|, over the wheels with VY_MULT != 0]" % (_f(m["v_est_mps"], 2), _f(m["v_top_mps"], 2),
		chassis.LAYOUT_TEXT[ctx.layout]))
	text = {"bench_limits": "bench limits are ON (CHASSIS_BENCH_LIMITS defined): comment it out",
		"max_speed_limited": "tracking %s (>= %s), saturated %s %% (< %s): MAX_SPEED-limited" % (
			_f(m["ratio_min"], 3), th.T2_RATIO_OK, _f(m["sat_pct_max"], 0), th.T2_SAT_LOW_PCT),
		"current_limited": "saturated %s %% (>= %s), tracking %s (< %s): current-limited" % (_f(m["sat_pct_max"], 0),
			th.T2_SAT_HIGH_PCT, _f(m["ratio_min"], 3), th.T2_RATIO_LOW),
		"gain_soft": "saturated %s %% (< %s), tracking %s (< %s): gain too soft" % (_f(m["sat_pct_max"], 0),
			th.T2_SAT_HIGH_PCT, _f(m["ratio_min"], 3), th.T2_RATIO_LOW),
		"in_between": "tracking %s, saturated %s %%: between the verdict bands" % (_f(m["ratio_min"], 3),
			_f(m["sat_pct_max"], 0)),
		"no_data": "no wheel had |target| > %d rpm in the last second" % th.T2_TARGET_MIN_RPM}[code]
	status = {"max_speed_limited": "pass", "in_between": "warn"}.get(code, "fail")
	return R(status, code, text, m, thr, lines)


def _f(v, nd):
	if v is None:
		return "-"
	return ("%%.%df" % nd) % v


T2 = Test("T2", "Speed check", ["MAX_SPEED", "CHASSIS_SPEED_BOOST", "CHASSIS_MAX_CURRENT", "CHASSIS_BENCH_LIMITS",
	"CHASSIS_KP"], [
	Step("speed", "Full stick forward", "On the floor, right switch DOWN: hold FULL stick forward (left_y > %d, or W in "
		"keyboard mode) for at least %d s, then let go." % (th.T2_STICK_FULL, th.T2_HOLD_S), "auto", _t2,
		watch=["left_y", "FR.rpm", "FL.rpm", "BL.rpm", "BR.rpm"],
		demo=[(0, {"rsw": 2, "lsw": 2, "mode": 2}), (0.3, {"left_y": 660}), (3.6, {"left_y": 0})]),
], lambda ctx: {**{"left_y": "g_remote_cmd.left_y", "keys": "g_remote_cmd.keyboard_keys", "mode": "control_mode"},
	**{k: e for w, i in ctx.wheels.items() for k, e in ((w + ".rpm", "chassis_wheel[%d].raw_data.rpm" % i),
		(w + ".err", "chassis_wheel[%d].rpm_pid.error[0]" % i), (w + ".out", "chassis_wheel[%d].rpm_pid.output" % i),
		(w + ".max", "chassis_wheel[%d].rpm_pid.max_out" % i))}})


# ---------------------------------------------------------------------------
# T3 kill switch
# ---------------------------------------------------------------------------
def _kill(mode, what):
	def ev(rows, ctx):
		i = an.kill_edge(rows)
		if i is None or rows[-1][0] - rows[i][0] < th.T3_AFTER_EDGE_S:
			return None
		outs = {name: "out:" + name for name in ctx.shutdown}
		st, m = an.kill_analyse(rows, outs, i)
		before = rows[max(0, i - 20):i]
		wheel = max([abs(v.get(w + ".rpm") or 0) for _, v in before for w in fw.WHEELS] or [0])
		fly = max([abs(v.get(k) or 0) for _, v in before for k in ("L.rpm", "R.rpm")] or [0])
		modes = {v.get("mode") for _, v in before}
		m.update({"mode_before": "/".join(fw.MODES.get(x, str(x)) for x in modes if x is not None),
			"wheel_rpm_before": wheel, "flywheel_rpm_before": fly})
		pre = []
		if mode not in modes:
			pre.append("mode was not %s" % fw.MODES[mode])
		if what == "driving" and wheel < th.T3_DRIVING_RPM:
			pre.append("wheels were not driving (max %d rpm)" % wheel)
		if what == "flywheels" and fly < th.T3_SPINNING_RPM:
			pre.append("flywheels were not spinning (max %d rpm)" % fly)
		m["precondition"] = "; ".join(pre) or "ok"
		after = {}
		t_edge = rows[i][0]
		for dt in (0.0, 0.25, 0.5, 1.0):
			row = next((v for t, v in rows[i:] if t >= t_edge + dt), None)
			if row:
				after[dt] = "wheels max %d, flywheels max %d rpm" % (max(abs(row.get(w + ".rpm") or 0) for w in fw.WHEELS),
					max(abs(row.get(k) or 0) for k in ("L.rpm", "R.rpm")))
		table = ["+%.2f s: %s" % kv for kv in after.items()]
		table.append("delay to 0 after the switch edge, per output (ms): " + ", ".join("%s %s" % (
			k, "never" if v is None else v) for k, v in m.pop("per_motor_ms").items()))
		text = {"pass": "all outputs 0 within %s ms of the edge (<= %s ms = 2 control cycles; resolution %s ms)" % (
			m["delay_ms"], th.T3_ZERO_MS, m["period_ms"]),
			"warn": "%s 0 after %s ms: one sample, but a sample is %s ms (> %s ms): can't tell, raise the sample "
				"rate (Settings)" % (m["motor"], m["delay_ms"], m["period_ms"], th.T3_ZERO_MS),
			"fail": "%s not 0 %s ms after the edge (limit %s ms; resolution %s ms)" % (m["motor"], m["delay_ms"],
				th.T3_ZERO_MS, m["period_ms"])}[st]
		if pre:
			text += "  [precondition: %s]" % m["precondition"]
		return R(st, st, text, m, {"zero_within_ms": th.T3_ZERO_MS}, table)
	return ev


def _t3_keys(ctx):
	k = {"rsw": "g_remote_cmd.right_switch", "mode": "control_mode"}
	k.update({w + ".rpm": "chassis_wheel[%d].raw_data.rpm" % i for w, i in ctx.wheels.items()})
	li, ri = ctx.flywheels
	k.update({"L.rpm": "flywheel_motor[%d].raw_data.rpm" % li, "R.rpm": "flywheel_motor[%d].raw_data.rpm" % ri})
	k.update({"out:" + n: e for n, e in ctx.shutdown.items()})
	return k


_T3_DO = "%s mode, right switch DOWN, %s. Then flick the RIGHT switch UP. (Automatic: it times the outputs to 0.)"
T3 = Test("T3", "Kill switch", [], [
	Step("row1", "Remote, driving", _T3_DO % ("Remote", "drive with the left stick"), "auto", _kill(2, "driving"),
		watch=["rsw", "FR.rpm"], demo=[(0, {"mode": 2, "rsw": 2, "lsw": 2}), (0.3, {"left_y": 400}), (2.0, {"rsw": 1}),
		(2.6, {"left_y": 0})]),
	Step("row2", "Remote, flywheels", _T3_DO % ("Remote", "left switch MID so the flywheels spin"), "auto",
		_kill(2, "flywheels"), watch=["rsw", "L.rpm", "R.rpm"],
		demo=[(0, {"mode": 2, "rsw": 2, "lsw": 3}), (2.0, {"rsw": 1}), (2.5, {"lsw": 2})]),
	Step("row3", "Keyboard, driving", _T3_DO % ("Keyboard", "hold W to drive"), "auto", _kill(1, "driving"),
		watch=["rsw", "FR.rpm"], demo=[(0, {"mode": 1, "rsw": 2, "lsw": 2}), (0.3, {"keys": ["W"]}), (2.0, {"rsw": 1}),
		(2.6, {"keys": []})]),
	Step("row4", "Keyboard, flywheels", _T3_DO % ("Keyboard", "left switch MID so the flywheels spin"), "auto",
		_kill(1, "flywheels"), watch=["rsw", "L.rpm", "R.rpm"],
		demo=[(0, {"mode": 1, "rsw": 2, "lsw": 3}), (2.0, {"rsw": 1}), (2.5, {"lsw": 2, "mode": 2})]),
], _t3_keys)


# ---------------------------------------------------------------------------
# T4 systems (referee + camera + keyboard)
# ---------------------------------------------------------------------------
def _referee(rows, ctx):
	if _dur(rows) < max(th.T4_ID_STEADY_S + 1.0, th.REF_WINDOW_S):
		return None
	ok_id, rid = an.id_steady(rows)
	rate = an.counter_rate(rows, "txno")
	silent, stuck = fw.ref_timeouts(ctx.ms)
	link = an.ref_link(rows, silent, stuck)
	m = {"robot_id": rid, "rate_hz": None if rate is None else round(rate, 2), "link": link["code"],
		"rx_bps": None if link["rx_bps"] is None else round(link["rx_bps"]), "link_resets": link["resets"],
		"reset_every_s": link["reset_every_s"], "robot_data_hz": None if link["robot_hz"] is None else
		round(link["robot_hz"], 2), "buffer_energy": link["buffer"], "power_limit_applied": link["limit"]}
	thr = {"id_steady_s": th.T4_ID_STEADY_S, "rate_min": th.T4_POWER_RATE_MIN, "rate_max": th.T4_POWER_RATE_MAX,
		"rate_docs_hz": th.T4_POWER_RATE_HZ, "REF_SILENT_MS": silent, "REF_STUCK_MS": stuck}
	strip = [an.ref_strip_text(link)]
	if link["code"] in ("no_bytes", "no_frames"):
		r = R("fail", link["code"], link["text"], m, thr, strip)
		return r
	if not ok_id:
		return R("fail", "no_robot_id", "robot_id %s: not non-zero and steady for %s s" % (rid, th.T4_ID_STEADY_S), m,
			thr, strip)
	if rate is None or not th.T4_POWER_RATE_MIN <= rate <= th.T4_POWER_RATE_MAX:
		return R("fail", "power_rate", "robot_id %s steady; 0x0202 rate %s /s (expected %s-%s, docs %s)" % (
			rid, m["rate_hz"], th.T4_POWER_RATE_MIN, th.T4_POWER_RATE_MAX, th.T4_POWER_RATE_HZ), m, thr, strip)
	return R("pass", "pass", "robot_id %s steady; 0x0202 rate %s /s (docs %s); %s" % (rid, m["rate_hz"],
		th.T4_POWER_RATE_HZ, link["text"]), m, thr, strip)


def _keys(rows, ctx):
	if not rows:
		return None
	code, overall, table = an.keys_analyse(rows, rows[0][0])
	overall = {"repo": "repo order correct: KEY_OFFSET_* in robot_config.h match the receiver",
		"datasheet": "receiver sends the DATASHEET order: robot_config.h KEY_OFFSET_* bits 4-7 are wrong",
		"mixed": "mixed: see table"}[code]
	lines = ["%-6s observed bit %-8s repo %-3d datasheet %-3d %s" % (r["key"], ",".join(map(str, r["bits"])) or "-",
		r["repo"], r["datasheet"], r["verdict"]) for r in table]
	status = {"repo": "pass", "datasheet": "fail", "mixed": "fail"}[code]
	return R(status, code, overall, {"observed": {r["key"]: r["bits"] for r in table}},
		{"key_hold_s": th.T4_KEY_HOLD_S, "frac": th.T4_KEY_FRAC}, lines)


def _key_prompt(sec):
	for k, t0, t1 in an.key_windows(0.0):
		if sec < t0:
			return "release all keys... next: %s" % k
		if sec < t1:
			return "HOLD %s  (%.1f s)" % (k, t1 - sec)
	return "done: release"


def _key_demo():
	out = []
	for k, t0, t1 in an.key_windows(0.0):
		out += [(t0 + 0.1, {"keys": [k]}), (t1 - 0.1, {"keys": []})]
	return out


T4 = Test("T4", "Systems: referee + camera + keyboard", [], [
	Step("a_modules", "MC02 and modules", "Check on the robot, tick each:", "ticks",
		ticks=["MC02 shows no module offline (armour x4, SM01, LI01, VTM)", "LI01 mounted", "Q not pressed yet"]),
	Step("b_referee", "Referee link", "Leave it running (automatic, about %d s): bytes on the referee UART, link "
		"resets, robot_id non-zero and steady, 0x0202 power/heat rate." % max(th.T4_ID_STEADY_S + 1, th.REF_WINDOW_S),
		"auto", _referee, watch=["rx", "resets", "robot_id", "txno", "buffer"]),
	Step("c_vtm", "VTM video", "VTM linked and video showing in the RoboMaster Client?", "buttons",
		buttons=[("yes", "yes", "pass"), ("no", "no", "fail")], fields=["note"]),
	Step("d_keys", "Keyboard bit order", "Click Capture, then press and HOLD each key when told (W S A D Shift Ctrl Q E, "
		"%d s each)." % th.T4_KEY_HOLD_S, "capture", _keys, capture_s=an.key_windows(0.0)[-1][2] + 0.3,
		warn="Don't hold Shift+Ctrl for 5 s with the right switch UP: that resets the MCU.", watch=["keys"],
		prompt=_key_prompt, demo=_key_demo()),
	Step("e_client", "Drive from the client", "Drove and aimed using only the client view?", "buttons",
		buttons=[("yes", "yes", "pass"), ("no", "no", "fail")], fields=["note"]),
], lambda ctx: {**fw.REF, "keys": "g_remote_cmd.keyboard_keys", "rsw": "g_remote_cmd.right_switch"})


# ---------------------------------------------------------------------------
# T5 launcher
# ---------------------------------------------------------------------------
def _t5(rows, ctx):
	if _dur(rows) < 1.0:
		return None
	target = int((ctx.value("PROJECTILE_SPEED") or 20.5) * (ctx.value("PROJECTILE_SPEED_RATIO") or 310))
	margin = ctx.value("LAUNCHER_MARGIN") or 300
	code, m = an.launcher_analyse(rows, target, margin, ctx.macro("FEEDER_INVERT"), dirs=ctx.dirs[:2],
		feeder_max_out=ctx.value("FEEDER_MAX_CURRENT"))
	m["FEEDER_KD"] = ctx.macro("FEEDER_KD")
	strip = an.state_strip(rows)
	t0 = rows[0][0]
	table = ["feeder_state: " + "  ".join("%.1f-%.1fs %s" % (a - t0, b - t0, fw.FEEDER_STATES.get(s, s))
		for a, b, s in strip[:40])]
	table += feeder_lines(m)
	table.append("flywheels, last second at speed: L raw %s logical %s, R raw %s logical %s  (logical = raw * DIR; "
		"%s)" % (m.get("l_raw"), m.get("l_rpm"), m.get("r_raw"), m.get("r_rpm"), ctx.dirs[2]))
	if m.get("jams_not_firing"):
		table.append("feeder_state went into FEEDER_JAM %d time(s) with launcher_ctrl_data.firing == 0" %
			m["jams_not_firing"])
	if ctx.board_ok is False:
		table.append("board check is RED: the board isn't running this ELF")
	thr = {"target": target, "margin": margin, "jam_max_in_10s": th.T5_JAM_MAX}
	text = {"pass": "flywheels L %s R %s (target +/-%d within %d), spin-up %s s, %d jams" % (m.get("l_rpm"), m.get("r_rpm"),
		target, margin, m["spinup_s"], m["jams"]),
		"fsm_jam_loop": "feeder FSM jam loop: FEEDER_JAM entered %d time(s) while firing == 0 (fire released)" % (
			m.get("jams_not_firing") or 0),
		"feeder_stalled": "feeder stalled: motor not turning at full current (|rpm| < %d %% of the target for %s s, "
			"> %s s, with |output| >= %s x max_out %s)" % (th.T5_FEEDER_SMALL_FRAC * 100, _f(m["feeder_stall_s"], 2),
			th.T5_STALL_S, th.T5_FEEDER_FULL_FRAC, _f(m["feeder_max_out"], 0)),
		"feeder_chatter": "feeder chattering: the output flips sign on %s of the samples while |rpm| < %d %% of the "
			"target (>= %s): kd too high for the per-second D (FEEDER_KD %s; try kd 0)" % (
			_f(m["feeder_flip_frac"], 2), th.T5_CHATTER_RPM_FRAC * 100, th.T5_CHATTER_FLIP_FRAC, m["FEEDER_KD"]),
		"jam_loop": "endless jam loop: %d FEEDER_JAM entries in %d s (> %d)" % (m["jams_in_10s"], th.T5_JAM_WINDOW_S,
			th.T5_JAM_MAX),
		"flywheel_off": "flywheels not at speed: L %s R %s (target +/-%d within %d)" % (m.get("l_rpm"), m.get("r_rpm"),
			target, margin)}[code]
	thr.update({"feeder_small_frac": th.T5_FEEDER_SMALL_FRAC, "feeder_full_frac": th.T5_FEEDER_FULL_FRAC,
		"stall_s": th.T5_STALL_S, "chatter_flip_frac": th.T5_CHATTER_FLIP_FRAC, "chatter_s": th.T5_CHATTER_S,
		"chatter_rpm_frac": th.T5_CHATTER_RPM_FRAC,
		"steady_frac": th.T5_FEEDER_STEADY_FRAC, "steady_s": th.T5_FEEDER_STEADY_S})
	return R("pass" if code == "pass" else "fail", code, text, m, thr, table)


def feeder_lines(m):
	"""T5 a table lines for the feeder while FIRING (an.feeder_analyse) and the direction verdict."""
	if not m.get("feeder_firing_n"):
		return ["feeder: no FIRING sample with rpm / error / output read: no stall, chatter or direction verdict"]
	out = ["feeder while FIRING (%d samples): target %s rpm, max_out %s; not turning at full current for %s s "
		"(stalled above %s s); output sign flips %s of the samples with |rpm| < %d %% of the target (chattering at "
		">= %s)" % (m["feeder_firing_n"], m["feeder_target_rpm"], _f(m["feeder_max_out"], 0),
		_f(m["feeder_stall_s"], 2), th.T5_STALL_S, _f(m["feeder_flip_frac"], 2), th.T5_CHATTER_RPM_FRAC * 100,
		th.T5_CHATTER_FLIP_FRAC)]
	if m["feeder_steady"]:
		out.append("feeder direction, from a steady FIRING segment (|rpm - target| < %d %% for %s s; longest %s s): "
			"rpm %s (sign %s), target sign %s; FEEDER_INVERT in the flashed build: %s" % (
			th.T5_FEEDER_STEADY_FRAC * 100, th.T5_FEEDER_STEADY_S, _f(m["feeder_steady_s"], 2), m["feeder_steady_rpm"],
			m["feeder_sign"], m["feeder_target_sign"], m["FEEDER_INVERT"]))
	else:
		out.append("feeder direction: no verdict - no steady FIRING segment (|rpm - target| < %d %% for %s s; longest "
			"%s s). Median rpm while FIRING %s; FEEDER_INVERT in the flashed build: %s" % (
			th.T5_FEEDER_STEADY_FRAC * 100, th.T5_FEEDER_STEADY_S, _f(m["feeder_steady_s"], 2),
			m.get("feeder_rpm_firing"), m["FEEDER_INVERT"]))
	return out


def _yesno(word_yes, word_no, yes_ok=True):
	return [(word_yes, "yes", "pass" if yes_ok else "fail"), (word_no, "no", "fail" if yes_ok else "pass")]


T5 = Test("T5", "Launcher, 5-10 projectiles", ["FEEDER_INVERT", "FRICTION_INVERT", "PROJECTILE_SPEED",
	"LAUNCHER_MARGIN", "LFRICTION_DIR", "RFRICTION_DIR"], [
	Step("a_auto", "Fire", "Click Capture. Left switch MID (flywheels), wait for spin-up, then UP to fire 5-10 "
		"projectiles, back to MID for 2 s (flywheels on, fire released: the feeder must stop), then DOWN. Click "
		"Stop.", "capture", _t5, capture_s=None, watch=["L.rpm", "R.rpm", "state", "feeder.rpm", "feeder.out", "firing"],
		demo=[(0, {"mode": 2, "rsw": 3, "lsw": 2}), (0.3, {"lsw": 3}), (2.5, {"lsw": 1}), (6.0, {"lsw": 3}),
			(7.5, {"lsw": 2})]),
	Step("b_feeds", "Feed direction", "Did the feeder push projectiles TOWARDS the flywheels?", "buttons",
		buttons=_yesno("yes, towards", "no, away")),
	Step("c_double", "Double feeds", "Any double feeds? (and how many projectiles fired)", "buttons",
		buttons=[("no double feeds", "no", "pass"), ("double feeds", "yes", "fail")], fields=["fired", "note"]),
], lambda ctx: {"L.rpm": "flywheel_motor[%d].raw_data.rpm" % ctx.flywheels[0],
	"R.rpm": "flywheel_motor[%d].raw_data.rpm" % ctx.flywheels[1], "state": "feeder_state",
	"feeder.rpm": "feeder_motor.raw_data.rpm", "feeder.out": "feeder_motor.rpm_pid.output",
	"feeder.err": "feeder_motor.rpm_pid.error[0]", "feeder.max": "feeder_motor.rpm_pid.max_out",
	"lsw": "g_remote_cmd.left_switch", "rsw": "g_remote_cmd.right_switch", "firing": "launcher_ctrl_data.firing"})


# ---------------------------------------------------------------------------
# T6 pitch hold
# ---------------------------------------------------------------------------
def _hold(word, aim=None):
	"""aim: f(ctx) -> the angle the step asks for (rad) or None; reported next to where the barrel held."""
	def ev(rows, ctx):
		r = an.pitch_hold(rows)
		if r is None:
			return None
		code, m = r
		thr = {"abs_mean_err_below": th.T6_MEAN_ERR_RAD, "pp_below": th.T6_PP_RAD}
		a = aim(ctx) if aim else None
		text = "%s%s: pit %.3f, target %.3f rad, mean error %+.4f (< %s), p-p %.4f (< %s): %s" % (word,
			" (aim %+.2f)" % a if a is not None else "", m["mean_pit"], m["target"], m["mean_err"], th.T6_MEAN_ERR_RAD,
			m["pp"], th.T6_PP_RAD, {"pass": "holds", "sag": "sags", "high": "sits high", "ripple": "ripple/buzz"}[code])
		if a is not None:
			m["aim_rad"] = round(a, 3)
			m["PITCH_MIN_ANG"] = ctx.macro("PITCH_MIN_ANG")
		m.update(gravity_measured(ctx.ms, m["mean_pit"]))
		table = ["gravity feedforward where it held: %s (controller frame%s)" % (m["gravity_ff_text"],
			", before PITCH_MOTOR_DIR %s" % ctx.macro("PITCH_MOTOR_DIR") if ctx.defined("PITCH_MOTOR_DIR") else "")]
		return R("pass" if code == "pass" else "fail", code, text, m, thr, table)
	return ev


def gravity_measured(ms, pit):
	"""The build's pitch gravity feedforward at imu_heading.pit = pit, for a hold result and its action (rules
	show COS x cos(pit) + SIN x sin(pit) at the test angle). Falls back to PITCH_GRAVITY_FF on a build before #51."""
	g = macros.gravity_ff(ms)
	return {"gravity_ff_cos": g["cos"], "gravity_ff_sin": g["sin"], "gravity_ff_source": g["source"],
		"gravity_ff_at_pit": round(macros.gravity_ff_at(g, pit)), "gravity_ff_text": macros.gravity_ff_text(g, pit)}


def down_aim(ctx):
	"""T6 d_down aims inside the flashed limits: PITCH_MIN_ANG + T6_DOWN_ABOVE_MIN_RAD (-0.35 + 0.15 = -0.20 rad on
	the 14 Nov build), not a fixed -20 deg that can sit at or past the lower limit. None without PITCH_MIN_ANG."""
	lo = ctx.value("PITCH_MIN_ANG")
	return None if lo is None else lo + th.T6_DOWN_ABOVE_MIN_RAD


def _down_do(ctx):
	a = down_aim(ctx)
	where = ("about %+.2f rad = PITCH_MIN_ANG %s + %s (nose down, inside the flashed limits; watch pit)" % (a,
		ctx.macro("PITCH_MIN_ANG"), th.T6_DOWN_ABOVE_MIN_RAD) if a is not None else
		"about -20 deg (nose down; no PITCH_MIN_ANG in this build)")
	return _HOLD_DO % (where, th.T6_HOLD_S)


def _down_demo(ctx):
	"""Gimbal off and on again (the demo target restarts at 0), then right stick down until the target reaches the
	aim (the demo pitch rate is 0.5 rad/s at full stick)."""
	a = down_aim(ctx)
	a = -0.35 if a is None else a
	t_move = abs(a) / 0.5
	return [(0, {"rsw": 1}), (0.1, {"rsw": 3}), (0.2, {"right_y": -660 if a < 0 else 660}),
		(0.2 + t_move, {"right_y": 0})]


def _limits(points, ctx):
	need = ("bottom", "top", "up")
	if any(points.get(k) is None or None in points[k].values() for k in need):
		missing = [k for k in need if points.get(k) is None or None in points[k].values()]
		return R("fail", "no_data", "no imu_heading.pit / pitch encoder reading for: %s" % ", ".join(missing))
	fl = {k: ctx.value(k) for k in ("PITCH_MIN_ANG", "PITCH_MAX_ANG", "PITCH_ENC_MIN", "PITCH_ENC_MAX", "PITCH_ENC_SIGN",
		"IMU_PITCH_INVERT")}
	fl["PITCH_ENC_LIMITS"] = ctx.defined("PITCH_ENC_LIMITS")
	code, m, sug = an.pitch_limits(points["bottom"], points["top"], points["up"], fl)
	thr = {"margin_rad": th.T6_LIMIT_MARGIN_RAD, "same_within_rad": th.T6_LIMIT_TOL_RAD, "point_s": th.T6_LIMIT_POINT_S}
	for k, v in sug.items():
		m["suggest_" + k] = v
	for k in ("PITCH_MIN_ANG", "PITCH_MAX_ANG", "PITCH_ENC_LIMITS", "IMU_PITCH_INVERT"):
		m["flashed_" + k] = ctx.macro(k)
	table = ["imu_heading.pit: bottom %+.3f  top %+.3f  up-a-little %+.3f rad" % (m["imu_bottom"], m["imu_top"], m["imu_up"]),
		"pitch encoder adj_ang: bottom %+.3f  top %+.3f  up-a-little %+.3f rad" % (m["enc_bottom"], m["enc_top"], m["enc_up"]),
		"encoder / IMU ratio between the stops: " + m["ratio_note"]]
	if code != "no_move":
		table += ["paste-ready:"] + ["  #define %-18s %s" % (k, v) for k, v in sug.items()] + ["  #define PITCH_ENC_LIMITS"]
	if m.get("enc_wraps"):
		table.append("the encoder reading jumps by more than pi between the stops: it wraps, check PITCH_CENTER first")
	if not ctx.defined("PITCH_ENC_LIMITS") and ctx.defined("PITCH_ENC_MIN"):
		table.append("PITCH_ENC_LIMITS is off in this build (the clamp is in the firmware since PR #50): define it to "
			"use the encoder limits, once the ratio above is 1:1")
	elif not ctx.defined("PITCH_ENC_LIMITS"):
		table.append("PITCH_ENC_* and PITCH_ENC_LIMITS are not in this build: they need the firmware change that "
			"reads them (PR #50)")
	text = {"imu_inverted": "muzzle up made imu_heading.pit FALL (%+.3f rad): IMU_PITCH_INVERT %s, then the limits "
			"below" % (m["d_imu_small"], sug.get("IMU_PITCH_INVERT")),
		"measured": "measured: PITCH_MIN_ANG %s, PITCH_MAX_ANG %s (flashed %s / %s; differs by more than %s rad, the "
			"stops are soft): paste-ready lines below" % (sug.get("PITCH_MIN_ANG"), sug.get("PITCH_MAX_ANG"),
			ctx.macro("PITCH_MIN_ANG"), ctx.macro("PITCH_MAX_ANG"), th.T6_LIMIT_TOL_RAD),
		"pass": "the flashed limits match the stops (within %s rad)" % th.T6_LIMIT_TOL_RAD,
		"no_move": "the 'up a little' move changed the readings by less than %s rad (imu %+.3f, encoder %+.3f): "
			"redo it with a bigger move" % (th.T6_SIGN_MIN_RAD, m["d_imu_small"], m["d_enc_small"])}[code]
	status = {"pass": "pass", "measured": "info"}.get(code, "fail")
	return R(status, code, text, m, thr, table)


def _sticks(rows, ctx):
	db = ctx.value("REMOTE_DEADBAND")
	r = an.stick_drift(rows, db)
	if r is None:
		return None
	code, m = r
	thr = {"deadband": db if db is not None else "no deadband in this build", "drift_counts": th.T6_STICK_DRIFT,
		"mean_over_s": th.T6_STICK_S}
	vals_ = "  ".join("%s %s" % (k, m[k]) for k in ("left_x", "left_y", "right_x", "right_y"))
	if db is None:
		text = "no deadband in this build (REMOTE_DEADBAND not defined); 2 s means: %s%s" % (vals_, (
			": drift goes straight to the gimbal" if code == "drift" else ""))
	else:
		text = "2 s means: %s vs REMOTE_DEADBAND %s: %s" % (vals_, db, "inside" if code == "pass" else "OUTSIDE")
	return R("pass" if code == "pass" else ("warn" if db is None else "fail"), code, text, m, thr)


def stick_rate(speed):
	"""Full-stick gimbal rate (rad/s) from REMOTE_*_SPEED (rad per DR16 frame): remote_gimbal_input() adds
	stick / 660 * speed once per frame, and control_input_task runs once per DR16 frame (~14 ms), so x 70."""
	return None if speed is None else abs(speed) * th.DR16_FRAMES_PER_S


def _pitch_speed_warn(ctx):
	v = ctx.value("REMOTE_PITCH_SPEED")
	if v is not None and abs(v) > th.T6_PITCH_SPEED_HIGH:
		return ("stick pitch rate is high: REMOTE_PITCH_SPEED %s x %d = %.1f rad/s at full stick (> %s): use the "
			"mouse or a light touch" % (ctx.macro("REMOTE_PITCH_SPEED"), th.DR16_FRAMES_PER_S, stick_rate(v),
			th.T6_PITCH_RATE_HIGH))
	return ""


_HOLD_DO = ("Right switch MID or DOWN. Move the barrel to %s with the right stick or mouse, let go, then click "
	"Capture (%d s).")
_LIM_POINTS = [("bottom", "Tilt the barrel DOWN until it just touches the armour", "Capture bottom"),
	("top", "Tilt UP to the top stop", "Capture top"),
	("up", "Back down to the armour, then tilt UP a little (a few degrees)", "Capture up-a-little")]
# chips: the testsui line shows the ones the build defines (macros.visible): COS / SIN on main, the old
# PITCH_GRAVITY_FF on a build before #51
T6 = Test("T6", "Pitch hold", ["PITCH_GRAVITY_FF_COS", "PITCH_GRAVITY_FF_SIN", "PITCH_GRAVITY_FF", "PITCH_MOTOR_DIR",
	"PITCHRPM_KP", "PITCH_MIN_ANG", "PITCH_MAX_ANG", "IMU_PITCH_INVERT", "PITCH_ENC_LIMITS", "REMOTE_DEADBAND",
	"REMOTE_PITCH_SPEED"], [
	Step("a_limits", "Pitch limits", "Right switch UP (gimbal off). Move the barrel by hand to each point, hold it "
		"still for 1 s, then click its button (median over the last %.0f s)." % th.T6_LIMIT_POINT_S, "points", _limits,
		points=_LIM_POINTS, watch=["pit", "enc"],
		demo=[(0, {"rsw": 1, "_hand_pit": -0.42}), (1.4, {"_click": "bottom"}), (1.6, {"_hand_pit": 0.55}),
			(3.0, {"_click": "top"}), (3.2, {"_hand_pit": -0.42}), (4.2, {"_hand_pit": -0.30}), (5.4, {"_click": "up"}),
			(5.6, {"_hand_pit": None})]),
	Step("a_sticks", "Sticks untouched", "Hands off both sticks (remote on), then click Capture (%d s)." %
		th.T6_STICK_S, "capture", _sticks, capture_s=th.T6_STICK_S, watch=["left_x", "left_y", "right_x", "right_y"],
		demo=[(0, {"rsw": 1})], demo_lead=0.3),
	Step("a_balance", "Balance", "Power off or right switch UP. Set the barrel level and let go.", "buttons",
		buttons=[("stays", "stays", "pass"), ("swings nose-down", "swings", "fail")]),
	Step("b_level", "Hold level", _HOLD_DO % ("level", th.T6_HOLD_S), "capture", _hold("level"), capture_s=th.T6_HOLD_S,
		watch=["pit", "target"], demo=[(0, {"rsw": 3})], demo_lead=1.5, warn=_pitch_speed_warn),
	Step("c_up", "Hold +20 deg", _HOLD_DO % ("about +20 deg (nose up, inside PITCH_MAX_ANG)", th.T6_HOLD_S), "capture",
		_hold("+20 deg"), capture_s=th.T6_HOLD_S, watch=["pit", "target"], warn=_pitch_speed_warn,
		demo=[(0, {"rsw": 3}), (0.1, {"right_y": 660}), (0.8, {"right_y": 0})], demo_lead=2.5),
	Step("d_down", "Hold low (MIN + %.2f)" % th.T6_DOWN_ABOVE_MIN_RAD, _down_do, "capture", _hold("low", down_aim),
		capture_s=th.T6_HOLD_S, watch=["pit", "target"], warn=_pitch_speed_warn, demo=_down_demo, demo_lead=3.0),
], lambda ctx: {"pit": "imu_heading.pit", "target": "gimbal_ctrl_data.pitch", "out": "pitch_motor.rpm_pid.output",
	"rsw": "g_remote_cmd.right_switch", "enc": "pitch_motor.angle_data.adj_ang", "left_x": "g_remote_cmd.left_x",
	"left_y": "g_remote_cmd.left_y", "right_x": "g_remote_cmd.right_x", "right_y": "g_remote_cmd.right_y"})


# ---------------------------------------------------------------------------
# T7 follow return
# ---------------------------------------------------------------------------
def follow_rows(rows):
	"""Add e = wrap_pi(adj_ang - follow_face) to rows that carry yaw_ang / face."""
	return [(t, dict(v, e=follow.follow_error(v.get("yaw_ang"), v.get("face")))) for t, v in rows]


def _t7(rows, ctx):
	if _dur(rows) < 1.0:
		return None
	evs = follow.events(follow_rows(rows), ctx.yaw_factor)
	st, code, m = follow.verdict(evs)
	m["CHASSIS_YAW_KP"], m["CHASSIS_YAW_KD"] = ctx.macro("CHASSIS_YAW_KP"), ctx.macro("CHASSIS_YAW_KD")
	m["CHASSIS_YAW_MAX_RPM"] = ctx.macro("CHASSIS_YAW_MAX_RPM")
	m["SPIN_ACCELERATION"] = ctx.macro("SPIN_ACCELERATION")
	thr = {"start_rad": th.FOLLOW_START_RAD, "end_rad": th.FOLLOW_END_RAD, "t05_median_below_s": th.T7_T05_S,
		"overshoot_below_rad": th.T7_OVERSHOOT_RAD, "events_per_side": th.T7_EVENTS_PER_SIDE,
		"rad_s_per_act_yaw": None if ctx.yaw_factor is None else round(ctx.yaw_factor, 3)}
	f = lambda v, fmt: "-" if v is None else fmt % v
	table = [follow.event_line(e) for e in evs] or ["no event: |e| never went above %s rad" % th.FOLLOW_START_RAD]
	table.append("peak rate = |act_yaw| * %s rad/s (%s)" % (f(ctx.yaw_factor, "%.3g"), ctx.yaw_factor_note))
	text = {"pass": "median %s s to 0.05 rad (< %s), max overshoot %s rad (< %s), %d+%d events" % (
			f(m["t05_median_s"], "%.2f"), th.T7_T05_S, f(m["overshoot_max_rad"], "%.3f"), th.T7_OVERSHOOT_RAD,
			m["events_plus"], m["events_minus"]),
		"too_few": "%d events on the + side, %d on the - side (want %d each)" % (m["events_plus"], m["events_minus"],
			th.T7_EVENTS_PER_SIDE),
		"never_settles": "%d event(s) never got under 0.05 rad within %s s" % (m["never_settled"], th.FOLLOW_TIMEOUT_S),
		"overshoot": "overshoot %s rad (>= %s); median %s s to 0.05 rad" % (f(m["overshoot_max_rad"], "%.3f"),
			th.T7_OVERSHOOT_RAD, f(m["t05_median_s"], "%.2f")),
		"slow": "median %s s to 0.05 rad (>= %s); output at max_out %s of the time" % (f(m["t05_median_s"], "%.2f"),
			th.T7_T05_S, f(m["sat_frac_median"], "%.2f")),
		"slow_saturated": "median %s s to 0.05 rad (>= %s) with the output at max_out (CHASSIS_YAW_MAX_RPM %s) %s of "
			"the return" % (f(m["t05_median_s"], "%.2f"), th.T7_T05_S, ctx.macro("CHASSIS_YAW_MAX_RPM"),
			f(m["sat_frac_median"], "%.2f"))}[code]
	return R(st, code, text, m, thr, table)


def _t7_demo():
	out, t = [(0, {"rsw": 2, "lsw": 2, "mode": 2})], 0.5
	for i in range(6):
		out.append((t, {"_barrel": 1.57 if i % 2 == 0 else -1.57}))
		t += 5.5
	return out


T7 = Test("T7", "Follow return", ["CHASSIS_YAW_KP", "CHASSIS_YAW_KI", "CHASSIS_YAW_KD", "CHASSIS_YAW_MAX_RPM",
	"SPIN_ACCELERATION", "WHEELS_OMNI", "OMNI_R"], [
	Step("a_return", "Gimbal 90 deg, x3 each side", "On the floor, right switch DOWN (chassis follow on). Click "
		"Capture, then turn the gimbal about 90 deg (right stick or mouse) and hold it there until the chassis has "
		"caught up; then 90 deg back the other way. Three times each side, then click Stop.", "capture", _t7,
		capture_s=None, watch=["yaw_ang", "act_yaw", "out"], demo=_t7_demo(), demo_lead=0.2),
], lambda ctx: dict(fw.FOLLOW))

# ---------------------------------------------------------------------------
# T8 spin rate and power
# ---------------------------------------------------------------------------
METER_FIELD = "watt meter W"  # the optional per-step reading of a watt meter on the chassis supply


def b_sid(cap):
	"""T8 b step id for a cap: 0.6 -> 'b_060'."""
	return "b_%03d" % round(cap * 100)


def _meter(ctx):
	try:
		return float(str(ctx.fields.get(METER_FIELD, "")).strip())
	except ValueError:
		return None


def _rads(ctx, cap):
	f = ctx.yaw_factor
	return "-" if f is None or cap is None else "%.2f" % (cap * f)


def _spin_warn(ctx):
	out = []
	if ctx.spin_var is False:
		out.append("This ELF has no g_spin_rate_max (S1): the cap is SPIN_RATE_MAX %s whatever you type, so only that "
			"step can find a steady window. Rebuild with S1 to test the others." % ctx.macro("SPIN_RATE_MAX"))
	if ctx.defined("SPIN_POWER_AWARE"):
		out.append("SPIN_POWER_AWARE is on: the cap drops with the referee buffer, so act_yaw may never reach it.")
	return "  ".join(out)


def _b_do(cap):
	def do(ctx):
		return ("Tune > Spin: type %.2f in g_spin_rate_max (Enter) = %s rad/s. On the floor, right switch DOWN: "
			"keyboard mode Q (E stops it), or remote mode, left switch DOWN, side dial at full. Click Capture once it "
			"spins, hold it at least %d s, stop the spin, click Stop. Analysed: the last %d s with |act_yaw| within %d "
			"%% of the cap. Optional: type the watt meter reading (chassis supply) while it spins." % (cap,
			_rads(ctx, cap), th.T8_HOLD_S, th.T8_STEADY_S, th.T8_STEADY_FRAC * 100))
	return do


def _wheel_lines(wheels):
	out = ["wheel  target rpm      rpm  droop %   output      amps  at max_out %  temp C"]
	for x in wheels:
		out.append("%-5s  %10s  %7s  %7s  %7s  %8s  %13s  %6s" % (x["wheel"], _f(x["target"], 0), _f(x["rpm"], 0),
			_f(x["droop_pct"], 1), _f(x["out"], 0), _f(x["amps"], 2), _f(x["maxout_pct"], 1),
			"-" if x["temp"] is None else x["temp"]))
	return out


def _ref_line(m):
	if not m.get("ref_power_live") and not m.get("ref_robot_live"):
		return "referee: no 0x0202 / 0x0201 frames in the window (link not live): buffer and limit not read"
	return "referee: buffer_energy min %s J (0x0202%s), chassis_power_limit %s W (0x0201%s)" % (
		_f(m.get("buffer_min_j"), 0), "" if m.get("ref_power_live") else " not live", _f(m.get("p_lim_w"), 0),
		"" if m.get("ref_robot_live") else " not live")


def _p_lines(m):
	return ["P_est %s W (max %s) = per wheel max(0, KT_ROTOR x I x w) + K_CU x I^2, + 4 x P0 (%s W)" % (
		_f(m.get("p_est_w"), 1), _f(m.get("p_est_max_w"), 1), _f(4 * th.P0, 0)),
		"  I = the COMMANDED output x 20/16384 A (the DM3520 echoes the command): an ESTIMATE, a watt meter is the truth"]


def _t8_thr():
	return {"steady_s": th.T8_STEADY_S, "steady_frac": th.T8_STEADY_FRAC, "maxout_pct": th.T8_MAXOUT_PCT,
		"ratio_low": th.T8_RATIO_LOW, "heading_pp_rad": th.T8_HEADING_PP_RAD, "heading_mean_rad": th.T8_HEADING_MEAN_RAD,
		"KT_ROTOR": round(th.KT_ROTOR, 5), "K_CU": th.K_CU, "P0": th.P0, "amps_per_count": round(th.AMPS_PER_COUNT, 6)}


def _idle(rows, ctx):
	if _dur(rows) < 1.0:
		return None
	code, m, wheels = spin.analyse_idle(rows, spin.Geometry(ctx.ms), ctx.value("CHASSIS_MAX_CURRENT"))
	if _meter(ctx) is not None:
		m["meter_w"] = _meter(ctx)
	outs = ", ".join("%s %s" % (x["wheel"], _f(x["out"], 0)) for x in wheels)
	text = {"idle": "idle (chassis on, no spin): P_est %s W (4 x P0 = %s W + the wheels); wheel outputs %s" % (
			_f(m["p_est_w"], 1), _f(4 * th.P0, 0), outs),
		"spinning": "it was spinning (spin_dbg.spin_active on %s of the samples): stop the spin (E / dial centred) and "
			"redo" % _f(m["spinning_frac"], 2),
		"moving": "the chassis was turning (|act_yaw| > %s on %s of the samples: chassis follow after a spin?): wait "
			"until it stops, then redo" % (th.T8_SPIN_ON, _f(m["moving_frac"], 2)),
		"chassis_off": "the chassis is off (right switch not DOWN): P_est %s W is only 4 x P0; right switch DOWN and "
			"redo" % _f(m["p_est_w"], 1)}[code]
	table = _wheel_lines(wheels) + _p_lines(m) + [_ref_line(m)]
	return R("pass" if code == "idle" else "fail", code, text, m, _t8_thr(), table)


def _spin_step(cap):
	def ev(rows, ctx):
		if _dur(rows) < 1.0:
			return None
		geo = spin.Geometry(ctx.ms)
		live = spin.cap_read(rows)
		used = live if live is not None else cap
		codes, m, wheels = spin.analyse_step(rows, used, geo, ctx.value("CHASSIS_MAX_CURRENT"))
		m.update({"cap_step": cap, "cap_source": "g_spin_rate_max" if live is not None else "the step (no "
			"g_spin_rate_max read)", "SPIN_RATE_MAX": ctx.macro("SPIN_RATE_MAX"), "SPIN_DIRECTION":
			ctx.macro("SPIN_DIRECTION"), "YAW_REL_SIGN": ctx.macro("YAW_REL_SIGN")})
		kp, ki = (an.median([v[k] for _, v in rows if v.get(k) is not None]) for k in ("wheel_kp", "wheel_ki"))
		m["wheel_kp"], m["wheel_ki"] = kp, ki
		if _meter(ctx) is not None:
			m["meter_w"] = _meter(ctx)
		table = []
		if live is not None and abs(live - cap) > th.T8_STEADY_FRAC * cap:
			table.append("g_spin_rate_max read %.3g during this step, the step is %.2f: analysed at %.3g (type %.2f in "
				"Tune and redo to fill this row)" % (live, cap, live, cap))
		if codes is None:
			text = ("no steady window: |act_yaw| never stayed within %d %% of %.2f for %s s (longest %s s; |act_yaw| "
				"median %s, max %s)" % (th.T8_STEADY_FRAC * 100, used, th.T8_STEADY_S, _f(m["longest_s"], 1),
				_f(m["act_yaw_abs_median"], 3), _f(m["act_yaw_abs_max"], 3)))
			if live is None and ctx.spin_var is not True:
				text += ("; no g_spin_rate_max in this build (S1): it spins at SPIN_RATE_MAX %s" %
					ctx.macro("SPIN_RATE_MAX"))
			return R("fail", "no_steady", text, m, _t8_thr(), table)
		f = lambda v, nd=2: _f(v, nd)
		text = "cap %.2f: commanded %s rad/s (%s rev/s), gyro %s, wheels %s rad/s (wheel / commanded %s); P_est %s W; " \
			"heading error %s rad mean, %s p-p" % (used, f(m["cmd_rads"]), f(m["cmd_revs"]), f(m["gyro_rads"]),
			f(m["wheel_rads"]), f(m["ratio"], 3), f(m["p_est_w"], 1), _sg(m["heading_mean"]), f(m["heading_pp"], 3))
		why = {"current_limited": "current-limited: %s at max_out %s %% of the window (> %s %%)" % (m["maxout_wheels"],
				f(m["maxout_pct_max"], 1), th.T8_MAXOUT_PCT),
			"droop": "droop: wheel / commanded %s < %s (mean droop %s %%)" % (f(m["ratio"], 3), th.T8_RATIO_LOW,
				f(m["droop_pct_mean"], 1)),
			"heading": "gimbal can't hold heading: " + " and ".join(x for x in (
				"p-p %s > %s" % (f(m["heading_pp"], 3), th.T8_HEADING_PP_RAD) if (m["heading_pp"] or 0) >
				th.T8_HEADING_PP_RAD else "", "|mean| %s > %s" % (f(abs(m["heading_mean"] or 0), 3),
				th.T8_HEADING_MEAN_RAD) if abs(m["heading_mean"] or 0) > th.T8_HEADING_MEAN_RAD else "") if x)}
		if codes:
			text += "  --  " + "; ".join(why[c] for c in codes)
		table += ["steady window: the last %s s of a %s s run with |act_yaw| within %d %% of %.2f (%s)" % (
				f(m["window_s"], 1), f(m["longest_s"], 1), th.T8_STEADY_FRAC * 100, used, m["cap_source"]),
			"rates, rad/s (rev/s): commanded %s (%s) = act_yaw %s x %s; gyro (spin_dbg.omega_c_filt) %s (%s)" % (
				f(m["cmd_rads"]), f(m["cmd_revs"]), _sg(m["act_yaw_mean"], 4), _f(ctx.yaw_factor, 3), f(m["gyro_rads"]),
				f(m["gyro_revs"])),
			"  wheels %s (%s) = mean rpm x sign(YAW_MULT) / CHASSIS_GEARBOX / 60 x WHEEL_CIRC / R; wheel / commanded "
			"%s" % (f(m["wheel_rads"]), f(m["wheel_revs"]), f(m["ratio"], 3))]
		table += _wheel_lines(wheels)
		table += _p_lines(m)
		if "meter_w" in m:
			table.append("watt meter %s W: meter - estimate %+.1f W" % (_f(m["meter_w"], 1), m["meter_w"] - m["p_est_w"])
				if m["p_est_w"] is not None else "watt meter %s W" % _f(m["meter_w"], 1))
		table += ["heading error (spin_dbg.heading_err): mean %s rad, p-p %s" % (_sg(m["heading_mean"]),
			f(m["heading_pp"], 3)), _ref_line(m)]
		r = R("warn" if codes else "pass", codes[0] if codes else "pass", text, m, _t8_thr(), table)
		r["codes"] = codes
		return r
	return ev


def _sg(v, nd=3):
	return "-" if v is None else ("%+." + str(nd) + "f") % v


def _spinup(rows, ctx):
	if _dur(rows) < 1.0:
		return None
	live = spin.cap_read(rows)
	cap = live if live is not None else ctx.value("SPIN_RATE_MAX")
	code, m = spin.analyse_spinup(rows, cap, spin.Geometry(ctx.ms))
	m["cap_source"] = "g_spin_rate_max" if live is not None else "SPIN_RATE_MAX (no g_spin_rate_max read)"
	f = lambda v, nd=2: _f(v, nd)
	if code in ("no_spin", "not_from_rest"):
		return R("fail", code, {"no_spin": "act_yaw never went above %s: no spin in the capture" % th.T8_SPIN_ON,
			"not_from_rest": "the capture starts spinning: stop the spin, click Capture, then start it"}[code], m,
			_t8_thr())
	times = "95 %% of the cap after: act_yaw %s s (the ramp), wheels %s s, gyro %s s" % (f(m["t95_cmd_s"]),
		f(m["t95_wheel_s"]), f(m["t95_gyro_s"]))
	text = "cap %s (%s rad/s): %s; peak P_est %s W; E_over %s J above P_lim %s W" % (_f(m["cap"], 2),
		f(m["target_rads"]), times, f(m["p_est_peak_w"], 1), f(m["e_over_j"], 1), _f(m["p_lim_w"], 0))
	if code == "short":
		text += "  --  held %s s at the cap (want %s s): hold it longer" % (f(m["held_s"], 1), th.T8_SPINUP_HOLD_S)
	elif code == "never_95":
		text += "  --  the wheels never reached 95 %% of the cap's rate (peak %s %%)" % _f(
			(m["wheel_peak_frac"] or 0) * 100, 0)
	table = ["spin start: spin_dbg.spin_active 0 -> 1 (a build without it: |act_yaw| > %s after rest); rates to %d %% "
		"of cap x %s rad/s" % (th.T8_SPIN_ON, th.T8_SPINUP_FRAC * 100, _f(ctx.yaw_factor, 3))]
	if abs(m.get("act_yaw_at_start") or 0) > 5 * th.T8_SPIN_ON:
		table.append("act_yaw was %+.3f when the spin started: the chassis was still turning (chassis follow), so the "
			"times are short; wait until it stops and redo" % m["act_yaw_at_start"])
	table += [
		"E_over = integral of max(0, P_est - P_lim) dt from the start until the spin is stopped; P_lim %s W from %s" % (
			_f(m["p_lim_w"], 0), m["p_lim_source"]),
		"referee buffer_energy min %s J" % _f(m["buffer_min_j"], 0) if m.get("ref_power_live") else
		"referee: 0x0202 not live (no buffer_energy)"]
	thr = dict(_t8_thr(), spinup_frac=th.T8_SPINUP_FRAC, spinup_hold_s=th.T8_SPINUP_HOLD_S, p_limit_default=th.T8_P_LIMIT)
	return R({"measured": "pass"}.get(code, "warn"), code, text, m, thr, table)


def _summary(results, ctx):
	"""T8 d: the steps across, the paste-ready lines. results: {sid: result} of this run."""
	f = lambda v, nd=2: _f(v, nd)
	steps = []
	for c in th.T8_CAPS:
		r = results.get(b_sid(c)) or {}
		m = r.get("measured") or {}
		steps.append((c, r, m if m.get("p_est_w") is not None else None))
	have = [(c, m) for c, _, m in steps if m]
	row = "%-5s %4s %5s %5s %5s %5s %5s %6s %6s %6s %6s %5s %5s %6s %4s"
	table = ["rad/s: cmd, gyro, wheel; W: P_est, meter; rad: heading error; J: referee buffer; C: wheel temp",
		row % ("step", "cap", "cmd", "rev/s", "gyro", "wheel", "ratio", "droop%", "P_est", "meter", "head", "p-p",
			"buf", "maxout", "temp")]
	for c, r, m in steps:
		if not m:
			table.append("%-5s %4.2f  %s" % (b_sid(c), c, "%s (%s)" % (r["code"], r.get("status")) if r else "not run"))
			continue
		table.append(row % (b_sid(c), f(m["cap"]), f(m["cmd_rads"]), f(m["cmd_revs"]), f(m["gyro_rads"]),
			f(m["wheel_rads"]), f(m["ratio"]), f(m["droop_pct_mean"], 1), f(m["p_est_w"], 1), f(m.get("meter_w"), 1),
			_sg(m["heading_mean"], 2), f(m["heading_pp"]), f(m.get("buffer_min_j"), 0), f(m["maxout_pct_max"], 1) + "%",
			"-" if m["temp_max"] is None else m["temp_max"]))
	a = (results.get("a_idle") or {}).get("measured") or {}
	if a.get("p_est_w") is not None:
		table.append("idle (a): P_est %s W" % f(a["p_est_w"], 1))
	c_ = results.get("c_spinup") or {}
	cm = c_.get("measured") or {}
	if cm.get("t95_cmd_s") is not None:
		table.append("spin-up (c) to cap %s: 95 %% after act_yaw %s s, wheels %s s, gyro %s s" % (f(cm["cap"]),
			f(cm["t95_cmd_s"]), f(cm["t95_wheel_s"]), f(cm["t95_gyro_s"])))
		table.append("  peak P_est %s W; E_over %s J above P_lim %s W (%s)" % (f(cm["p_est_peak_w"], 1),
			f(cm["e_over_j"], 1), _f(cm["p_lim_w"], 0), cm["p_lim_source"]))
	m = {"steps_analysed": len(have)}
	if not have:
		return R("warn", "no_data", "no T8 b step with a steady window yet", m, {"p_budget_w": th.T8_P_BUDGET}, table)
	sug = spin.suggest_cap([(mm["cap"], mm["p_est_w"]) for _, mm in have])
	m["suggest_SPIN_RATE_MAX"] = sug
	table.append("paste-ready (darknus_2026_spin.h):")
	if sug is not None:
		top = max(mm["cap"] for _, mm in have) == sug
		table.append("  #define SPIN_RATE_MAX\t\t\t%.2ff\t// ESTIMATE: highest T8 step with P_est <= %s W%s" % (
			sug, _f(th.T8_P_BUDGET, 0), " (the highest step tested: it may go higher)" if top else ""))
	else:
		table.append("  SPIN_RATE_MAX: no step at or below P_est %s W (lowest: %s W at cap %s): keep it below %s" % (
			_f(th.T8_P_BUDGET, 0), f(min(mm["p_est_w"] for _, mm in have), 1),
			f(min(have, key=lambda x: x[1]["p_est_w"])[1]["cap"]), f(min(mm["cap"] for _, mm in have))))
	verdict_, opp, used = spin.yaw_rel_sign([(mm["act_yaw_mean"], mm["gyro_rads"]) for _, mm in have])
	m["yaw_rel_sign"] = verdict_
	now = ctx.value("YAW_REL_SIGN")
	now = 1 if now is None else (1 if now >= 0 else -1)
	if verdict_ == "flip":
		m["suggest_YAW_REL_SIGN"] = -now
		table.append("  #define YAW_REL_SIGN\t\t\t%d\t// T8: omega_c_filt against act_yaw on %d of %d steps (flashed "
			"%s)" % (-now, opp, used, ctx.macro("YAW_REL_SIGN")))
	elif verdict_ == "ok":
		table.append("  YAW_REL_SIGN %s: sign OK (omega_c_filt has act_yaw's sign on %d of %d steps)" % (
			ctx.macro("YAW_REL_SIGN"), used - opp, used))
	else:
		table.append("  YAW_REL_SIGN: no step with |omega_c_filt| >= %s rad/s yet" % th.T8_GYRO_MIN_RADS)
	table.append("  (act_yaw already carries SPIN_DIRECTION %s; it and omega_c_filt are both CCW-positive)" %
		ctx.macro("SPIN_DIRECTION"))
	pairs = [(mm["cap"], mm["meter_w"], mm["p_est_w"]) for _, mm in have if mm.get("meter_w") is not None]
	if pairs:
		table.append("watt meter vs estimate:")
		for c, mw, pw in pairs:
			table.append("  cap %s: meter %s W, P_est %s W (meter - estimate %+.1f W, %+.0f %%)" % (f(c), f(mw, 1),
				f(pw, 1), mw - pw, (mw - pw) / pw * 100 if pw else 0))
		p0 = spin.fit_p0([(mw, pw) for _, mw, pw in pairs])
		m["p0_fit_w"] = round(p0, 2)
		table.append("  least-squares P0 = %.2f W per wheel fits this meter (thresholds.P0 %s, proposed)" % (p0, th.P0))
	text = "%d of %d caps analysed; suggested SPIN_RATE_MAX %s (ESTIMATE, P_est <= %s W); YAW_REL_SIGN %s" % (
		len(have), len(th.T8_CAPS), "-" if sug is None else "%.2f" % sug, _f(th.T8_P_BUDGET, 0),
		{"flip": "-> %d" % -now, "ok": "OK", "unknown": "?"}[verdict_])
	if "p0_fit_w" in m:
		text += "; P0 fit %.2f W" % m["p0_fit_w"]
	return R("info", "summary", text, m, {"p_budget_w": th.T8_P_BUDGET, "gyro_min_rads": th.T8_GYRO_MIN_RADS}, table)


def _from_rest(cap=None):
	"""Demo: the chassis at rest and on. Right switch UP (spin and chassis follow reset, as on the robot), the barrel back
	over the chassis front by hand, right switch DOWN again (keyboard mode); optionally a cap typed in Tune."""
	first = {"rsw": 1, "lsw": 2, "mode": 1, "keys": []}
	if cap is not None:
		first["_spin_cap"] = cap
	return [(0, first), (0.45, {"_adj": 0.0}), (0.5, {"rsw": 2})]


def _b_demo(cap):
	"""Type the cap in Tune, Q to spin, hold T8_HOLD_S + 1 s, E (keyboard mode)."""
	return [(0, {"rsw": 2, "lsw": 2, "mode": 1, "keys": [], "_spin_cap": cap}), (0.3, {"keys": ["Q"]}),
		(0.5, {"keys": []}), (th.T8_HOLD_S + 1.3, {"keys": ["E"]}), (th.T8_HOLD_S + 1.5, {"keys": []})]


T8 = Test("T8", "Spin rate and power", ["SPIN_RATE_MAX", "SPIN_DIRECTION", "YAW_REL_SIGN", "CHASSIS_KP", "CHASSIS_KI",
	"CHASSIS_MAX_CURRENT", "OMNI_R", "WHEEL_CIRC"], [
	Step("a_idle", "Idle", "On the floor, right switch DOWN (chassis on), sticks centred, no spin. Click Capture (%d s): "
		"the baseline P_est and wheel outputs. Optional: the watt meter reading." % th.T8_IDLE_S, "capture", _idle,
		capture_s=th.T8_IDLE_S, fields=[METER_FIELD], watch=["act_yaw", "FR.out", "FL.out", "BL.out", "BR.out"],
		demo=lambda ctx: _from_rest(), demo_lead=1.5),
	*[Step(b_sid(c), "Spin at %.2f" % c, _b_do(c), "capture", _spin_step(c), capture_s=None, fields=[METER_FIELD],
		warn=_spin_warn, watch=["cap", "act_yaw", "dbg.omega_c_filt", "FR.rpm", "dbg.heading_err"], demo=_b_demo(c),
		demo_lead=0.2) for c in th.T8_CAPS],
	Step("c_spinup", "Spin-up", "From rest (spin off, chassis on): type the cap to check in Tune > Spin (the suggested "
		"SPIN_RATE_MAX), click Capture, then Q (or the full dial) and hold %d s after it reaches the cap; stop the spin, "
		"click Stop. Times to %d %% of the cap, peak P_est, E_over above the chassis power limit." % (
		th.T8_SPINUP_HOLD_S, th.T8_SPINUP_FRAC * 100), "capture", _spinup, capture_s=None, warn=_spin_warn,
		watch=["cap", "act_yaw", "dbg.omega_c_filt", "ref.buffer"],
		demo=lambda ctx: _from_rest(th.T8_DEMO_SPINUP_CAP) + [(1.5, {"keys": ["Q"]}), (1.7, {"keys": []}),
			(6.5, {"keys": ["E"]}), (6.7, {"keys": []})], demo_lead=1.0),
	Step("d_result", "Result", "The table across the steps above and the paste-ready lines (it updates when a step "
		"finishes).", "summary", _summary),
], lambda ctx: spin.t8_keys(ctx.ms))

TESTS = [T1, T2, T3, T4, T5, T6, T7, T8]
BY_ID = {t.tid: t for t in TESTS}


class Ctx:
	"""What a test needs from the window: the build's macros, wheel/flywheel indices, board check, whether the ELF has
	g_spin_rate_max (has_expr from the window; None = not known), and the values typed in a step's fields."""

	def __init__(self, ms, board_ok=None, live=None, has_expr=None, fields=None):
		self.ms, self.board_ok, self.live = ms, board_ok, live or {}
		self.spin_var = None if has_expr is None else bool(has_expr(spin.SPIN_VAR))
		self.fields = dict(fields or {})
		self.wheels = fw.wheel_index(ms)
		self.flywheels = fw.flywheel_index(ms)
		self.shutdown = fw.shutdown_outputs(ms)
		self.layout = chassis.layout(ms)
		self.mults = chassis.mults_or_default(ms)
		self.dirs = fw.flywheel_dirs(ms)
		self.yaw_factor, self.yaw_factor_note = chassis.yaw_factor(ms)

	def macro(self, n):
		"""The body as written; a build option reads "on" / "off"."""
		return macros.display(self.ms, n) if self.ms else "?"

	def value(self, n):
		return self.ms.value(n) if self.ms else None

	def defined(self, n):
		return bool(self.ms and self.ms.defined(n))


def verdict(step_results):
	"""Overall test verdict from {sid: result}: fail if any fail, pass if all done pass/info, else partial."""
	st = [r.get("status") for r in step_results.values()]
	if any(s == "fail" for s in st):
		return "fail"
	if st and all(s in ("pass", "info") for s in st):
		return "pass"
	return "partial"
