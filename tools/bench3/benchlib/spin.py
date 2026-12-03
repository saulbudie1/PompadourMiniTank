"""T8 (spin rate and power) and the Tune tab's spin loop: chassis rates, the power estimate, the steady window.
Pure functions on rows = [(t, {key: value})], no Tk.

Chassis rates are rad/s, CCW positive (spin_logic.c conventions):
  commanded = act_yaw x the rad/s factor (chassis.yaw_factor: |YAW_MULT| x u_max / R, 7.25 on the omni build)
  gyro      = spin_dbg.omega_c_filt (gimbal gyro minus the yaw encoder rate x YAW_REL_SIGN, gimbal_control_task.c)
  wheel     = mean over the wheels of rpm x sign(YAW_MULT) / CHASSIS_GEARBOX / 60 x WHEEL_CIRC / R (both in cm)

The power estimate uses the COMMANDED current (rpm_pid.output): the DM3520's feedback current echoes the command
(darkstd/MOTOR_CONVERSION.md), so nothing here measures current. A watt meter on the chassis supply is the truth;
fit_p0() fits the per-wheel draw at rest to its readings.
"""
import math

import thresholds as th

from . import analysis as an
from . import chassis, fw

SPIN_VAR = fw.SPIN_VAR  # S1 (feat/spin-rate-runtime): the spin cap as a variable. Older builds: SPIN_RATE_MAX
# spin_dbg_t (utils/Inc/spin_logic.h): movement_control_task writes cmd_yaw / act_yaw / lead, gimbal_control_task the
# rates and heading_err (= gimbal_ctrl_data.delta_yaw), control_input_task spin_active / interlock_bits
DBG = ["cmd_yaw", "act_yaw", "theta", "omega_rel", "omega_c_raw", "omega_c_filt", "ff_out", "heading_err", "lead",
	"spin_active", "interlock_bits"]
# referee power fields: 0x0202 buffer_energy (J) and its frame counter, 0x0201 chassis_power_limit (W) and its counter,
# PR #29's g_ref_power_limit_applied where the build has it
REF = {"ref.buffer": "ref_power_data.buffer_energy", "ref.txno": "ref_power_data_txno",
	"ref.limit": "ref_robot_data.chassis_power_limit", "ref.robot_txno": "ref_robot_data_txno",
	"ref.applied": "g_ref_power_limit_applied"}


def keys(ms):
	"""{key: expr}: what the Tune spin loop plots and records. All four wheels (target via error[0], rpm, output,
	max_out, temperature), act_yaw, spin_dbg.*, the IMU yaw, the referee power fields and g_spin_rate_max."""
	wi = fw.wheel_index(ms)
	k = {"act_yaw": "act_yaw", "cap": SPIN_VAR, "imu_yaw": "imu_heading.yaw"}
	k.update({"dbg." + f: "spin_dbg." + f for f in DBG})
	for w in fw.WHEELS:
		c = "chassis_wheel[%d]" % wi[w]
		k.update({w + ".rpm": c + ".raw_data.rpm", w + ".err": c + ".rpm_pid.error[0]", w + ".out": c + ".rpm_pid.output",
			w + ".max": c + ".rpm_pid.max_out", w + ".temp": c + ".raw_data.temp"})
	k.update(REF)
	return k


def t8_keys(ms):
	"""keys() plus what T8 needs to say what the operator did (switches, keys, dial) and the live wheel gains."""
	k = keys(ms)
	c = "chassis_wheel[%d].rpm_pid" % fw.wheel_index(ms)["FR"]
	k.update({"rsw": "g_remote_cmd.right_switch", "lsw": "g_remote_cmd.left_switch", "mode": "control_mode",
		"keys": "g_remote_cmd.keyboard_keys", "dial": "g_remote_cmd.side_dial", "wheel_kp": c + ".kp",
		"wheel_ki": c + ".ki"})
	return k


# ---------------------------------------------------------------------------
# rates
# ---------------------------------------------------------------------------
class Geometry:
	"""The build's numbers that turn act_yaw and wheel rpm into chassis rad/s."""

	def __init__(self, ms):
		self.factor, self.factor_note = chassis.yaw_factor(ms)
		m = chassis.mults_or_default(ms)
		self.signs = {w: _sgn(m[w]["YAW"]) for w in fw.WHEELS}
		self.gb, self.circ_m, self.r_m = chassis.gearbox(ms), chassis.wheel_circ_m(ms), chassis.yaw_radius_m(ms)

	def cmd(self, act_yaw):
		"""act_yaw -> commanded chassis rad/s."""
		return None if act_yaw is None or self.factor is None else act_yaw * self.factor

	def wheel(self, rpms):
		"""{wheel: rpm} -> chassis rad/s from the wheels (mean over the wheels with a YAW_MULT), or None."""
		if not self.r_m:
			return None
		vs = [rpm * self.signs[w] / self.gb / 60.0 * self.circ_m / self.r_m for w, rpm in rpms.items()
			if rpm is not None and self.signs.get(w)]
		return sum(vs) / len(vs) if vs else None


def _sgn(v):
	return 0 if not v else (1 if v > 0 else -1)


def revs(rads):
	return None if rads is None else abs(rads) / (2 * math.pi)


# ---------------------------------------------------------------------------
# power estimate
# ---------------------------------------------------------------------------
def amps(output):
	"""Wheel output counts -> amps (+/-16384 = +/-20 A, thresholds.AMPS_PER_COUNT; B8 is still open)."""
	return None if output is None else output * th.AMPS_PER_COUNT


def wheel_power(output, rpm, kt=th.KT_ROTOR, k_cu=th.K_CU):
	"""One wheel, W: max(0, KT_ROTOR x I x w_r) + K_CU x I^2, I = the COMMANDED current, w_r = rotor rad/s. Braking
	(I against w) adds no mechanical power, only the copper loss."""
	if output is None or rpm is None:
		return None
	i = amps(output)
	w = rpm * 2.0 * math.pi / 60.0
	return max(0.0, kt * i * w) + k_cu * i * i


def p_est(outputs, rpms, p0=th.P0):
	"""Estimated chassis power, W: the wheels' wheel_power() + one P0 per wheel. None if a reading is missing."""
	ps = [wheel_power(o, r) for o, r in zip(outputs, rpms)]
	if not ps or any(p is None for p in ps):
		return None
	return sum(ps) + len(ps) * p0


def derive(v, geo):
	"""One sample -> {"cmd", "gyro", "wheel"} rad/s, "p_est" W, "heading" rad, "cap" (None where not read)."""
	rpms = {w: v.get(w + ".rpm") for w in fw.WHEELS}
	return {"cmd": geo.cmd(v.get("act_yaw")), "gyro": v.get("dbg.omega_c_filt"), "wheel": geo.wheel(rpms),
		"p_est": p_est([v.get(w + ".out") for w in fw.WHEELS], [rpms[w] for w in fw.WHEELS]),
		"heading": v.get("dbg.heading_err"), "cap": v.get("cap")}


def fit_p0(pairs, n_wheels=4, p0=th.P0):
	"""pairs: [(watt meter W, P_est W)]. The per-wheel P0 that fits the meter best: meter = sum P_i + n x P0 has one
	free parameter, so least squares gives n x P0 = mean(meter - sum P_i). -> W per wheel, or None."""
	pts = [(m, p - n_wheels * p0) for m, p in pairs if m is not None and p is not None]
	if not pts:
		return None
	return sum(m - w for m, w in pts) / len(pts) / n_wheels


# ---------------------------------------------------------------------------
# windows and numbers
# ---------------------------------------------------------------------------
def steady_window(rows, cap, frac=th.T8_STEADY_FRAC, need_s=th.T8_STEADY_S, gap_s=th.T8_STEADY_GAP_S):
	"""T8 b's steady window: the last need_s seconds of the LAST run of samples with |act_yaw| within frac x cap of the
	cap that lasts at least need_s (a sample that is off, unread, or more than gap_s after the previous one ends a run).
	-> ((t0, t1) or None, the longest run in s)."""
	if not cap or cap <= 0:
		return None, 0.0
	tol = frac * cap
	runs, start, last = [], None, None
	for t, v in rows:
		a = v.get("act_yaw")
		ok = a is not None and abs(abs(a) - cap) <= tol
		if ok and start is not None and t - last <= gap_s:
			last = t
			continue
		if start is not None:
			runs.append((start, last))
		start, last = (t, t) if ok else (None, None)
	if start is not None:
		runs.append((start, last))
	longest = max([b - a for a, b in runs] or [0.0])
	for a, b in reversed(runs):
		if b - a >= need_s - 1e-9:
			return (b - need_s, b), longest
	return None, longest


def _r(v, nd=3):
	return None if v is None else round(v, nd) + 0.0  # + 0.0: no "-0"


def numbers(rows, geo, sat_margin=th.TUNE_SAT_MARGIN, max_out_default=None):
	"""The rates, power, heading and per-wheel numbers over rows (a steady window, or the Tune tab's last 3 s).
	-> (measured dict, [per-wheel dict])."""
	d = [derive(v, geo) for _, v in rows]
	col = lambda k: [x[k] for x in d if x[k] is not None]
	cmd, gyro, wheel = an.mean(col("cmd")), an.mean(col("gyro")), an.mean(col("wheel"))
	act = an.mean([v["act_yaw"] for _, v in rows if v.get("act_yaw") is not None])
	head = col("heading")
	pe = col("p_est")
	m = {"n": len(rows), "act_yaw_mean": _r(act, 4), "cmd_rads": _r(cmd), "cmd_revs": _r(revs(cmd)),
		"gyro_rads": _r(gyro), "gyro_revs": _r(revs(gyro)), "wheel_rads": _r(wheel), "wheel_revs": _r(revs(wheel)),
		"ratio": _r(wheel / cmd if cmd and wheel is not None and abs(cmd) > 1e-6 else None),
		"p_est_w": _r(an.mean(pe), 1), "p_est_max_w": _r(max(pe) if pe else None, 1),
		"heading_mean": _r(an.mean(head)), "heading_pp": _r(an.p2p(head))}
	wheels = []
	for w in fw.WHEELS:
		tg = [v[w + ".err"] + v[w + ".rpm"] for _, v in rows if v.get(w + ".err") is not None and v.get(w + ".rpm")
			is not None]
		rpm = [v[w + ".rpm"] for _, v in rows if v.get(w + ".rpm") is not None]
		outs = [(v[w + ".out"], v.get(w + ".max") or max_out_default) for _, v in rows if v.get(w + ".out") is not None]
		temp = [v[w + ".temp"] for _, v in rows if v.get(w + ".temp") is not None]
		t_, r_ = an.mean(tg), an.mean(rpm)
		o_ = an.mean([o for o, _ in outs])
		sat = [abs(o) >= abs(mo) - sat_margin for o, mo in outs if mo]
		wheels.append({"wheel": w, "target": _r(t_, 0), "rpm": _r(r_, 0),
			"droop_pct": _r((t_ - r_) / t_ * 100 if t_ is not None and r_ is not None and abs(t_) > 50 else None, 1),
			"out": _r(o_, 0), "amps": _r(amps(o_), 2),
			"maxout_pct": _r(100.0 * sum(sat) / len(sat) if sat else None, 1),
			"max_out": _r(an.mean([mo for _, mo in outs if mo]), 0), "temp": max(temp) if temp else None})
	dr = [x["droop_pct"] for x in wheels if x["droop_pct"] is not None]
	m["droop_pct_mean"] = _r(an.mean(dr), 1)
	sats = [x["maxout_pct"] for x in wheels if x["maxout_pct"] is not None]
	m["maxout_pct_max"] = max(sats) if sats else None
	temps = [x["temp"] for x in wheels if x["temp"] is not None]
	m["temp_max"] = max(temps) if temps else None
	return m, wheels


def _advanced(rows, key):
	"""True if the frame counter `key` went up over rows (the referee link is delivering that frame)."""
	xs = [v[key] for _, v in rows if v.get(key) is not None]
	return len(xs) > 1 and xs[-1] != xs[0]


def referee(rows):
	"""Referee power numbers over rows: buffer_energy min (0x0202 live) and chassis_power_limit (0x0201 live)."""
	out = {"ref_power_live": _advanced(rows, "ref.txno"), "ref_robot_live": _advanced(rows, "ref.robot_txno")}
	buf = [v["ref.buffer"] for _, v in rows if v.get("ref.buffer") is not None]
	lim = [v["ref.limit"] for _, v in rows if v.get("ref.limit")]
	out["buffer_min_j"] = min(buf) if out["ref_power_live"] and buf else None
	out["p_lim_w"] = an.median(lim) if out["ref_robot_live"] and lim else None
	return out


def cap_read(rows):
	"""The median g_spin_rate_max over rows, or None (a build without S1 has no such variable)."""
	return an.median([v["cap"] for _, v in rows if v.get("cap") is not None])


# ---------------------------------------------------------------------------
# T8 steps
# ---------------------------------------------------------------------------
def analyse_step(rows, cap, geo, max_out_default=None):
	"""T8 b at one cap. -> (codes, measured, wheels); codes is None when there is no steady window (measured then says
	how close it got). Codes: current_limited (a wheel at max_out > T8_MAXOUT_PCT % of the window), droop (wheel /
	commanded < T8_RATIO_LOW), heading (heading error p-p > T8_HEADING_PP_RAD or |mean| > T8_HEADING_MEAN_RAD)."""
	win, longest = steady_window(rows, cap)
	acts = [abs(v["act_yaw"]) for _, v in rows if v.get("act_yaw") is not None]
	if win is None:
		return None, {"cap": _r(cap, 4), "longest_s": round(longest, 2), "act_yaw_abs_median": _r(an.median(acts), 4),
			"act_yaw_abs_max": _r(max(acts) if acts else None, 4)}, []
	sel = [(t, v) for t, v in rows if win[0] <= t <= win[1]]
	m, wheels = numbers(sel, geo, max_out_default=max_out_default)
	m.update(referee(sel))
	m.update({"cap": _r(cap, 4), "window_s": round(win[1] - win[0], 2), "longest_s": round(longest, 2)})
	m["maxout_wheels"] = ",".join(x["wheel"] for x in wheels if (x["maxout_pct"] or 0) > th.T8_MAXOUT_PCT) or "-"
	codes = []
	if (m["maxout_pct_max"] or 0) > th.T8_MAXOUT_PCT:
		codes.append("current_limited")
	if m["ratio"] is not None and m["ratio"] < th.T8_RATIO_LOW:
		codes.append("droop")
	if (m["heading_pp"] or 0) > th.T8_HEADING_PP_RAD or abs(m["heading_mean"] or 0) > th.T8_HEADING_MEAN_RAD:
		codes.append("heading")
	return codes, m, wheels


def _frac(flags):
	return sum(flags) / len(flags) if flags else None


def analyse_idle(rows, geo, max_out_default=None):
	"""T8 a: chassis on, no spin, not turning. -> (code, measured, wheels). Codes: idle, spinning (spin_dbg.spin_active),
	moving (|act_yaw| > T8_SPIN_ON: chassis follow is still turning it), chassis_off (right switch not DOWN)."""
	m, wheels = numbers(rows, geo, max_out_default=max_out_default)
	m.update(referee(rows))
	active = [bool(v["dbg.spin_active"]) for _, v in rows if v.get("dbg.spin_active") is not None]
	moving = [abs(v["act_yaw"]) > th.T8_SPIN_ON for _, v in rows if v.get("act_yaw") is not None]
	rsw = [v["rsw"] for _, v in rows if v.get("rsw") is not None]
	m["spinning_frac"], m["moving_frac"] = _r(_frac(active), 2), _r(_frac(moving), 2)
	m["rsw_down"] = bool(rsw) and an.median(rsw) == 2
	if (m["spinning_frac"] or 0) > 0.1:
		return "spinning", m, wheels
	if rsw and not m["rsw_down"]:
		return "chassis_off", m, wheels
	if (m["moving_frac"] or 0) > 0.1:
		return "moving", m, wheels
	return "idle", m, wheels


def spin_start(rows, on=th.T8_SPIN_ON):
	"""Index of the sample where the spin starts: spin_dbg.spin_active going 0 -> 1 (chassis follow may still be
	turning the chassis before it), or on a build without it the first |act_yaw| > on after a sample at rest.
	-> index, -1 if the capture starts spinning, None if it never spins."""
	if any(v.get("dbg.spin_active") is not None for _, v in rows):
		prev = None
		for i, (_, v) in enumerate(rows):
			a = v.get("dbg.spin_active")
			if a is None:
				continue
			if a and prev is None:
				return -1
			if a and prev == 0:
				return i
			prev = 1 if a else 0
		return None
	rest = False
	for i, (_, v) in enumerate(rows):
		a = v.get("act_yaw")
		if a is None:
			continue
		if abs(a) <= on:
			rest = True
		elif rest:
			return i
		else:
			return -1
	return None


def analyse_spinup(rows, cap, geo, p_lim_default=th.T8_P_LIMIT, frac=th.T8_SPINUP_FRAC):
	"""T8 c: from rest straight to the cap. -> (code, measured). Times from the first sample with |act_yaw| > T8_SPIN_ON
	to |act_yaw| >= frac x cap (the ramp), and to the wheel / gyro rates >= frac x cap x the rad/s factor. Peak P_est
	and E_over = integral of max(0, P_est - P_lim) dt from the start until the spin is stopped (the last sample still
	at the cap). P_lim: 0x0201 chassis_power_limit when the referee link delivers it, else p_lim_default.
	Codes: measured, short (held < T8_SPINUP_HOLD_S at the cap), never_95 (the wheels never got to frac), no_spin,
	not_from_rest."""
	i0 = spin_start(rows)
	acts = [abs(v["act_yaw"]) for _, v in rows if v.get("act_yaw") is not None]
	m = {"cap": cap}
	if i0 is None:
		return "no_spin", m
	if i0 < 0:
		return "not_from_rest", m
	if cap is None:
		cap = max(acts) if acts else None
	m["cap"] = _r(cap, 4)
	t0 = rows[i0][0]
	after = rows[i0:]
	target = geo.cmd(cap) if cap else None
	first = lambda f: next((t - t0 for t, v in after if f(v)), None)
	d = {id(v): derive(v, geo) for _, v in after}
	t_cmd = first(lambda v: v.get("act_yaw") is not None and abs(v["act_yaw"]) >= frac * cap)
	t_wheel = first(lambda v: target and d[id(v)]["wheel"] is not None and abs(d[id(v)]["wheel"]) >= frac * abs(target))
	t_gyro = first(lambda v: target and d[id(v)]["gyro"] is not None and abs(d[id(v)]["gyro"]) >= frac * abs(target))
	at_cap = [t for t, v in after if v.get("act_yaw") is not None and abs(v["act_yaw"]) >= (1 - th.T8_STEADY_FRAC) * cap]
	t_end = at_cap[-1] if at_cap else after[-1][0]
	span = [(t, v) for t, v in after if t <= t_end]
	ref = referee(rows)
	p_lim = ref["p_lim_w"] or p_lim_default
	pe = [(t, d[id(v)]["p_est"]) for t, v in span if d[id(v)]["p_est"] is not None]
	e_over = sum(max(0.0, p - p_lim) * (pe[i + 1][0] - t) for i, (t, p) in enumerate(pe[:-1]))
	held = (t_end - t0 - t_cmd) if t_cmd is not None else None
	wh = [abs(d[id(v)]["wheel"]) for _, v in span if d[id(v)]["wheel"] is not None]
	m.update({"act_yaw_at_start": _r(rows[i0][1].get("act_yaw"), 3), "t95_cmd_s": _r(t_cmd, 2),
		"t95_wheel_s": _r(t_wheel, 2), "t95_gyro_s": _r(t_gyro, 2),
		"target_rads": _r(target), "wheel_peak_frac": _r(max(wh) / abs(target) if wh and target else None),
		"p_est_peak_w": _r(max(p for _, p in pe) if pe else None, 1), "p_lim_w": p_lim,
		"p_lim_source": "0x0201 chassis_power_limit" if ref["p_lim_w"] else "thresholds.T8_P_LIMIT (no 0x0201)",
		"e_over_j": _r(e_over, 1), "held_s": _r(held, 2), "buffer_min_j": ref["buffer_min_j"],
		"ref_power_live": ref["ref_power_live"], "ref_robot_live": ref["ref_robot_live"]})
	if t_cmd is None or held < th.T8_SPINUP_HOLD_S:
		return "short", m
	if t_wheel is None:
		return "never_95", m
	return "measured", m


# ---------------------------------------------------------------------------
# across the steps
# ---------------------------------------------------------------------------
def suggest_cap(steps, budget=th.T8_P_BUDGET):
	"""steps: [(cap, P_est W)] -> the highest cap with P_est <= budget, or None. An ESTIMATE (see p_est)."""
	ok = [c for c, p in steps if c is not None and p is not None and p <= budget]
	return max(ok) if ok else None


def yaw_rel_sign(steps, min_rads=th.T8_GYRO_MIN_RADS):
	"""steps: [(act_yaw mean, omega_c_filt mean rad/s)] -> ("flip" | "ok" | "unknown", steps opposite, steps used).

	omega_c_filt is CCW-positive and so is act_yaw (cmd.rate already carries SPIN_DIRECTION: rate x SPIN_DIRECTION in
	spin_command()), so with the right YAW_REL_SIGN they have the same sign. Opposite on every step = flip
	YAW_REL_SIGN. Steps with |omega_c_filt| < min_rads say nothing and are left out."""
	used = [(a, g) for a, g in steps if a and g is not None and abs(g) >= min_rads]
	if not used:
		return "unknown", 0, 0
	opp = sum(1 for a, g in used if (a > 0) != (g > 0))
	return ("flip" if opp == len(used) else "ok"), opp, len(used)


def tune_numbers(rows, geo):
	"""The numbers under the Tune spin plot (rows = the last TUNE_SPIN_S): commanded / gyro / wheel rad/s,
	wheel / commanded, mean droop %, P_est, heading error mean and p-p."""
	m, _ = numbers(rows, geo)
	return m
