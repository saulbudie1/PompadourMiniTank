"""Numbers for the Tune plot and the six tests. Pure functions on rows = [(t, {key: value})].

The keyboard bit-order check (KEY_MAPS, key_bits_seen, key_verdict, key_order_verdict) is copied
from bench GUI v2 (bench/gui-v2-free, benchlib/analysis.py).
"""
import math

import thresholds as th


def col(rows, key):
	return [(t, v[key]) for t, v in rows if v.get(key) is not None]


def vals(series):
	return [v for _, v in series]


def mean(xs):
	return sum(xs) / len(xs) if xs else None


def median(xs):
	s = sorted(xs)
	n = len(s)
	if not n:
		return None
	return s[n // 2] if n % 2 else (s[n // 2 - 1] + s[n // 2]) / 2


def p2p(xs):
	return (max(xs) - min(xs)) if xs else None


def tail(series, seconds):
	if not series:
		return []
	t1 = series[-1][0]
	return [(t, v) for t, v in series if t >= t1 - seconds]


def sample_period(rows):
	if len(rows) < 2:
		return None
	dts = sorted(rows[i + 1][0] - rows[i][0] for i in range(len(rows) - 1))
	return dts[len(dts) // 2]


# ---------------------------------------------------------------------------
# Tune tab
# ---------------------------------------------------------------------------
def loop_metrics(target, actual, output, max_out, steady_s=th.TUNE_STEADY_S, sat_margin=th.TUNE_SAT_MARGIN):
	"""target/actual/output: [(t, v)] over the visible window (target may be None: actual is an error
	that should go to 0). -> {overshoot_pct, sse, ripple, sat_pct} (None where it can't be computed)."""
	out = {"overshoot_pct": None, "sse": None, "ripple": None, "sat_pct": None}
	if actual:
		a_tail = vals(tail(actual, steady_s))
		out["ripple"] = p2p(a_tail)
		if target:
			tm = dict(target)
			errs = [tm[t] - v for t, v in tail(actual, steady_s) if t in tm]
			out["sse"] = mean(errs)
			out["overshoot_pct"] = overshoot_pct(target, actual)
		else:
			out["sse"] = mean(a_tail)
	if output and max_out:
		o = vals(output)
		out["sat_pct"] = 100.0 * sum(1 for v in o if abs(v) >= abs(max_out) - sat_margin) / len(o)
	return out


def overshoot_pct(target, actual):
	"""Overshoot after the last step in target within the window, % of the step size."""
	if len(target) < 3:
		return None
	tv = vals(target)
	span = (max(tv) - min(tv)) or 0
	if span <= 0:
		return None
	i_step = None
	for i in range(1, len(target)):
		if abs(tv[i] - tv[i - 1]) > 0.2 * span:
			i_step = i
	if i_step is None:
		return None
	t_step, before, after = target[i_step][0], tv[i_step - 1], tv[-1]
	step = after - before
	if abs(step) < 1e-9:
		return None
	post = [v for t, v in actual if t >= t_step]
	if not post:
		return None
	peak = max(post) if step > 0 else min(post)
	return max(0.0, 100.0 * (peak - after) / step)


# ---------------------------------------------------------------------------
# T1
# ---------------------------------------------------------------------------
def stick_held(rows, axis, other, sign=1, on=th.T1_STICK_ON, off=th.T1_STICK_OFF_AXIS, hold=th.T1_STICK_HOLD_S):
	"""First stretch of >= hold s with sign*axis > on and |other| < off. -> (pass, measured) or None (waiting)."""
	start = None
	for t, v in rows:
		a, o = v.get(axis), v.get(other)
		if a is None or o is None:
			continue
		if sign * a > on and abs(o) < off:
			start = t if start is None else start
			if t - start >= hold:
				return True, {axis: a, other: o, "held_s": round(t - start, 2)}
		else:
			start = None
	return None


def stick_fail_hint(rows, axis, other, sign=1, on=th.T1_STICK_ON):
	"""When the wrong channel moves: the other axis held past 'on' for the hold time -> measured."""
	for alt, s in ((other, 1), (other, -1), (axis, -sign)):
		r = stick_held(rows, alt, axis if alt == other else other, s, on)
		if r:
			return {axis: r[1].get(axis), other: r[1].get(other)}
	return None


def yaw_centre(rows, tol=th.T1_YAW_CENTRE_RAD):
	adj = median(vals(col(rows, "adj")))
	raw = median(vals(col(rows, "raw")))
	if adj is None or raw is None:
		return None
	return ("pass" if abs(adj) < tol else "fail"), {"median_adj_rad": round(adj, 4), "median_raw": int(round(raw))}


def wheel_signs(rows, wheels=("FR", "FL", "BL", "BR"), moving=th.T1_WHEEL_RPM_MOVING):
	"""{wheel: '+', '-' or '0'} from the median rpm over the samples where any wheel moved."""
	moved = [(t, v) for t, v in rows if any(abs(v.get("%s.rpm" % w) or 0) >= moving for w in wheels)]
	out = {}
	for w in wheels:
		r = median(vals(col(moved, "%s.rpm" % w)))
		out[w] = "0" if r is None or abs(r) < moving else ("+" if r > 0 else "-")
	return out


# ---------------------------------------------------------------------------
# T2 speed check
# ---------------------------------------------------------------------------
def full_stick_window(rows, full=th.T2_STICK_FULL, hold=th.T2_HOLD_S, key_w=1):
	"""Last stretch where left_y > full (or W held) for >= hold s. -> (t0, t1) or None."""
	best, start, last_t = None, None, None
	for t, v in rows:
		on = (v.get("left_y") or 0) > full or (int(v.get("keys") or 0) & key_w and v.get("mode") == 1)
		if on:
			start = t if start is None else start
			last_t = t
		else:
			if start is not None and last_t - start >= hold:
				best = (start, last_t)
			start = None
	if start is not None and last_t - start >= hold:
		best = (start, last_t)
	return best


def t2_analyse(rows, max_out, ms_vals, wheels=("FR", "FL", "BL", "BR")):
	"""rows over the analysed second. ms_vals: {MAX_SPEED, CHASSIS_SPEED_BOOST, max_rpm (CHASSIS_MAX_RPM),
	gearbox, WHEEL_CIRC (cm), mults ({wheel: {VX, VY, YAW}}), bench_limits (bool)}. -> (code, measured,
	per-wheel table). Robot speed: v = v_wheel / |VY_MULT| averaged over the wheels with a non-zero VY_MULT
	(chassis.robot_speed), so it is right for omni (all four drive) and 45 deg mecanum (two drive)."""
	from . import chassis
	table, ratios, sats, rpms = [], [], [], {}
	for w in wheels:
		rpm, err, out = col(rows, w + ".rpm"), col(rows, w + ".err"), col(rows, w + ".out")
		if not rpm:
			continue
		em = dict(err)
		tgt = mean([em[t] + r for t, r in rpm if t in em])
		act = mean(vals(rpm))
		o = vals(out)
		mo = max_out(w) if callable(max_out) else max_out
		sat = 100.0 * sum(1 for v in o if mo and abs(v) >= abs(mo) - 1) / len(o) if o else None
		ratio = (act / tgt) if tgt and abs(tgt) > th.T2_TARGET_MIN_RPM else None
		table.append({"wheel": w, "target": tgt, "actual": act, "output": mean(o), "max_out": mo,
			"sat_pct": sat, "ratio": ratio})
		if ratio is not None:
			ratios.append(ratio)
			sats.append(sat or 0.0)
			rpms[w] = act
	g, circ = ms_vals.get("gearbox") or 19.2032, (ms_vals.get("WHEEL_CIRC") or 47.75) / 100.0
	m_ = ms_vals.get("mults") or chassis.mults_or_default(None)
	v_est = chassis.robot_speed(rpms, m_, g, circ)
	top = None
	if ms_vals.get("MAX_SPEED") is not None and ms_vals.get("max_rpm"):
		top = chassis.top_speed(ms_vals["MAX_SPEED"] + (ms_vals.get("CHASSIS_SPEED_BOOST") or 0), m_,
			ms_vals["max_rpm"], g, circ)
	ratio, sat = (min(ratios), max(sats)) if ratios else (None, None)
	m = {"ratio_min": ratio, "sat_pct_max": sat, "v_est_mps": v_est, "v_top_mps": top,
		"driving_wheels": len(ratios)}
	if ms_vals.get("bench_limits"):
		return "bench_limits", m, table
	if ratio is None:
		return "no_data", m, table
	return t2_verdict(ratio, sat), m, table


def t2_verdict(ratio, sat):
	if ratio >= th.T2_RATIO_OK and sat < th.T2_SAT_LOW_PCT:
		return "max_speed_limited"
	if sat >= th.T2_SAT_HIGH_PCT and ratio < th.T2_RATIO_LOW:
		return "current_limited"
	if sat < th.T2_SAT_HIGH_PCT and ratio < th.T2_RATIO_LOW:
		return "gain_soft"
	return "in_between"


# ---------------------------------------------------------------------------
# T3 kill switch
# ---------------------------------------------------------------------------
def kill_edge(rows, rsw="rsw"):
	"""Index of the first sample where the right switch reads UP (1) after reading something else."""
	prev = None
	for i, (t, v) in enumerate(rows):
		s = v.get(rsw)
		if s == 1 and prev is not None and prev != 1:
			return i
		if s is not None:
			prev = s
	return None


def kill_analyse(rows, outputs, i_edge, max_ms=th.T3_ZERO_MS):
	"""outputs: {motor name: key}. -> (status, measured). Each output's delay = time from the edge sample (the
	first one reading UP) to its first sample reading 0. Pass if every delay <= max_ms (2 control cycles of the
	5 ms tasks). The edge happened somewhere in the sample period before the edge sample, so a delay is only
	good to one sample period: with a period above max_ms, a one-sample delay can't be told apart ("warn")."""
	period = sample_period(rows)
	t_edge = rows[i_edge][0]
	per, worst, worst_motor, worst_n = {}, -1.0, None, 0
	for name, k in outputs.items():
		d, n = None, None
		for j in range(i_edge, len(rows)):
			v = rows[j][1].get(k)
			if v is not None and abs(v) < 0.5:
				d, n = (rows[j][0] - t_edge) * 1000.0, j - i_edge
				break
		per[name] = None if d is None else round(d, 1)
		dd = float("inf") if d is None else d
		if dd > worst:
			worst, worst_motor, worst_n = dd, name, n
	pms = None if period is None else period * 1000.0
	if worst <= max_ms:
		st = "pass"
	elif worst != float("inf") and worst_n is not None and worst_n <= 1 and pms and pms > max_ms:
		st = "warn"
	else:
		st = "fail"
	return st, {"motor": worst_motor if st != "pass" else "-", "delay_ms": "never" if worst == float("inf") else
		round(worst, 1), "period_ms": None if pms is None else round(pms, 1), "per_motor_ms": per,
		"limit_ms": max_ms}


# ---------------------------------------------------------------------------
# T4 referee + keyboard
# ---------------------------------------------------------------------------
def id_steady(rows, need=th.T4_ID_STEADY_S):
	start, cur = None, None
	for t, v in rows:
		i = v.get("robot_id")
		if i and i == cur:
			if t - start >= need:
				return True, i
		else:
			start, cur = (t, i) if i else (None, None)
	return False, cur


def counter_rate(rows, key):
	s = col(rows, key)
	if len(s) < 2 or s[-1][0] - s[0][0] <= 0:
		return None
	return (s[-1][1] - s[0][1]) / (s[-1][0] - s[0][0])


KEY_SEQUENCE_T4 = ["W", "S", "A", "D", "Shift", "Ctrl", "Q", "E"]
_REPO_ORDER = ["W", "S", "A", "D", "Shift", "Ctrl", "Q", "E", "R", "F", "G", "Z", "X", "C", "V", "B"]
_SHEET_ORDER = ["W", "S", "A", "D", "Q", "E", "Shift", "Ctrl", "R", "F", "G", "Z", "X", "C", "V", "B"]
KEY_MAPS = {
	"repo": {"label": "robot_config.h KEY_OFFSET_*", "bits": {k: b for b, k in enumerate(_REPO_ORDER)}},
	"datasheet": {"label": "DR16 receiver datasheet", "bits": {k: b for b, k in enumerate(_SHEET_ORDER)}},
}


def key_bits_seen(samples, t0, t1, frac=0.2):
	"""Bits of the key field that were high in at least frac of the samples in [t0, t1]: a key held for
	part of a window counts, a late release from the window before (a few samples) does not.
	samples: [(t, value)]. Returns a sorted list of bit numbers."""
	vals_ = [int(v) for t, v in samples if t0 <= t <= t1 and v is not None]
	if not vals_:
		return []
	need = max(1, frac * len(vals_))
	return [b for b in range(16) if sum(1 for v in vals_ if v >> b & 1) >= need]


def key_verdict(key, bits, maps=None):
	"""One T3 row: (verdict, [map names that match]). bits: the observed bits for that key."""
	maps = KEY_MAPS if maps is None else maps
	if len(bits) != 1:
		return ("ambiguous (no bit seen)" if not bits else "ambiguous (bits %s)" % ", ".join(map(str, bits))), []
	hit = [n for n, m in maps.items() if m["bits"].get(key) == bits[0]]
	if not hit:
		return "matches neither", []
	if len(hit) == len(maps):
		return "matches %s" % ("both" if len(maps) == 2 else "all"), hit
	return "matches " + " and ".join(hit), hit


def key_order_verdict(rows, maps=None):
	"""Overall line from [(key, bits)]: '<name> order correct' when every key the tables disagree on
	matched that one table (and nothing was ambiguous or matched none), else 'mixed: see table'."""
	maps = KEY_MAPS if maps is None else maps
	ok = {n: True for n in maps}
	decided = False
	for key, bits in rows:
		_, hit = key_verdict(key, bits, maps)
		if not hit:
			return "mixed: see table"
		if len(hit) < len(maps):
			decided = True
		for n in maps:
			ok[n] = ok[n] and n in hit
	good = [n for n in maps if ok[n]]
	if decided and len(good) == 1:
		return "%s order correct" % good[0]
	return "mixed: see table"


def key_windows(t_start, keys=KEY_SEQUENCE_T4, hold=th.T4_KEY_HOLD_S, gap=th.T4_KEY_GAP_S):
	"""[(key, t0, t1)] for the timed key sequence (each key: gap, then hold)."""
	out, t = [], t_start
	for k in keys:
		out.append((k, t + gap, t + gap + hold))
		t += gap + hold
	return out


def keys_analyse(rows, t_start):
	samples = col(rows, "keys")
	table = []
	for k, t0, t1 in key_windows(t_start):
		bits = key_bits_seen(samples, t0, t1, th.T4_KEY_FRAC)
		v, _ = key_verdict(k, bits)
		table.append({"key": k, "bits": bits, "repo": KEY_MAPS["repo"]["bits"][k],
			"datasheet": KEY_MAPS["datasheet"]["bits"][k], "verdict": v})
	overall = key_order_verdict([(r["key"], r["bits"]) for r in table])
	code = "repo" if overall.startswith("repo") else "datasheet" if overall.startswith("datasheet") else "mixed"
	return code, overall, table


# ---------------------------------------------------------------------------
# T5 launcher
# ---------------------------------------------------------------------------
def launcher_analyse(rows, target, margin, feeder_invert, jam_state=3, firing_state=5, dirs=(1, 1),
		feeder_max_out=None):
	"""rows with L.rpm, R.rpm (raw), state, feeder.rpm, feeder.err, feeder.out, feeder.max, firing. dirs =
	(LFRICTION_DIR, RFRICTION_DIR), 1/1 for a build without them (before PR #42). Every flywheel check uses the
	logical rpm = raw * DIR. feeder_max_out: FEEDER_MAX_CURRENT, used when feeder.max wasn't read.
	-> (code, measured). code: fsm_jam_loop (feeder_state entered FEEDER_JAM while launcher_ctrl_data.firing
	== 0: the PR #44 bug), feeder_stalled, feeder_chatter (feeder_analyse()), jam_loop, flywheel_off, pass."""
	ld, rd = dirs
	raw_l, raw_r = col(rows, "L.rpm"), col(rows, "R.rpm")
	l, r = [(t, v * ld) for t, v in raw_l], [(t, v * rd) for t, v in raw_r]
	m = {"target": target, "margin": margin, "dirs": "%s/%s" % (ld, rd)}
	at_speed = [(t, a, b) for (t, a), (_, b) in zip(l, r) if abs(abs(a) - target) < margin and abs(abs(b) - target) < margin]
	m["spinup_s"] = None
	if l and at_speed:
		t_spin = next((t for t, a in l if abs(a) > 0.1 * target), l[0][0])
		m["spinup_s"] = round(at_speed[0][0] - t_spin, 2)
	on = [(t, v) for t, v in rows if v.get("lsw") in (1, 3)]  # left switch UP or MID: launcher on
	if on:  # steady = the last second with the launcher on (not the spin-down after DOWN)
		raw_l, raw_r = col(on, "L.rpm"), col(on, "R.rpm")
		l, r = [(t, v * ld) for t, v in raw_l], [(t, v * rd) for t, v in raw_r]
	if l:
		lt, rt = vals(tail(l, th.T5_STEADY_S)), vals(tail(r, th.T5_STEADY_S))
		m.update({"l_rpm": round(mean(lt)), "r_rpm": round(mean(rt)), "l_ripple": p2p(lt), "r_ripple": p2p(rt),
			"l_raw": round(mean(vals(tail(raw_l, th.T5_STEADY_S)))), "r_raw": round(mean(vals(tail(raw_r, th.T5_STEADY_S))))})
	jams, prev, prev_fire, jam_times, idle_jams = 0, None, None, [], 0
	for t, v in rows:
		s_, fire = v.get("state"), v.get("firing")
		if s_ is None:
			continue
		if s_ == jam_state and prev != jam_state:
			jams += 1
			jam_times.append(t)
			if fire == 0 and prev_fire in (0, None):
				idle_jams += 1
		prev, prev_fire = s_, fire
	worst = 0
	for i, t in enumerate(jam_times):
		worst = max(worst, sum(1 for u in jam_times[i:] if u - t <= th.T5_JAM_WINDOW_S))
	m["jams"] = jams
	m["jams_in_10s"] = worst
	m["jams_not_firing"] = idle_jams
	fire_rpm = [v["feeder.rpm"] for t, v in rows if v.get("state") == firing_state and v.get("feeder.rpm") is not None]
	m["feeder_rpm_firing"] = median(fire_rpm)
	m.update(feeder_analyse(rows, feeder_max_out, firing_state))  # feeder_sign only from a steady segment
	m["FEEDER_INVERT"] = feeder_invert
	if idle_jams:
		return "fsm_jam_loop", m
	if m["feeder_stalled"]:
		return "feeder_stalled", m
	if m["feeder_chatter"]:
		return "feeder_chatter", m
	if worst > th.T5_JAM_MAX:
		return "jam_loop", m
	if not l or "l_rpm" not in m or abs(abs(m["l_rpm"]) - target) > margin or abs(abs(m["r_rpm"]) - target) > margin:
		return "flywheel_off", m
	return "pass", m


def _firing_samples(rows, firing_state=5):
	"""[(t, rpm, target, output, max_out)] for the FIRING samples that read the feeder. target = error[0] + rpm:
	speed_pid() (motor_control.c) stores error = setpoint - measurement, so this is the FIRING setpoint."""
	out = []
	for t, v in rows:
		if v.get("state") != firing_state:
			continue
		rpm, err, o = v.get("feeder.rpm"), v.get("feeder.err"), v.get("feeder.out")
		if rpm is None or err is None or o is None:
			continue
		out.append((t, rpm, err + rpm, o, v.get("feeder.max")))
	return out


def firing_runs(fs, ok, gap=th.T5_FEEDER_GAP_S):
	"""Runs of consecutive FIRING samples (from _firing_samples) where ok(sample). -> [(seconds, [samples])].
	Only FIRING samples count: a JAM / SPINUP in between pauses the clock (a gap counts at most `gap`), a FIRING
	sample that fails ok() ends the run."""
	out, cur, dur = [], [], 0.0
	for s_ in fs:
		if ok(s_):
			if cur:
				dur += min(s_[0] - cur[-1][0], gap)
			cur.append(s_)
		else:
			if cur:
				out.append((dur, cur))
			cur, dur = [], 0.0
	if cur:
		out.append((dur, cur))
	return out


def _flip_frac(run, window, gap=th.T5_FEEDER_GAP_S):
	"""Highest fraction of consecutive sample pairs whose output changes sign, over any stretch of >= window s
	(run clock, as firing_runs) of one run. None if the run is shorter than window."""
	clock, flips = [0.0], [0]
	for a, b in zip(run, run[1:]):
		clock.append(clock[-1] + min(b[0] - a[0], gap))
		flips.append(flips[-1] + (1 if a[3] * b[3] < 0 else 0))
	best, i = None, 0
	for j in range(1, len(run)):
		if clock[j] < window:
			continue
		while clock[j] - clock[i + 1] >= window:
			i += 1
		f = (flips[j] - flips[i]) / float(j - i)
		best = f if best is None else max(best, f)
	return best


def feeder_analyse(rows, max_out=None, firing_state=5, small=th.T5_FEEDER_SMALL_FRAC, full=th.T5_FEEDER_FULL_FRAC,
		stall_s=th.T5_STALL_S, chatter_s=th.T5_CHATTER_S, flip_min=th.T5_CHATTER_FLIP_FRAC,
		chatter_small=th.T5_CHATTER_RPM_FRAC, steady=th.T5_FEEDER_STEADY_FRAC, steady_s=th.T5_FEEDER_STEADY_S):
	"""The feeder while FIRING (rows with state, feeder.rpm, feeder.err, feeder.out, feeder.max). max_out:
	FEEDER_MAX_CURRENT, used when feeder.max wasn't read. Three checks, on FIRING samples only (firing_runs()):
	  stalled  |rpm| < small x |target| with |output| >= full x max_out pushing the target's way, for > stall_s
	  chatter  over >= chatter_s with |rpm| < chatter_small x |target| throughout, the output changes sign between
	           at least flip_min of the consecutive samples (speed_pid's D is per second: a big kd flips it every
	           cycle, and the motor shakes instead of turning)
	  steady   |rpm - target| < steady x |target| for >= steady_s; the direction (feeder_sign) comes only from these
	-> measured dict (feeder_*). No FIRING sample read -> every check False / None."""
	fs = _firing_samples(rows, firing_state)
	mo = median([abs(s_[4]) for s_ in fs if s_[4]] or ([abs(max_out)] if max_out else []))
	m = {"feeder_firing_n": len(fs), "feeder_target_rpm": round(median([s_[2] for s_ in fs])) if fs else None,
		"feeder_max_out": None if mo is None else round(mo), "feeder_stall_s": 0.0, "feeder_stalled": False,
		"feeder_flip_frac": None,
		"feeder_chatter": False, "feeder_steady_s": 0.0, "feeder_steady": False, "feeder_steady_rpm": None,
		"feeder_sign": None, "feeder_target_sign": None}
	if not fs:
		return m
	is_small = lambda s_: abs(s_[1]) < small * abs(s_[2])
	at_full = lambda s_: bool(mo) and abs(s_[3]) >= full * mo and s_[3] * s_[2] > 0
	runs = firing_runs(fs, lambda s_: is_small(s_) and at_full(s_))
	m["feeder_stall_s"] = round(max([d for d, _ in runs] or [0.0]), 3)
	m["feeder_stalled"] = m["feeder_stall_s"] > stall_s
	shaking = lambda s_: abs(s_[1]) < chatter_small * abs(s_[2])
	fl = [_flip_frac(r, chatter_s) for d, r in firing_runs(fs, shaking) if d >= chatter_s]
	fl = [f for f in fl if f is not None]
	m["feeder_flip_frac"] = round(max(fl), 2) if fl else None
	m["feeder_chatter"] = bool(fl) and max(fl) >= flip_min
	runs = firing_runs(fs, lambda s_: abs(s_[2]) > 0 and abs(s_[1] - s_[2]) < steady * abs(s_[2]))
	m["feeder_steady_s"] = round(max([d for d, _ in runs] or [0.0]), 3)
	good = [s_ for d, r in runs if d >= steady_s for s_ in r]
	if good:
		rpm, tgt = median([s_[1] for s_ in good]), median([s_[2] for s_ in good])
		m.update({"feeder_steady": True, "feeder_steady_rpm": round(rpm), "feeder_sign": "+" if rpm > 0 else "-",
			"feeder_target_sign": "+" if tgt > 0 else "-"})
	return m


def state_strip(rows, key="state"):
	"""[(t0, t1, state)] runs of the feeder state."""
	out = []
	for t, v in rows:
		s = v.get(key)
		if s is None:
			continue
		if out and out[-1][2] == s:
			out[-1][1] = t
		else:
			out.append([t, t, s])
	return [tuple(r) for r in out]


# ---------------------------------------------------------------------------
# T6 pitch hold
# ---------------------------------------------------------------------------
def pitch_hold(rows, mean_tol=th.T6_MEAN_ERR_RAD, pp_tol=th.T6_PP_RAD):
	"""rows with pit, target. Error = target - pit. imu_heading.pit is nose-up positive (PR #40's
	comment), so a positive mean error = the barrel sits below its target = sag; negative = "high".
	-> (code, measured)."""
	err = [v["target"] - v["pit"] for t, v in rows if v.get("target") is not None and v.get("pit") is not None]
	if not err:
		return None
	me, pp = mean(err), p2p(err)
	m = {"mean_err": round(me, 4), "pp": round(pp, 4), "mean_pit": round(mean(vals(col(rows, "pit"))), 3),
		"target": round(mean(vals(col(rows, "target"))), 3)}
	if abs(me) >= mean_tol:
		return ("sag" if me > 0 else "high"), m
	if pp >= pp_tol:
		return "ripple", m
	return "pass", m


# ---------------------------------------------------------------------------
# T6 a: pitch limits, sticks untouched
# ---------------------------------------------------------------------------
def point(rows, keys=("pit", "enc"), seconds=th.T6_LIMIT_POINT_S):
	"""Medians of keys over the last `seconds` of rows. -> {key: median} (None where not read)."""
	return {k: median(vals(tail(col(rows, k), seconds))) for k in keys}


def wrap_pi(x):
	"""x into [-pi, pi). adj_ang wraps at +/-pi (angle_offset(), can_msg_processor.c), so a difference of two
	adj_ang readings goes through this: a move across the wrap is the short way round, not ~2 pi."""
	return x - 2.0 * math.pi * math.floor((x + math.pi) / (2.0 * math.pi))


def drive_ratio(bottom, top, tol=th.T6_DIRECT_DRIVE_TOL):
	"""r = wrap_pi(enc_top - enc_bottom) / (imu_top - imu_bottom) from the two stops: encoder rad per IMU rad.
	The PITCH_ENC_LIMITS clamp assumes the barrel turns 1:1 with the GM6020, so |r| must be about 1.
	-> (r or None, ok, note). Information only, no gate."""
	d_imu = top["pit"] - bottom["pit"]
	if abs(d_imu) < 1e-6:
		return None, False, "r = n/a: both stops read the same imu_heading.pit, redo step a"
	r = wrap_pi(top["enc"] - bottom["enc"]) / d_imu
	if abs(abs(r) - 1.0) <= tol:
		return r, True, "r = %.3f: direct drive OK" % r
	return r, False, "r = %.3f: not 1:1 - don't enable PITCH_ENC_LIMITS until the ratio is in the clamp" % r


def pitch_limits(bottom, top, up, flashed, margin=th.T6_LIMIT_MARGIN_RAD, tol=th.T6_LIMIT_TOL_RAD,
		sign_min=th.T6_SIGN_MIN_RAD):
	"""bottom/top/up: {"pit": imu_heading.pit, "enc": pitch_motor.angle_data.adj_ang} with the barrel on the
	armour, at the top stop, and tilted up a little from the bottom. flashed: {PITCH_MIN_ANG, PITCH_MAX_ANG,
	PITCH_ENC_MIN, PITCH_ENC_MAX, PITCH_ENC_SIGN, IMU_PITCH_INVERT, PITCH_ENC_LIMITS (bool)} from the build.
	-> (code, measured, suggested {name: value}). code: imu_inverted (muzzle-up made imu_heading.pit fall),
	measured (a suggestion differs from the build by more than tol: the stops are soft, ~0.05 rad from one press to
	the next, so this is a reading with paste-ready lines, not a failure), pass, no_move (the small move didn't
	register). PITCH_ENC_MIN/MAX are raw adj_ang (rad) whatever PITCH_ENC_SIGN is: the stops moved 0.05 inward.
	measured also has enc_ratio / direct_drive / ratio_note (drive_ratio()), which never change the code."""
	d_imu = up["pit"] - bottom["pit"]
	d_enc = wrap_pi(up["enc"] - bottom["enc"])
	m = {"imu_bottom": round(bottom["pit"], 4), "imu_top": round(top["pit"], 4), "imu_up": round(up["pit"], 4),
		"enc_bottom": round(bottom["enc"], 4), "enc_top": round(top["enc"], 4), "enc_up": round(up["enc"], 4),
		"d_imu_small": round(d_imu, 4), "d_enc_small": round(d_enc, 4)}
	r, m["direct_drive"], m["ratio_note"] = drive_ratio(bottom, top)
	m["enc_ratio"] = None if r is None else round(r, 3)
	if abs(d_imu) < sign_min or abs(d_enc) < sign_min:
		return "no_move", m, {}
	inv_now = flashed.get("IMU_PITCH_INVERT") or 1
	s_imu = 1 if d_imu > 0 else -1
	imu_b, imu_t = s_imu * bottom["pit"], s_imu * top["pit"]  # what the build will read after a flip
	enc_sign = 1 if d_enc > 0 else -1
	lo, hi = sorted((bottom["enc"], top["enc"]))
	sug = {"PITCH_MIN_ANG": round(imu_b + margin, 3), "PITCH_MAX_ANG": round(imu_t - margin, 3),
		"PITCH_ENC_MIN": round(lo + margin, 3), "PITCH_ENC_MAX": round(hi - margin, 3), "PITCH_ENC_SIGN": enc_sign}
	m["enc_wraps"] = abs(top["enc"] - bottom["enc"]) > math.pi
	if s_imu < 0:
		sug["IMU_PITCH_INVERT"] = -int(inv_now)
		return "imu_inverted", m, sug
	same = bool(flashed.get("PITCH_ENC_LIMITS")) and flashed.get("PITCH_ENC_SIGN") == enc_sign and all(
		flashed.get(k) is not None and abs(flashed[k] - v) <= tol for k, v in sug.items() if k != "PITCH_ENC_SIGN")
	return ("pass" if same else "measured"), m, sug


def stick_drift(rows, deadband, keys=("left_x", "left_y", "right_x", "right_y"), drift=th.T6_STICK_DRIFT):
	"""Means of the untouched sticks. deadband: REMOTE_DEADBAND (DBUS counts) or None if the build has none.
	-> (code, measured) or None (nothing read). code: pass, over_deadband, drift (no deadband in the build and
	some |mean| >= drift)."""
	means = {k: mean(vals(col(rows, k))) for k in keys}
	got = {k: v for k, v in means.items() if v is not None}
	if not got:
		return None
	m = {k: (None if v is None else round(v, 2)) for k, v in means.items()}
	m["deadband"] = deadband
	worst_k = max(got, key=lambda k: abs(got[k]))
	m["worst"] = "%s %+.2f" % (worst_k, got[worst_k])
	if deadband is not None:
		return ("pass" if all(abs(v) <= deadband for v in got.values()) else "over_deadband"), m
	return ("drift" if abs(got[worst_k]) >= drift else "pass"), m


# ---------------------------------------------------------------------------
# referee strip (header, T4 b)
# ---------------------------------------------------------------------------
def increments(series):
	"""Times at which a counter went up. series [(t, v)]."""
	out, prev = [], None
	for t, v in series:
		if prev is not None and v is not None and v > prev:
			out.append(t)
		if v is not None:
			prev = v
	return out


def ref_link(rows, silent_ms=2000, stuck_ms=500, window=th.REF_WINDOW_S):
	"""rows [(t, {rx, resets, txno, robot_txno, robot_id, buffer, limit})] (keys may be missing on old builds).
	Rates over the last `window` s and a one-line diagnosis from the firmware's own timeouts (ref_link.c): a
	silent line is reset every REF_SILENT_MS (plus up to 1 s, the task wakes at least every 1000 ms), a line
	with bytes but no frames every REF_STUCK_MS. -> {code, text, rx_bps, resets, resets_per_min, reset_every_s,
	txno_hz, robot_hz, robot_id, buffer, limit}. code: old_build, waiting, no_bytes, no_frames, ok, rate."""
	rows = tail(rows, window) if rows else []
	out = {"rx_bps": counter_rate(rows, "rx"), "txno_hz": counter_rate(rows, "txno"),
		"robot_hz": counter_rate(rows, "robot_txno"), "resets": None, "resets_per_min": None, "reset_every_s": None}
	last = rows[-1][1] if rows else {}
	for k in ("robot_id", "buffer", "limit"):
		out[k] = last.get(k)
	recent = False
	rs = col(rows, "resets")
	if rs:
		out["resets"] = rs[-1][1]
		inc = increments(rs)
		span = rs[-1][0] - rs[0][0]
		out["resets_per_min"] = round(60.0 * len(inc) / span, 1) if span > 0 else None
		if len(inc) >= 2:
			out["reset_every_s"] = round((inc[-1] - inc[0]) / (len(inc) - 1), 2)
		recent = bool(inc) and rs[-1][0] - inc[-1] <= th.REF_RESET_RECENT_S
	if not col(rows, "rx"):
		out["code"] = "old_build" if rows else "waiting"
		out["text"] = "no g_ref_rx_bytes in this build (needs the ref_link build)" if rows else "measuring..."
		return out
	if rows[-1][0] - rows[0][0] < min(window, 2.5):
		out["code"], out["text"] = "waiting", "measuring..."
		return out
	rx = out["rx_bps"] or 0.0
	every = out["reset_every_s"]
	silent_s = silent_ms / 1000.0
	if rx < th.REF_RX_FLAT_BPS:
		out["code"] = "no_bytes"
		out["text"] = "no bytes: wiring / TX-RX crossed / PM02 power" + (
			" (link resets every %.1f s, REF_SILENT_MS %d)" % (every, silent_ms) if every else
			" (rx flat%s)" % (", link resetting" if recent else ""))
		return out
	if recent and (every is None or every < th.REF_SILENT_FRAC * silent_s):
		out["code"] = "no_frames"
		out["text"] = "bytes but no valid frames: baud or lead (link resets every %s s, REF_STUCK_MS %d)" % (
			"%.2f" % every if every else "?", stuck_ms)
		return out
	hz = out["txno_hz"]
	if hz is not None and th.T4_POWER_RATE_MIN <= hz <= th.T4_POWER_RATE_MAX:
		out["code"], out["text"] = "ok", "link OK"
		return out
	out["code"] = "rate"
	out["text"] = "bytes arrive, but 0x0202 at %s /s (expected %s-%s)" % ("-" if hz is None else "%.1f" % hz,
		th.T4_POWER_RATE_MIN, th.T4_POWER_RATE_MAX)
	return out


def ref_strip_text(r):
	f = lambda v, fmt: "-" if v is None else fmt % v
	parts = ["rx %s B/s" % f(r.get("rx_bps"), "%.0f"),
		"link resets %s (%s/min)" % (f(r.get("resets"), "%d"), f(r.get("resets_per_min"), "%.0f")),
		"0x0202 %s/s" % f(r.get("txno_hz"), "%.1f"), "0x0201 %s/s" % f(r.get("robot_hz"), "%.1f"),
		"robot_id %s" % f(r.get("robot_id"), "%s"), "buffer %s J" % f(r.get("buffer"), "%s")]
	if r.get("limit") is not None:
		parts.append("limit applied %s" % f(r.get("limit"), "%.3g"))
	return "referee: " + " | ".join(parts) + "  ->  " + r.get("text", "")
