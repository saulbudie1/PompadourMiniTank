"""Chassis-follow return events (T7 and the Tune tab's follow loop). Pure, no Tk.

e is the follow error the firmware feeds the PID: chassis_center_yaw() (control_input_task.c:236) does
    follow_ang = spin_wrap_pi(yaw_motor.angle_data.adj_ang - follow_face)
    speed_pid(0, -follow_ang, &yaw_pid_data)
so e = wrap_pi(adj_ang - follow_face) (follow_face is 0 unless SPIN_EXIT_NEAREST_FACE moved it).

An event starts when |e| > FOLLOW_START_RAD (you turned the gimbal away) and ends when |e| has stayed below
FOLLOW_END_RAD for FOLLOW_END_HOLD_S, or FOLLOW_TIMEOUT_S after it started. The return is timed from the
largest |e| of the event (the gimbal is still being turned until then), so "start |e|" is that peak.
"""
import math

import thresholds as th


def wrap_pi(a):
	"""spin_wrap_pi(): wrap to [-pi, pi]."""
	return (a + math.pi) % (2 * math.pi) - math.pi


def follow_error(adj_ang, follow_face=None):
	if adj_ang is None:
		return None
	return wrap_pi(adj_ang - (follow_face or 0.0))


class Detector:
	"""feed(t, e, act_yaw, out, max_out, gains) once per sample -> a finished event dict or None.

	factor: rad/s of chassis rotation per unit of act_yaw (chassis.yaw_factor), None if unknown."""

	def __init__(self, factor=None, start=th.FOLLOW_START_RAD, end=th.FOLLOW_END_RAD, mid=th.FOLLOW_MID_RAD,
			hold=th.FOLLOW_END_HOLD_S, timeout=th.FOLLOW_TIMEOUT_S):
		self.factor, self.start, self.end, self.mid, self.hold, self.timeout = factor, start, end, mid, hold, timeout
		self.ev = None
		self.last_sign = 1
		self.armed = True  # after a timeout, wait for |e| < start before the next event (same slow return)

	def reset(self):
		self.ev, self.armed = None, True

	def feed(self, t, e, act_yaw=None, out=None, max_out=None, gains=None):
		if e is None:
			return None
		ev = self.ev
		if ev is None:
			if not self.armed:  # re-armed once back under the start level, or turned past zero the other way
				self.armed = abs(e) < self.start or e * self.last_sign < 0
				if not self.armed:
					return None
			if abs(e) > self.start:
				self.ev = {"t0": t, "sign": 1 if e > 0 else -1, "peak": abs(e), "t_peak": t, "t10": None, "t05": None,
					"over": 0.0, "exc": 0.0, "rate": 0.0, "n": 0, "n_sat": 0, "below": None, "trace": [(t, e)],
					"gains": dict(gains or {}), "max_out": max_out}
			return None
		se = e * ev["sign"]  # > 0: still on the side it started
		if se < -self.start:  # turned away the other way before this one ended: a new event, not overshoot
			done = self._finish(t, "interrupted")
			self.feed(t, e, act_yaw, out, max_out, gains)
			return done
		if se > ev["peak"]:  # still being turned away: time the return from here
			ev.update({"peak": se, "t_peak": t, "t10": None, "t05": None, "over": 0.0, "exc": 0.0, "rate": 0.0, "n": 0,
				"n_sat": 0, "below": None, "gains": dict(gains or ev["gains"])})
		else:
			if ev["t10"] is None and se < self.mid:
				ev["t10"] = t - ev["t_peak"]
			if ev["t05"] is None and se < self.end:
				ev["t05"] = t - ev["t_peak"]
			# an overshoot excursion (past zero) counts once the error comes back towards zero or the event
			# settles; one that keeps going is the next turn, not overshoot
			if se < 0:
				ev["exc"] = max(ev["exc"], -se)
				if -se < ev["exc"] - 0.02:
					ev["over"] = max(ev["over"], ev["exc"])
			elif ev["exc"]:
				ev["over"], ev["exc"] = max(ev["over"], ev["exc"]), 0.0
			if act_yaw is not None and self.factor:
				ev["rate"] = max(ev["rate"], abs(act_yaw) * self.factor)
			if out is not None and max_out:
				ev["n"] += 1
				if abs(out) >= 0.99 * abs(max_out):
					ev["n_sat"] += 1
				ev["max_out"] = max_out
		if t - ev["trace"][-1][0] >= 0.02:
			ev["trace"].append((t, e))
		if abs(e) < self.end:
			ev["below"] = t if ev["below"] is None else ev["below"]
			if t - ev["below"] >= self.hold:
				return self._finish(t, "settled")
		else:
			ev["below"] = None
		if t - ev["t0"] >= self.timeout:
			self.armed, self.last_sign = False, ev["sign"]
			return self._finish(t, "timeout")
		return None

	def _finish(self, t, how):
		ev, self.ev = self.ev, None
		if how != "interrupted":
			ev["over"] = max(ev["over"], ev["exc"])
		sat = ev["n_sat"] / ev["n"] if ev["n"] else None
		return {"t": ev["t0"], "side": "+" if ev["sign"] > 0 else "-", "start_abs": round(ev["peak"], 4),
			"t_to_010": None if ev["t10"] is None else round(ev["t10"], 3),
			"t_to_005": None if ev["t05"] is None else round(ev["t05"], 3),
			"overshoot": round(ev["over"], 4), "peak_rate": None if not self.factor else round(ev["rate"], 3),
			"sat_frac": None if sat is None else round(sat, 3), "at_max_out": bool(sat and sat > 0.0),
			"max_out": ev["max_out"], "end": how, "duration": round(t - ev["t0"], 3),
			"kp": ev["gains"].get("kp"), "ki": ev["gains"].get("ki"), "kd": ev["gains"].get("kd"),
			"trace": [(round(tt - ev["t_peak"], 3), round(v * ev["sign"], 4)) for tt, v in ev["trace"]]}


def events(rows, factor=None, **kw):
	"""All finished events in rows [(t, {e, act_yaw, out, max_out, kp, ki, kd})]."""
	d = Detector(factor, **kw)
	out = []
	for t, v in rows:
		r = d.feed(t, v.get("e"), v.get("act_yaw"), v.get("out"), v.get("max_out"),
			{k: v.get(k) for k in ("kp", "ki", "kd")})
		if r:
			out.append(r)
	return out


def _median(xs):
	s = sorted(xs)
	n = len(s)
	if not n:
		return None
	return s[n // 2] if n % 2 else (s[n // 2 - 1] + s[n // 2]) / 2


def verdict(evs, need=th.T7_EVENTS_PER_SIDE, t05_max=th.T7_T05_S, over_max=th.T7_OVERSHOOT_RAD,
		sat_frac=th.T7_SAT_FRAC):
	"""-> (status, code, measured). code: too_few, never_settles, overshoot, slow_saturated, slow, pass.
	An event cut short by a turn the other way before it reached 0.05 rad says nothing about the return and
	is left out."""
	evs = [e for e in evs if not (e["end"] == "interrupted" and e["t_to_005"] is None)]
	plus = [e for e in evs if e["side"] == "+"]
	minus = [e for e in evs if e["side"] == "-"]
	t05 = [e["t_to_005"] if e["t_to_005"] is not None else float("inf") for e in evs]
	med = _median(t05)
	over = max([e["overshoot"] for e in evs] or [0.0])
	sats = [e["sat_frac"] for e in evs if e.get("sat_frac") is not None]
	sat = _median(sats) if sats else None
	rates = [e["peak_rate"] for e in evs if e.get("peak_rate") is not None]
	m = {"events_plus": len(plus), "events_minus": len(minus), "t05_median_s": None if med in (None, float("inf"))
		else round(med, 3), "overshoot_max_rad": round(over, 4), "sat_frac_median": sat,
		"peak_rate_max_rads": max(rates) if rates else None, "never_settled": sum(1 for e in evs if e["t_to_005"] is None)}
	if not evs:
		return "fail", "too_few", m
	if m["never_settled"]:
		return "fail", "never_settles", m
	if over >= over_max:
		return "fail", "overshoot", m
	if med >= t05_max:
		return "fail", ("slow_saturated" if sat is not None and sat >= sat_frac else "slow"), m
	if len(plus) < need or len(minus) < need:
		return "warn", "too_few", m
	return "pass", "pass", m


def event_line(e):
	f = lambda v, fmt: "-" if v is None else fmt % v
	return "%s %s  start %.3f rad  to 0.10 %s s  to 0.05 %s s  overshoot %.3f rad  peak %s rad/s  max_out %s  " \
		"kp %s ki %s kd %s%s" % (e["side"], f(e.get("clock"), "%s") if e.get("clock") else "", e["start_abs"],
		f(e["t_to_010"], "%.2f"), f(e["t_to_005"], "%.2f"), e["overshoot"], f(e["peak_rate"], "%.2f"),
		"-" if e.get("sat_frac") is None else ("%d %%" % round(100 * e["sat_frac"])), f(e["kp"], "%.4g"),
		f(e["ki"], "%.4g"), f(e["kd"], "%.4g"), {"settled": "", "timeout": "  (timed out)",
		"interrupted": "  (cut short: turned the other way)"}.get(e["end"], ""))
