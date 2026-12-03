"""The chassis wheel layout of the flashed build, from its #defines. Pure functions, no Tk.

darknus_2026_config.h defines exactly one of WHEELS_OMNI, WHEELS_MECANUM_45, WHEELS_MECANUM_RECT
(the real robot is WHEELS_OMNI since PR #46, 12 Nov 2026), then darknus_2026_wheels.h gives the
12 *_MULT for it. chassis_motion_control() (movement_control_task.c) mixes, per wheel:

    wheel = rel_forward * VY_MULT + rel_horizontal * VX_MULT + act_yaw * YAW_MULT

in units of CHASSIS_MAX_RPM, then scales all four down together if any is above 1.
rel_horizontal = -act_horizontal at zero gimbal angle (movement_control_task.c:352-355), and
act_horizontal follows g_remote_cmd.left_x / 660 (control_remote.c:38), so stick RIGHT drives each
wheel with the sign of -VX_MULT. Stick FORWARD drives it with the sign of +VY_MULT.
"""
import math

WHEELS = ["FR", "FL", "BL", "BR"]
COLS = {"VY": "forward", "VX": "right", "YAW": "spin"}

# Fallback tables when the build gives no *_MULT (the window still needs something to plot / test).
_T, _H = 0.70710678, 1.41421356
OMNI = {"FR": (_T, _T), "FL": (_T, -_T), "BL": (-_T, -_T), "BR": (-_T, _T)}  # (VX, VY)
MEC_A = {"FR": (0, _H), "FL": (-_H, 0), "BL": (0, -_H), "BR": (_H, 0)}


def layout(ms):
	"""'omni', 'mecanum45', 'rect' or 'unknown' from the WHEELS_* that is defined."""
	if ms is None:
		return "unknown"
	if ms.defined("WHEELS_OMNI"):
		return "omni"
	if ms.defined("WHEELS_MECANUM_45"):
		return "mecanum45"
	if ms.defined("WHEELS_MECANUM_RECT"):
		return "rect"
	# builds from before WHEELS_* existed: MECANUM_45_HAND was the only layout
	if ms.defined("OMNI_R"):
		return "omni"
	if ms.defined("MECANUM_45_HAND"):
		return "mecanum45"
	return "unknown"


LAYOUT_TEXT = {"omni": "WHEELS_OMNI", "mecanum45": "WHEELS_MECANUM_45", "rect": "WHEELS_MECANUM_RECT",
	"unknown": "WHEELS_? (not in the build config)"}


def mults(ms):
	"""{wheel: {"VX": v, "VY": v, "YAW": v}} from the build; None where a value is missing."""
	out = {}
	for w in WHEELS:
		out[w] = {k: (ms.value("%s_%s_MULT" % (w, k)) if ms is not None else None) for k in ("VX", "VY", "YAW")}
	return out


def mults_or_default(ms):
	"""mults(), with a default table filled in when the build has none (demo, --no-elf without headers)."""
	m = mults(ms)
	if all(v is not None for r in m.values() for v in r.values()):
		return m
	base = OMNI if layout(ms) == "omni" or layout(ms) == "unknown" else MEC_A
	k = 0.451
	return {w: {"VX": base[w][0], "VY": base[w][1], "YAW": k} for w in WHEELS}


def _sgn(v, eps=1e-9):
	return 0 if v is None or abs(v) < eps else (1 if v > 0 else -1)


def expected_signs(m, motion, cmd_sign=1):
	"""Wheel rpm sign the code asks for, per wheel. motion: 'forward' (VY), 'right' (-VX: the VX column is
	fed rel_horizontal = -stick right), 'spin' (YAW, times the spin command sign). 0 = wheel not driven."""
	col, s = {"forward": ("VY", 1), "right": ("VX", -1), "spin": ("YAW", 1)}[motion]
	return {w: _sgn((m[w][col] or 0) * s * cmd_sign) for w in WHEELS}


def sign_table(m, motion, measured, cmd_sign=1):
	"""Compare the expected wheel signs with the measured ones ({wheel: '+', '-', '0'}).

	-> (code, rows, wrong) with code 'match' (every driven wheel has the expected sign), 'reversed' (every
	driven wheel the other way: the whole column is negated), 'mixed' (some right, some wrong: a wheel on the
	wrong corner or one wrong sign), 'none' (no wheel moved); rows [(wheel, mult, expected, measured, ok)];
	wrong = the wheels that disagree with the expected sign."""
	exp = expected_signs(m, motion, cmd_sign)
	col = {"forward": "VY", "right": "VX", "spin": "YAW"}[motion]
	meas = {w: {"+": 1, "-": -1}.get(measured.get(w), 0) for w in WHEELS}
	rows, agree, oppose, wrong = [], 0, 0, []
	for w in WHEELS:
		e, g = exp[w], meas[w]
		ok = e == g if e else g == 0
		rows.append((w, m[w][col], e, g, ok))
		if e and g == e:
			agree += 1
		elif e and g == -e:
			oppose += 1
		if not ok:
			wrong.append(w)
	driven = sum(1 for w in WHEELS if exp[w])
	if not any(meas.values()):
		return "none", rows, wrong
	if agree == driven and not wrong:
		return "match", rows, wrong
	if oppose == driven and all(meas[w] == 0 for w in WHEELS if not exp[w]):
		return "reversed", rows, wrong
	return "mixed", rows, wrong


TURN = {1: "clockwise", -1: "anticlockwise", 0: "still"}  # seen from outside the wheel, + rpm = clockwise (B4)


def sign_lines(rows, col):
	"""The table for a person standing at each wheel: the sign the build's *_MULT asks for, which way that
	wheel should turn seen from outside it, and the measured rpm sign."""
	ch = {1: "+", -1: "-", 0: "0"}
	out = ["wheel  %-9s expected  should turn (outside view)  measured" % (col + "_MULT")]
	for w, mult, e, g, ok in rows:
		out.append("%-5s  %9s  %-8s  %-27s %-3s %s" % (w, "-" if mult is None else "%.4g" % mult, ch[e], TURN[e], ch[g],
			"" if ok else "<- rpm sign differs from the command"))
	out.append("Each motor follows its own target, so the rpm signs match even with a wheel on the wrong corner or "
		"mounted the other way: look at each wheel. One turning the wrong way for its corner = a wrong sign; two "
		"swapped = wrong corner (*_MOTOR_ID).")
	return out


# ---------------------------------------------------------------------------
# speeds
# ---------------------------------------------------------------------------
def gearbox(ms):
	for n in ("CHASSIS_GEARBOX", "DM3519_GEARBOX_RATIO"):
		v = ms.value(n) if ms is not None else None
		if v:
			return v
	return 19.2032


def max_rpm(ms):
	for n in ("CHASSIS_MAX_RPM", "DM3519_MAX_RPM"):
		v = ms.value(n) if ms is not None else None
		if v:
			return v
	return 8353


def wheel_circ_m(ms):
	"""WHEEL_CIRC is in cm in every layout block."""
	v = ms.value("WHEEL_CIRC") if ms is not None else None
	if not v and ms is not None and ms.value("OMNI_WHEEL_DIA"):
		v = math.pi * ms.value("OMNI_WHEEL_DIA")
	return (v or 47.75) / 100.0


def rim_speed(rpm, gb, circ_m):
	"""Motor rpm -> wheel rim speed, m/s."""
	return rpm / gb / 60.0 * circ_m


def robot_speed(rpm_by_wheel, m, gb, circ_m):
	"""Forward robot speed from wheel rpm: v = v_wheel / |VY_MULT|, averaged over the wheels with a non-zero
	VY_MULT (omni: all four, 45 deg mecanum: two). None if no such wheel has an rpm."""
	vs = []
	for w, rpm in rpm_by_wheel.items():
		vy = m.get(w, {}).get("VY")
		if rpm is None or not vy:
			continue
		vs.append(rim_speed(abs(rpm), gb, circ_m) / abs(vy))
	return sum(vs) / len(vs) if vs else None


def top_speed(cmd, m, max_rpm_, gb, circ_m):
	"""Theoretical forward speed for a normalised forward command, the same way as robot_speed(): each
	wheel's target is cmd * VY_MULT * CHASSIS_MAX_RPM, scaled down with the others when the biggest is above
	CHASSIS_MAX_RPM (chassis_motion_control)."""
	if cmd is None:
		return None
	t = {w: cmd * (m[w]["VY"] or 0) for w in m}
	big = max([1.0] + [abs(v) for v in t.values()])
	return robot_speed({w: v / big * max_rpm_ for w, v in t.items()}, m, gb, circ_m)


def yaw_radius_m(ms, lay=None):
	"""Chassis centre to the wheel, m: OMNI_R on omni, MECANUM_45_R on 45 deg mecanum, LX_HALF + LY_HALF on
	the rectangular mecanum (the yaw lever there). None if the build doesn't say."""
	lay = lay or layout(ms)
	if ms is None:
		return None
	name = {"omni": "OMNI_R", "mecanum45": "MECANUM_45_R"}.get(lay)
	if name:
		v = ms.value(name)
		return v / 100.0 if v else None
	if lay == "rect":
		a, b = ms.value("LX_HALF"), ms.value("LY_HALF")
		return (a + b) / 100.0 if a and b else None
	return None


def yaw_factor(ms):
	"""rad/s of chassis rotation per unit of act_yaw: |YAW_MULT| * u_max / R, u_max = CHASSIS_MAX_RPM as
	rim speed. -> (factor or None, text saying where it came from)."""
	lay = layout(ms)
	r = yaw_radius_m(ms, lay)
	m = mults(ms)
	k = [abs(m[w]["YAW"]) for w in WHEELS if m[w]["YAW"]]
	if not r or not k:
		return None, "no %s / *_YAW_MULT in the build" % {"omni": "OMNI_R", "mecanum45": "MECANUM_45_R"}.get(lay, "R")
	u = rim_speed(max_rpm(ms), gearbox(ms), wheel_circ_m(ms))
	f = (sum(k) / len(k)) * u / r
	return f, "%s = %.4g cm, |YAW_MULT| %.4g, rim speed at CHASSIS_MAX_RPM %.3g m/s" % (
		{"omni": "OMNI_R", "mecanum45": "MECANUM_45_R", "rect": "LX_HALF + LY_HALF"}.get(lay, "R"), r * 100,
		sum(k) / len(k), u)
