"""Build config: the #defines the flashed build was compiled with.

From the ELF's DWARF macro info (Debug build, -g3) when it has it; otherwise
from darkstd/Core/robot_config/*.h and utils/Inc/motor_config.h at the ELF's
git head through a small preprocessor (marked "from source").
"""
import ast
import math
import operator
import re

from . import store
from .symbols import all_macros

# The macros the window reads out (header chips, tests, rules, #define export).
WATCH = ["MAX_SPEED", "CHASSIS_SPEED_BOOST", "CHASSIS_MAX_CURRENT", "CHASSIS_KP", "CHASSIS_KI", "CHASSIS_KD",
	"CHASSIS_INT_MAX", "CHASSIS_BENCH_LIMITS", "MECANUM_45_HAND", "YAW_CENTER", "PITCH_CENTER", "FEEDER_INVERT",
	"FRICTION_INVERT", "PROJECTILE_SPEED", "PROJECTILE_SPEED_RATIO", "LAUNCHER_MARGIN", "PITCHRPM_KP", "PITCHRPM_KI",
	"PITCHRPM_KD", "PITCHRPM_INT_MAX", "PITCH_MAX_CURRENT", "PITCH_GRAVITY_FF_COS", "PITCH_GRAVITY_FF_SIN",
	"PITCH_GRAVITY_FF", "PITCH_MOTOR_DIR", "YAW_D_LPF_TAU", "PITCH_MIN_ANG", "PITCH_MAX_ANG",
	"YAWRPM_KP", "YAWRPM_KI", "YAWRPM_KD", "YAWRPM_INT_MAX", "YAW_MAX_CURRENT", "CHASSIS_YAW_KP", "CHASSIS_YAW_KI",
	"CHASSIS_YAW_KD", "CHASSIS_YAW_INT_MAX", "CHASSIS_YAW_MAX_RPM", "FRICTION_KP", "FRICTION_KI", "FRICTION_KD",
	"FRICTION_MAX_INT", "FRICTION_MAX_CURRENT", "FEEDER_KP", "FEEDER_KI", "FEEDER_KD", "FEEDER_MAX_INT",
	"FEEDER_MAX_CURRENT", "DM3519_MAX_RPM", "DM3519_GEARBOX_RATIO", "CHASSIS_MAX_RPM", "CHASSIS_GEARBOX", "WHEEL_CIRC",
	"FR_MOTOR_ID", "FL_MOTOR_ID", "BL_MOTOR_ID", "BR_MOTOR_ID", "LFRICTION_MOTOR_ID", "RFRICTION_MOTOR_ID",
	"YAW_SINGLE_PID_LOOP", "PITCH_SINGLE_PID_LOOP", "LVL_TUNING", "CONTROL_DEFAULT", "REF_POWER_LIM",
	# wheel layout (PR #46: WHEELS_OMNI is the real robot)
	"WHEELS_OMNI", "WHEELS_MECANUM_45", "WHEELS_MECANUM_RECT", "OMNI_R", "OMNI_WHEEL_DIA", "MECANUM_45_R",
	"LX_HALF", "LY_HALF", "CHASSIS_GEARBOX", "CHASSIS_SPEED_BOOST", "SPIN_DIRECTION", "CHASSIS_YAW_MIN",
	"SPIN_ACCELERATION", "CHASSIS_YAW_D_LPF_TAU",
	# flywheels (PR #42), gimbal feel, pitch limits, referee link
	"LFRICTION_DIR", "RFRICTION_DIR", "REMOTE_PITCH_SPEED", "REMOTE_YAW_SPEED", "REMOTE_DEADBAND", "IMU_PITCH_INVERT",
	"PITCH_ENC_LIMITS", "PITCH_ENC_MIN", "PITCH_ENC_MAX", "PITCH_ENC_SIGN", "REF_SILENT_MS", "REF_STUCK_MS",
	# spin (T8, Tune spin loop): darknus_2026_spin.h
	"SPIN_RATE_MAX", "YAW_REL_SIGN", "YAW_FF_GAIN", "YAW_FF_ENABLE", "SPIN_POWER_AWARE"] + [
	"%s_%s_MULT" % (w, k) for k in ("VX", "VY", "YAW") for w in ("FR", "FL", "BL", "BR")]
CHIPS = ["MAX_SPEED", "MECANUM_45_HAND", "FEEDER_INVERT", "CHASSIS_MAX_CURRENT", "YAW_CENTER", "CHASSIS_BENCH_LIMITS"]
# chips shown only when the build defines them (main since #51)
CHIPS_IF_DEFINED = ["PITCH_MOTOR_DIR", "YAW_D_LPF_TAU"]
# chips per wheel layout: the WHEELS_* that is defined, then what that layout depends on
LAYOUT_CHIPS = {"omni": ["OMNI_R", "OMNI_WHEEL_DIA"], "mecanum45": ["MECANUM_45_HAND", "MECANUM_45_R"],
	"rect": ["LX_HALF", "LY_HALF"], "unknown": ["MECANUM_45_HAND"]}
# Build options: a bare #define that is on or off. Shown as "on" / "off", never "(not defined)".
FLAGS = {"CHASSIS_BENCH_LIMITS", "PITCH_ENC_LIMITS", "LVL_TUNING", "REF_POWER_LIM", "YAW_SINGLE_PID_LOOP",
	"PITCH_SINGLE_PID_LOOP", "WHEELS_OMNI", "WHEELS_MECANUM_45", "WHEELS_MECANUM_RECT", "YAW_FF_ENABLE",
	"SPIN_POWER_AWARE"}
# The other watched names a build may or may not have: a display leaves them out when the build doesn't define
# them (visible()). Anything watched that is in neither FLAGS nor OPTIONAL must be in main's config (test_15nov).
OPTIONAL = {
	# another wheel layout's
	"MECANUM_45_HAND", "MECANUM_45_R", "LX_HALF", "LY_HALF", "OMNI_R", "OMNI_WHEEL_DIA",
	# older builds (before #51) / newer ones
	"PITCH_GRAVITY_FF", "PITCH_GRAVITY_FF_COS", "PITCH_GRAVITY_FF_SIN", "PITCH_MOTOR_DIR", "YAW_D_LPF_TAU",
	"CHASSIS_YAW_D_LPF_TAU", "REMOTE_DEADBAND", "IMU_PITCH_INVERT", "PITCH_ENC_MIN", "PITCH_ENC_MAX", "PITCH_ENC_SIGN",
	# PR #42 (per-wheel flywheel direction): not on main
	"LFRICTION_DIR", "RFRICTION_DIR"}


def chips(ms):
	"""Header chips for this build: the layout, its macros, then the rest. ('WHEELS', layout) marks the
	layout chip."""
	from .chassis import layout
	lay = layout(ms)
	out = ["MAX_SPEED", ("WHEELS", lay)] + LAYOUT_CHIPS[lay] + [("IDS", None), ("MULTS", None)]
	out += [n for n in CHIPS if n not in out and n != "MECANUM_45_HAND"]
	return out + [n for n in CHIPS_IF_DEFINED if ms is not None and ms.defined(n)]


def visible(ms, names):
	"""names to display for this build: build options always (on / off), anything else only when defined."""
	return [n for n in names if n in FLAGS or (ms is not None and ms.defined(n))]


def display(ms, name):
	"""What a display shows for one macro: "on" / "off" for a build option, else the body as written."""
	if name in FLAGS:
		return "on" if ms is not None and ms.defined(name) else "off"
	return ms.text(name) if ms is not None else "?"


def config_lines(ms):
	"""The build-config window: every watched macro this build has (build options as on / off), the gravity
	feedforward and stick rates worked out, then one line naming the watched macros it doesn't have (another wheel
	layout's, or from an older / newer build). Nothing reads "(not defined)"."""
	import thresholds as th
	seen, out = set(), []
	names = [n for n in WATCH if not (n in seen or seen.add(n))]
	for n in visible(ms, names):
		out.append("%-26s %s" % (n, ms.show(n)))
	g = gravity_ff(ms)
	out.append("")
	out.append("pitch gravity feedforward: %s" % {"cos_sin": "COS x cos(pit) + SIN x sin(pit)",
		"old": "PITCH_GRAVITY_FF x cos(pit) (a build before #51)", "none": "none in this build"}[g["source"]])
	if g["source"] != "none":
		out.append("  at pit -0.35 / 0 / +0.35 rad: %s counts" % " / ".join("%.0f" % gravity_ff_at(g, p)
			for p in (-0.35, 0, 0.35)))
	for n in ("REMOTE_YAW_SPEED", "REMOTE_PITCH_SPEED"):
		v = ms.value(n) if ms is not None else None
		if v is not None:
			out.append("%s %s x %d = %.1f rad/s at full stick (once per DR16 frame, ~14 ms)" % (n, ms.text(n),
				th.DR16_FRAMES_PER_S, abs(v) * th.DR16_FRAMES_PER_S))
	missing = [n for n in names if n not in visible(ms, names)]
	if missing:
		out.append("")
		out.append("not in this build (another wheel layout, or an older / newer build): " + ", ".join(missing))
	return out


def gravity_ff(ms):
	"""The pitch gravity feedforward of this build, as calculate_direct_pitch() adds it (controller frame, before
	PITCH_MOTOR_DIR): cos_k * cos(pit) + sin_k * sin(pit). PITCH_GRAVITY_FF_COS / _SIN since #51; a build with only
	the old PITCH_GRAVITY_FF gets it as the cos term (gimbal_control_task.c does the same); neither = 0.
	-> {"cos", "sin", "source"} with source "cos_sin", "old" or "none"."""
	if ms is not None and (ms.defined("PITCH_GRAVITY_FF_COS") or ms.defined("PITCH_GRAVITY_FF_SIN")):
		return {"cos": ms.value("PITCH_GRAVITY_FF_COS") or 0, "sin": ms.value("PITCH_GRAVITY_FF_SIN") or 0,
			"source": "cos_sin"}
	if ms is not None and ms.defined("PITCH_GRAVITY_FF"):
		return {"cos": ms.value("PITCH_GRAVITY_FF") or 0, "sin": 0, "source": "old"}
	return {"cos": 0, "sin": 0, "source": "none"}


def gravity_ff_at(g, pit):
	"""Counts the feedforward adds at imu_heading.pit = pit (rad)."""
	return g["cos"] * math.cos(pit) + g["sin"] * math.sin(pit)


def gravity_ff_text(g, pit):
	"""'PITCH_GRAVITY_FF_COS 9850 x cos(-0.193) + PITCH_GRAVITY_FF_SIN -8260 x sin(-0.193) = 11252 counts'."""
	v = gravity_ff_at(g, pit)
	if g["source"] == "cos_sin":
		return "PITCH_GRAVITY_FF_COS %s x cos(%+.3f) + PITCH_GRAVITY_FF_SIN %s x sin(%+.3f) = %.0f counts" % (
			fmt(g["cos"]), pit, fmt(g["sin"]), pit, v)
	if g["source"] == "old":
		return "PITCH_GRAVITY_FF %s x cos(%+.3f) = %.0f counts (a build before #51: one term)" % (fmt(g["cos"]),
			pit, v)
	return "0 (no pitch gravity feedforward in this build)"
_SUFFIX = re.compile(r"(?<=[0-9.])([fFuUlL]+)\b")
_CAST = re.compile(r"\(\s*(?:const\s+)?(?:float|double|int|unsigned|u?int(?:8|16|32|64)_t|long)\s*\)")
_OPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.Div: operator.truediv,
	ast.Mod: operator.mod, ast.LShift: operator.lshift, ast.RShift: operator.rshift, ast.BitOr: operator.or_,
	ast.BitAnd: operator.and_, ast.USub: operator.neg, ast.UAdd: operator.pos, ast.Not: operator.not_,
	ast.Eq: operator.eq, ast.NotEq: operator.ne, ast.Lt: operator.lt, ast.LtE: operator.le, ast.Gt: operator.gt,
	ast.GtE: operator.ge}


class MacroSet:
	"""bodies: {name: body string}. source: 'ELF macro info' or 'from source'."""

	def __init__(self, bodies, source, note=""):
		self.bodies, self.source, self.note = bodies, source, note

	def defined(self, name):
		return name in self.bodies

	def text(self, name):
		if name not in self.bodies:
			return "(not defined)"
		b = self.bodies[name]
		return b if b != "" else "(defined)"

	def value(self, name, _depth=0):
		"""Numeric value (float or int), or None if undefined / not a number."""
		if name not in self.bodies or _depth > 20:
			return None
		try:
			return c_eval(self.bodies[name], lambda n: self.value(n, _depth + 1))
		except Exception:
			return None

	def show(self, name):
		"""'0.34', 'MECANUM_45_HAND_A (= 1)', '(defined)', '(not defined)'; a build option (FLAGS): 'on' / 'off'."""
		if name in FLAGS:
			return display(self, name)
		t = self.text(name)
		v = self.value(name)
		if v is None or name not in self.bodies or self.bodies[name] in ("",):
			return t
		if _num_text(t) is not None:
			return t
		return "%s (= %s)" % (t, fmt(v))

	def snapshot(self, names=WATCH):
		return {n: self.text(n) for n in names}


def chip_text(ms, chip):
	"""-> (text, red?) for one entry of chips()."""
	from . import chassis
	if isinstance(chip, tuple):
		kind = chip[0]
		if kind == "WHEELS":
			return chassis.LAYOUT_TEXT[chip[1]], chip[1] == "unknown"
		if kind == "IDS":  # *_MOTOR_ID is the array index = CAN id - 1
			ids = [(w, ms.value(w + "_MOTOR_ID")) for w in chassis.WHEELS]
			return "corners " + " ".join("%s #%s" % (w, "?" if v is None else int(v) + 1) for w, v in ids), False
		if kind == "MULTS":
			m = chassis.mults(ms)
			sg = lambda v: "?" if v is None else ("0" if abs(v) < 1e-9 else ("+" if v > 0 else "-"))
			return "*_MULT (FR FL BL BR) " + "  ".join("%s %s" % (k, "".join(sg(m[w][k]) for w in chassis.WHEELS))
				for k in ("VY", "VX", "YAW")), False
	t, v = ms.text(chip), ms.value(chip)
	if chip == "CHASSIS_BENCH_LIMITS":
		return "%s %s" % (chip, "ON" if ms.defined(chip) else "off"), ms.defined(chip)
	if t.startswith(chip):  # MECANUM_45_HAND_A -> A (= 1)
		t = "%s (=%s)" % (t[len(chip):].lstrip("_"), fmt(v)) if v is not None else t
	return "%s %s" % (chip, t), False


def mult_table(ms):
	"""Lines: the 12 *_MULT of the build, as text and value."""
	from . import chassis
	out = ["%-4s %-24s %-24s %-24s" % ("", "VY_MULT (forward)", "VX_MULT (rel_horizontal)", "YAW_MULT")]
	for w in chassis.WHEELS:
		out.append("%-4s " % w + " ".join("%-24s" % ms.show("%s_%s_MULT" % (w, k))[:24] for k in ("VY", "VX", "YAW")))
	return out


def fmt(v):
	if isinstance(v, float):
		return ("%.6g" % v)
	return str(v)


def _num_text(t):
	try:
		return float(_SUFFIX.sub("", t))
	except ValueError:
		return None


def c_eval(expr, lookup, defined=None):
	"""Evaluate a C constant expression. lookup(name) -> number or None; defined(name) -> bool."""
	e = expr.strip()
	if defined is not None:
		e = re.sub(r"\bdefined\s*\(\s*(\w+)\s*\)|\bdefined\s+(\w+)",
			lambda m: "1" if defined(m.group(1) or m.group(2)) else "0", e)
	e = _CAST.sub("", e)
	e = _SUFFIX.sub("", e)
	e = e.replace("&&", " and ").replace("||", " or ")
	e = re.sub(r"!(?!=)", " not ", e)
	tree = ast.parse(e.strip(), mode="eval")

	def ev(n):
		if isinstance(n, ast.Expression):
			return ev(n.body)
		if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)):
			return n.value
		if isinstance(n, ast.Name):
			v = lookup(n.id)
			if v is None:
				if defined is not None:
					return 0  # #if: an undefined identifier is 0
				raise ValueError(n.id)
			return v
		if isinstance(n, ast.BinOp):
			a, b = ev(n.left), ev(n.right)
			if isinstance(n.op, ast.Div) and isinstance(a, int) and isinstance(b, int):
				return int(a / b)
			return _OPS[type(n.op)](a, b)
		if isinstance(n, ast.UnaryOp):
			return _OPS[type(n.op)](ev(n.operand))
		if isinstance(n, ast.BoolOp):
			vals = [ev(v) for v in n.values]
			return int(all(vals)) if isinstance(n.op, ast.And) else int(any(vals))
		if isinstance(n, ast.Compare):
			a = ev(n.left)
			for op, c in zip(n.ops, n.comparators):
				b = ev(c)
				if not _OPS[type(op)](a, b):
					return 0
				a = b
			return 1
		if isinstance(n, ast.IfExp):
			return ev(n.body) if ev(n.test) else ev(n.orelse)
		raise ValueError("unsupported")
	return ev(tree)


def from_elf(elf):
	"""MacroSet from the ELF's macro info, or None if it has none."""
	m = all_macros(elf)
	if m is None:
		return None
	bodies, multi = {}, []
	for k, vals in m.items():
		bodies[k] = vals[-1]
		if len(vals) > 1 and k in WATCH:
			multi.append("%s: %s" % (k, " | ".join(vals)))
	note = ("more than one definition (last used): " + "; ".join(multi)) if multi else ""
	return MacroSet(bodies, "ELF macro info", note)


# ---------------------------------------------------------------------------
# fallback: a small preprocessor over the robot config headers
# ---------------------------------------------------------------------------
SOURCE_FILES = ["darkstd/Core/robot_config/robot_config.h",
	"darkstd/Core/utils/Inc/ref_link.h"]  # REF_SILENT_MS / REF_STUCK_MS: robot_config.h doesn't include it


def preprocess(text, bodies, include):
	"""Run #define/#undef/#if*/#include over text, adding to bodies. include(name) -> text or None."""
	stack = []  # (taking, any_branch_taken)
	lines = re.sub(r"/\*.*?\*/", " ", text, flags=re.S).replace("\\\n", " ").split("\n")
	take = lambda: all(s[0] for s in stack)

	def cond(expr):
		try:
			return bool(c_eval(re.sub(r"//.*", "", expr), lambda n: MacroSet(bodies, "").value(n),
				defined=lambda n: n in bodies))
		except Exception:
			return False
	for raw in lines:
		line = raw.strip()
		if not line.startswith("#"):
			continue
		m = re.match(r"#\s*(\w+)\s*(.*)", line)
		if not m:
			continue
		d, rest = m.group(1), re.sub(r"//.*", "", m.group(2)).strip()
		if d in ("ifdef", "ifndef"):
			name = rest.split()[0] if rest else ""
			ok = (name in bodies) == (d == "ifdef")
			stack.append([take() and ok, ok])
		elif d == "if":
			ok = cond(rest)
			stack.append([take() and ok, ok])
		elif d == "elif":
			if stack:
				parent = all(s[0] for s in stack[:-1])
				ok = not stack[-1][1] and cond(rest)
				stack[-1] = [parent and ok, stack[-1][1] or ok]
		elif d == "else":
			if stack:
				parent = all(s[0] for s in stack[:-1])
				stack[-1] = [parent and not stack[-1][1], True]
		elif d == "endif":
			if stack:
				stack.pop()
		elif not take():
			continue
		elif d == "define":
			dm = re.match(r"(\w+)(\([^)]*\))?\s*(.*)", rest)
			if dm and not dm.group(2):
				bodies[dm.group(1)] = dm.group(3).strip()
		elif d == "undef":
			bodies.pop(rest.split()[0] if rest else "", None)
		elif d == "include":
			im = re.match(r'"([^"]+)"', rest)
			if im:
				t = include(im.group(1))
				if t is not None:
					preprocess(t, bodies, include)
	return bodies


def from_source(repo, rev="HEAD"):
	"""MacroSet from the robot config headers at a git revision of the checkout."""
	def show(rel):
		out = store.git(repo, "show", "%s:%s" % (rev, rel))
		return None if out.startswith("(git failed") or out.startswith("fatal") or not out else out

	def include(name):
		for d in ("darkstd/Core/robot_config/", "darkstd/Core/utils/Inc/"):
			t = show(d + name)
			if t is not None:
				return t
		return None
	bodies = {}
	for rel in SOURCE_FILES:
		t = show(rel)
		if t is not None:
			preprocess(t, bodies, include)
	return MacroSet(bodies, "from source", "no macro info in the ELF: robot_config headers at %s" % rev)


def load(elf_obj, repo, rev="HEAD"):
	ms = from_elf(elf_obj) if elf_obj is not None else None
	return ms if ms is not None else from_source(repo, rev)
