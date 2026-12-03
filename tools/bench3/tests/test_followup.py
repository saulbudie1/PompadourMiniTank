"""Bench GUI v3 follow-up: omni, follow return, pitch limits, gimbal feel, referee strip, addendum items.

py -m unittest discover -s tools/bench3/tests
"""
import math
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import rules  # noqa: E402
import thresholds as th  # noqa: E402
from benchlib import analysis as an  # noqa: E402
from benchlib import board as bd  # noqa: E402
from benchlib import chassis, demo, follow, fw, history, macros, tests_def  # noqa: E402
from benchlib.tune import reverted, traces  # noqa: E402
from test_bench3 import CFG, OMNI_CFG, FakeDemo  # noqa: E402

# The omni build as the ELF of main 30bbdb8 has it (darknus_2026_wheels.h, WHEELS_OMNI block)
OMNI_BODIES = {"WHEELS_OMNI": "", "OMNI_WHEEL_DIA": "15.4f", "WHEEL_CIRC": "(3.14159265f * OMNI_WHEEL_DIA)",
	"OMNI_R": "21.8f", "OMNI_T": "0.70710678f", "OMNI_K": "(OMNI_R / WHEEL_CIRC)",
	"FR_VX_MULT": "OMNI_T", "FR_VY_MULT": "OMNI_T", "FR_YAW_MULT": "OMNI_K",
	"FL_VX_MULT": "OMNI_T", "FL_VY_MULT": "(-OMNI_T)", "FL_YAW_MULT": "OMNI_K",
	"BL_VX_MULT": "(-OMNI_T)", "BL_VY_MULT": "(-OMNI_T)", "BL_YAW_MULT": "OMNI_K",
	"BR_VX_MULT": "(-OMNI_T)", "BR_VY_MULT": "OMNI_T", "BR_YAW_MULT": "OMNI_K",
	"FR_MOTOR_ID": "1", "FL_MOTOR_ID": "2", "BL_MOTOR_ID": "3", "BR_MOTOR_ID": "0",
	"DM3519_MAX_RPM": "8353", "DM3519_GEARBOX_RATIO": "(3591.0f / 187.0f)", "CHASSIS_MAX_RPM": "DM3519_MAX_RPM",
	"CHASSIS_GEARBOX": "DM3519_GEARBOX_RATIO", "MAX_SPEED": "0.34", "CHASSIS_SPEED_BOOST": "0.15",
	"REF_SILENT_MS": "2000", "REF_STUCK_MS": "500", "REMOTE_PITCH_SPEED": "-0.1", "IMU_PITCH_INVERT": "1",
	"PITCH_MIN_ANG": "-0.50", "PITCH_MAX_ANG": "0.50", "CHASSIS_YAW_KP": "0.7", "CHASSIS_YAW_KD": "3",
	"CHASSIS_YAW_MAX_RPM": "0.55"}
MEC_BODIES = {"WHEELS_MECANUM_45": "", "MECANUM_45_HAND_A": "1", "MECANUM_45_HAND": "MECANUM_45_HAND_A",
	"WHEEL_CIRC": "47.75f", "MECANUM_45_R": "25.33f", "MECANUM_45_T": "1.41421356f",
	"MECANUM_45_K": "(MECANUM_45_R / WHEEL_CIRC)",
	"FR_VX_MULT": "0", "FR_VY_MULT": "MECANUM_45_T", "FR_YAW_MULT": "MECANUM_45_K",
	"FL_VX_MULT": "(-MECANUM_45_T)", "FL_VY_MULT": "0", "FL_YAW_MULT": "MECANUM_45_K",
	"BL_VX_MULT": "0", "BL_VY_MULT": "(-MECANUM_45_T)", "BL_YAW_MULT": "MECANUM_45_K",
	"BR_VX_MULT": "MECANUM_45_T", "BR_VY_MULT": "0", "BR_YAW_MULT": "MECANUM_45_K",
	"CHASSIS_MAX_RPM": "8353", "CHASSIS_GEARBOX": "19.2032"}
OMNI = macros.MacroSet(OMNI_BODIES, "test")
MEC = macros.MacroSet(MEC_BODIES, "test")
G = 3591 / 187


def run_demo(test, sid, script, seconds, ms=OMNI, toggles=None, answer=None):
	"""Run one step against the simulated board (no window). -> (result, probe)."""
	p = FakeDemo(ms)
	p.toggles.update(toggles or {})
	b = bd.Board(p, p.syms)
	ctx = tests_def.Ctx(ms)
	keys = test.keys(ctx)
	step = next(s for s in test.steps if s.sid == sid)
	p.play([(t, {k: v for k, v in c.items() if k != "_click"}) for t, c in script])
	clicks = sorted((t, c["_click"]) for t, c in script if "_click" in c)
	rows, pts, t = [], {}, 0.0
	for i in range(int(seconds / 0.002)):
		p.step(0.002)
		if i % 2 == 0:
			vals = b.read(list(keys.values()))
			rows.append((t, {k: vals.get(e) for k, e in keys.items()}))
		while clicks and t >= clicks[0][0]:
			pts[clicks.pop(0)[1]] = an.point(rows)
		t += 0.002
	if step.kind == "points":
		return step.evaluate(pts, ctx), p
	if answer:
		return tests_def.motion_check(step, rows, ctx, tests_def.R("fail", answer, answer, {})), p
	return step.evaluate(rows, ctx), p


# ---------------------------------------------------------------------------
# G1 omni
# ---------------------------------------------------------------------------
class TestLayout(unittest.TestCase):
	def test_layout_and_chips(self):
		self.assertEqual(chassis.layout(OMNI), "omni")
		self.assertEqual(chassis.layout(MEC), "mecanum45")
		self.assertEqual(chassis.layout(macros.MacroSet({"MECANUM_45_HAND": "1"}, "t")), "mecanum45")  # pre-#46
		self.assertEqual(chassis.layout(macros.MacroSet({}, "t")), "unknown")
		texts = [macros.chip_text(OMNI, c)[0] for c in macros.chips(OMNI)]
		self.assertIn("WHEELS_OMNI", texts)
		self.assertIn("OMNI_R 21.8f", texts)
		self.assertIn("OMNI_WHEEL_DIA 15.4f", texts)
		self.assertIn("corners FR #2 FL #3 BL #4 BR #1", texts)
		self.assertIn("*_MULT (FR FL BL BR) VY +--+  VX ++--  YAW ++++", texts)
		self.assertNotIn("MECANUM_45_HAND", " ".join(texts))
		texts = [macros.chip_text(MEC, c)[0] for c in macros.chips(MEC)]
		self.assertIn("MECANUM_45_HAND A (=1)", texts)
		self.assertEqual(len(macros.mult_table(OMNI)), 5)

	def test_expected_signs(self):
		m = chassis.mults(OMNI)
		self.assertEqual(chassis.expected_signs(m, "forward"), {"FR": 1, "FL": -1, "BL": -1, "BR": 1})
		# VX is fed rel_horizontal = -stick right
		self.assertEqual(chassis.expected_signs(m, "right"), {"FR": -1, "FL": -1, "BL": 1, "BR": 1})
		self.assertEqual(chassis.expected_signs(m, "spin"), {"FR": 1, "FL": 1, "BL": 1, "BR": 1})
		mm = chassis.mults(MEC)
		self.assertEqual(chassis.expected_signs(mm, "forward"), {"FR": 1, "FL": 0, "BL": -1, "BR": 0})

	def test_sign_table(self):
		m = chassis.mults(OMNI)
		code, rows, wrong = chassis.sign_table(m, "forward", {"FR": "+", "FL": "-", "BL": "-", "BR": "+"})
		self.assertEqual((code, wrong), ("match", []))
		code, _, wrong = chassis.sign_table(m, "forward", {"FR": "-", "FL": "+", "BL": "+", "BR": "-"})
		self.assertEqual(code, "reversed")
		code, _, wrong = chassis.sign_table(m, "forward", {"FR": "-", "FL": "+", "BL": "-", "BR": "+"})
		self.assertEqual((code, wrong), ("mixed", ["FR", "FL"]))
		self.assertEqual(chassis.sign_table(m, "forward", {})[0], "none")
		mm = chassis.mults(MEC)  # mecanum: the freewheeling pair must stay still
		self.assertEqual(chassis.sign_table(mm, "forward", {"FR": "+", "FL": "0", "BL": "-", "BR": "0"})[0], "match")
		lines = chassis.sign_lines(rows, "VY")
		self.assertIn("clockwise", lines[1])
		self.assertIn("anticlockwise", lines[2])

	def test_speed_no_sqrt2(self):
		m, mm = chassis.mults(OMNI), chassis.mults(MEC)
		circ = chassis.wheel_circ_m(OMNI)
		self.assertAlmostEqual(circ, math.pi * 0.154, places=5)
		# omni: all four drive at v / |VY| = v * sqrt 2 ... so 1000 rpm rim speed / 0.7071
		v = chassis.robot_speed({w: 1000 for w in chassis.WHEELS}, m, G, circ)
		self.assertAlmostEqual(v, 1000 / G / 60 * circ / 0.70710678, places=5)
		# mecanum: only the two wheels with VY != 0 count
		v = chassis.robot_speed({"FR": 1000, "FL": 5, "BL": -1000, "BR": 5}, mm, G, 0.4775)
		self.assertAlmostEqual(v, 1000 / G / 60 * 0.4775 / 1.41421356, places=5)
		# top speed = command x rim speed at CHASSIS_MAX_RPM on both layouts (unit command = unit speed)
		u = 8353 / G / 60
		self.assertAlmostEqual(chassis.top_speed(0.49, m, 8353, G, circ), 0.49 * u * circ, places=5)
		self.assertAlmostEqual(chassis.top_speed(0.49, mm, 8353, G, 0.4775), 0.49 * u * 0.4775, places=5)
		# a command big enough to saturate scales down like chassis_motion_control()
		self.assertAlmostEqual(chassis.top_speed(1.0, mm, 8353, G, 0.4775), u * 0.4775 / 1.41421356, places=5)

	def test_t2_uses_table(self):
		rows = [(i * 0.005, {**{w + ".rpm": 2894 * s for w, s in zip(chassis.WHEELS, (1, -1, -1, 1))},
			**{w + ".err": 0.0 for w in chassis.WHEELS}, **{w + ".out": 700 for w in chassis.WHEELS}}) for i in range(200)]
		ctx = tests_def.Ctx(OMNI)
		_, m, _ = an.t2_analyse(rows, 4000, {"MAX_SPEED": 0.34, "CHASSIS_SPEED_BOOST": 0.15, "max_rpm": 8353,
			"gearbox": G, "WHEEL_CIRC": 48.38, "mults": ctx.mults})
		self.assertEqual(m["driving_wheels"], 4)
		self.assertAlmostEqual(m["v_est_mps"], 2894 / G / 60 * 0.4838 / 0.70710678, places=3)
		self.assertAlmostEqual(m["v_top_mps"], 0.49 * 8353 / G / 60 * 0.4838, places=3)

	def test_yaw_factor(self):
		f, note = chassis.yaw_factor(OMNI)
		u = 8353 / G / 60 * math.pi * 0.154
		k = 21.8 / (math.pi * 15.4)
		self.assertAlmostEqual(f, k * u / 0.218, places=4)
		self.assertIn("OMNI_R", note)
		f2, note2 = chassis.yaw_factor(MEC)
		self.assertAlmostEqual(f2, (25.33 / 47.75) * (8353 / 19.2032 / 60 * 0.4775) / 0.2533, places=4)
		self.assertIn("MECANUM_45_R", note2)
		self.assertIsNone(chassis.yaw_factor(macros.MacroSet({}, "t"))[0])


class TestOmniRules(unittest.TestCase):
	def ctx(self, cfg):
		return {"macros": dict(cfg), "m": {}, "board_ok": True, "live": {}}

	def test_sideways_on_omni_is_a_wheel_not_a_hand(self):
		for sid in ("c_forward", "c_right", "c_spin"):
			r = rules.match("T1", sid, "sideways", self.ctx(OMNI_CFG))
			self.assertEqual(r.action, "T1.omni_corner")
			a = rules.render(r, self.ctx(OMNI_CFG))
			self.assertIn("wrong corner", a["text"])
			self.assertNotIn("HAND", a["text"])
		self.assertEqual(rules.match("T1", "c_forward", "sideways", self.ctx(CFG)).action, "T1.mecanum_hand")

	def test_reversed_negates_the_whole_column(self):
		c = self.ctx(OMNI_CFG)
		for sid, col in (("c_forward", "VY"), ("c_right", "VX"), ("c_spin", "YAW")):
			a = rules.render(rules.match("T1", sid, "reversed", c), c)
			self.assertIn("negate that whole column", a["text"])
			self.assertIn("WHEELS_OMNI block", a["text"])
			self.assertEqual([l.split()[1] for l in a["lines"]], ["%s_%s_MULT" % (w, col) for w in ("FR", "FL", "BL", "BR")])
		a = rules.render(rules.match("T1", "c_forward", "reversed", c), c)
		self.assertEqual([l.split()[-1] for l in a["lines"]], ["(-OMNI_T)", "OMNI_T", "OMNI_T", "(-OMNI_T)"])


class TestOmniDemo(unittest.TestCase):
	def step(self, sid):
		return next(s for s in tests_def.T1.steps if s.sid == sid)

	def test_plant(self):
		s = self.step("c_forward")
		r, p = run_demo(tests_def.T1, "c_forward", s.demo, 2.0, answer="ok")
		self.assertEqual(p.motion, "forward")
		self.assertEqual(r["measured"]["sign_check"], "match")
		self.assertEqual(r["measured"]["layout"], "WHEELS_OMNI")
		self.assertTrue(any("expected sign per wheel" in l for l in r["table"]))
		_, p = run_demo(tests_def.T1, "c_forward", s.demo, 2.0, toggles={"column_reversed": True}, answer="x")
		self.assertEqual(p.motion, "backward")
		_, p = run_demo(tests_def.T1, "c_forward", s.demo, 2.0, toggles={"wrong_corner": True}, answer="x")
		self.assertNotEqual(p.motion, "forward")
		self.assertIn("wobbling", p.motion)
		_, p = run_demo(tests_def.T1, "c_right", self.step("c_right").demo, 2.0, answer="x")
		self.assertEqual(p.motion, "right")

	def test_t2_on_omni_demo(self):
		s = tests_def.T2.steps[0]
		r, _ = run_demo(tests_def.T2, "speed", s.demo, 4.5)
		self.assertEqual(r["code"], "max_speed_limited")
		self.assertEqual(r["measured"]["driving_wheels"], 4)
		self.assertAlmostEqual(r["measured"]["v_top_mps"], 0.49 * 8353 / G / 60 * math.pi * 0.154, places=3)


# ---------------------------------------------------------------------------
# G2.1 follow return
# ---------------------------------------------------------------------------
def _ret(e0=1.5, tau=0.2, over=0.0, t_hold=0.4, dt=0.005, n=None, side=1, sat_s=0.2):
	"""A synthetic follow event: |e| ramps to e0 in t_hold, then decays with tau (and dips to -over)."""
	rows, t = [], 0.0
	for i in range(int(t_hold / dt)):
		rows.append((t, {"e": side * e0 * i * dt / t_hold, "act_yaw": 0.0, "out": 0.1, "max_out": 0.55,
			"kp": 0.7, "ki": 0.05, "kd": 3}))
		t += dt
	for i in range(int((n or 3.0) / dt)):
		x = i * dt
		e = e0 * math.exp(-x / tau) - over * math.exp(-((x - 3 * tau) / tau) ** 2)
		rows.append((t, {"e": side * e, "act_yaw": side * 0.3 * math.exp(-x / tau), "out": 0.55 if x < sat_s else 0.1,
			"max_out": 0.55, "kp": 0.7, "ki": 0.05, "kd": 3}))
		t += dt
	return rows


class TestFollow(unittest.TestCase):
	def test_wrap(self):
		self.assertAlmostEqual(follow.follow_error(3.0, -1.0), 4.0 - 2 * math.pi)
		self.assertAlmostEqual(follow.follow_error(0.4, None), 0.4)

	def test_event(self):
		evs = follow.events(_ret(tau=0.2), factor=7.25)
		self.assertEqual(len(evs), 1)
		e = evs[0]
		self.assertEqual(e["side"], "+")
		self.assertAlmostEqual(e["start_abs"], 1.5, places=2)
		self.assertAlmostEqual(e["t_to_010"], 0.2 * math.log(15), delta=0.01)
		self.assertAlmostEqual(e["t_to_005"], 0.2 * math.log(30), delta=0.01)
		self.assertAlmostEqual(e["peak_rate"], 0.3 * 7.25, delta=0.1)
		self.assertTrue(e["at_max_out"])
		self.assertEqual((e["kp"], e["kd"]), (0.7, 3))
		self.assertEqual(e["end"], "settled")
		self.assertLess(e["overshoot"], 0.01)

	def test_overshoot_timeout_and_other_side(self):
		rows = _ret(tau=0.15, over=0.2)
		e = follow.events(rows)[0]
		self.assertAlmostEqual(e["overshoot"], -min(v["e"] for _, v in rows), places=3)
		self.assertGreater(e["overshoot"], 0.1)
		e = follow.events(_ret(tau=3.0, n=6.0))[0]
		self.assertEqual(e["end"], "timeout")
		self.assertIsNone(e["t_to_005"])
		# the same slow return carrying on after the timeout is not a second event
		self.assertEqual(len(follow.events(_ret(tau=3.0, n=9.0))), 1)
		# turned the other way before the first one returned: two events, no overshoot counted
		rows = _ret(tau=3.0, n=1.0)
		t1 = rows[-1][0]
		rows += [(t1 + t, v) for t, v in _ret(side=-1, tau=0.2)]
		evs = follow.events(rows)
		self.assertEqual([x["end"] for x in evs], ["interrupted", "settled"])
		self.assertEqual(evs[0]["overshoot"], 0.0)

	def test_verdict(self):
		evs = []
		for side in (1, -1):
			for _ in range(3):
				evs += follow.events(_ret(side=side, tau=0.15))
		self.assertEqual(follow.verdict(evs)[:2], ("pass", "pass"))
		self.assertEqual(follow.verdict(evs[:2])[:2], ("warn", "too_few"))
		slow = [follow.events(_ret(side=s, tau=0.4, sat_s=1.2))[0] for s in (1, 1, 1, -1, -1, -1)]
		st, code, m = follow.verdict(slow)
		self.assertEqual((st, code), ("fail", "slow_saturated"))
		self.assertGreater(m["t05_median_s"], th.T7_T05_S)
		self.assertEqual(follow.verdict([follow.events(_ret(side=s, tau=0.4))[0] for s in (1, -1)])[1], "slow")
		over = [follow.events(_ret(side=s, tau=0.15, over=0.3))[0] for s in (1, -1)]
		self.assertEqual(follow.verdict(over)[1], "overshoot")
		never = follow.events(_ret(tau=3.0, n=6.0))
		self.assertEqual(follow.verdict(never)[1], "never_settles")

	def test_t7_rules_render(self):
		ctx = {"macros": dict(OMNI_CFG, CHASSIS_YAW_KP="0.7", CHASSIS_YAW_KD="3", CHASSIS_YAW_MAX_RPM="0.55",
			SPIN_ACCELERATION="1.2"),
			"m": {"t05_median_s": 1.2, "overshoot_max_rad": 0.2, "never_settled": 2, "peak_rate_max_rads": 3.9},
			"board_ok": True, "live": {}}
		for code, word in (("never_settles", "CHASSIS_YAW_KD 3"), ("overshoot", "0.2 rad"),
				("slow", "1.2 s")):
			a = rules.render(rules.match("T7", "a_return", code, ctx), ctx)
			self.assertIn(word, a["text"])
		# rate-limited: both limits named, with the flashed values, and both are related macros
		a = rules.render(rules.match("T7", "a_return", "slow_saturated", ctx), ctx)
		self.assertIn("rate-limited: raise CHASSIS_YAW_MAX_RPM (now 0.55) or SPIN_ACCELERATION (now 1.2) - the accel "
			"ramp also caps the return", a["text"])
		self.assertEqual(a["macros"], ["CHASSIS_YAW_MAX_RPM", "SPIN_ACCELERATION"])
		# so a pass on a build with only SPIN_ACCELERATION changed closes it
		act = dict(a, test="T7", step="a_return", config={"CHASSIS_YAW_MAX_RPM": "0.55", "SPIN_ACCELERATION": "1.2"})
		self.assertTrue(rules.should_close(act, "T7", "a_return", "pass", {"CHASSIS_YAW_MAX_RPM": "0.55",
			"SPIN_ACCELERATION": "2.0"}))
		self.assertFalse(rules.should_close(act, "T7", "a_return", "pass", {"CHASSIS_YAW_MAX_RPM": "0.55",
			"SPIN_ACCELERATION": "1.2"}))
		self.assertIn("SPIN_ACCELERATION", macros.WATCH)

	def test_t7_on_demo(self):
		# the demo board runs main's follow gains (kp 0.7, kd 3, D per second): an overdamped, slow return
		r, _ = run_demo(tests_def.T7, "a_return", tests_def.T7.steps[0].demo, 20.0)
		self.assertEqual(r["status"], "fail")
		self.assertIn(r["code"], ("never_settles", "slow", "slow_saturated"))
		self.assertGreaterEqual(r["measured"]["events_plus"] + r["measured"]["events_minus"], 3)

	def test_tune_follow_traces(self):
		labs, axis, fn, ml = traces("follow", None)
		v = fn({"yaw_ang": 3.5, "face": 0.0, "act_yaw": 0.1, "out": 0.2})
		self.assertAlmostEqual(v["follow error e (rad)"], 3.5 - 2 * math.pi)
		self.assertEqual(v["target (0)"], 0.0)
		labs, _, fn, ml = traces("yaw", None)
		self.assertAlmostEqual(fn({"yaw": 1.0, "dyaw": 0.25, "out": 3})["target heading"], 1.25)
		self.assertEqual(ml[0], "target heading")


# ---------------------------------------------------------------------------
# G2.2 write-back, G2.3 flywheel DIR, G2.4 feeder FSM, G2.5 T3 / T6 warnings
# ---------------------------------------------------------------------------
class TestAddendum(unittest.TestCase):
	def test_writeback(self):
		self.assertFalse(reverted(0.7, 0.699999988079071))  # float32 round trip
		self.assertTrue(reverted(1.5, 0.7))
		self.assertFalse(reverted(1.5, None))
		# on the demo board the follow kp is rewritten every frame, like chassis_centering_config()
		p = FakeDemo(OMNI)
		b = bd.Board(p, p.syms)
		b.write("yaw_pid_data.kp", 1.5)
		b.write("chassis_wheel[0].rpm_pid.kp", 9.0)
		for _ in range(100):
			p.step(0.002)
		got = b.read(["yaw_pid_data.kp", "chassis_wheel[0].rpm_pid.kp"])
		self.assertTrue(reverted(1.5, got["yaw_pid_data.kp"]))
		self.assertFalse(reverted(9.0, got["chassis_wheel[0].rpm_pid.kp"]))

	def test_follow_gains_live_with_pr45(self):
		self.assertTrue(fw.loops(OMNI)["follow"].readonly("kp"))
		live = macros.MacroSet(dict(OMNI_BODIES, CHASSIS_YAW_D_LPF_TAU="0.02f"), "t")
		self.assertIsNone(fw.loops(live)["follow"].readonly("kp"))
		self.assertTrue(fw.loops(live)["wheels"].readonly("max_out"))

	def test_flywheel_dirs(self):
		self.assertEqual(fw.flywheel_dirs(OMNI), (1, 1, "old build: no per-wheel DIR (assumed 1 / 1)"))
		d = fw.flywheel_dirs(macros.MacroSet({"LFRICTION_DIR": "1", "RFRICTION_DIR": "-1"}, "t"))
		self.assertEqual(d[:2], (1, -1))
		rows = [(i * 0.01, {"L.rpm": -6300, "R.rpm": -6300, "lsw": 3, "state": 0, "firing": 0}) for i in range(200)]
		code, m = an.launcher_analyse(rows, 6355, 300, "-1", dirs=(1, -1))
		self.assertEqual((m["l_raw"], m["l_rpm"], m["r_raw"], m["r_rpm"]), (-6300, -6300, -6300, 6300))
		self.assertEqual(code, "pass")
		labs, _, fn, _ = traces("flywheels", None, (1, -1))
		v = fn({"L.rpm": 100, "R.rpm": 100, "L.err": 0, "R.err": 0})
		self.assertEqual((v["R raw"], v["R logical"]), (100, -100))

	def test_feeder_fsm_jam_loop(self):
		rows = []
		for i in range(400):  # firing, a normal jam, release, then JAM again with fire released
			fire = 1 if i < 200 else 0
			st = 3 if i in range(100, 105) or i in range(250, 255) or i in range(300, 305) else (5 if fire else 1)
			rows.append((i * 0.01, {"L.rpm": 6355, "R.rpm": -6355, "lsw": 3, "state": st, "firing": fire}))
		code, m = an.launcher_analyse(rows, 6355, 300, "1")
		self.assertEqual((code, m["jams"], m["jams_not_firing"]), ("fsm_jam_loop", 3, 2))
		a = rules.render(rules.match("T5", "a_auto", "fsm_jam_loop", {"macros": CFG, "m": m}), {"macros": CFG, "m": m})
		self.assertIn("merge PR #44", a["text"])
		s = tests_def.T5.steps[0]
		r, _ = run_demo(tests_def.T5, "a_auto", s.demo, 9.0)
		self.assertEqual(r["code"], "pass")
		r, _ = run_demo(tests_def.T5, "a_auto", s.demo, 9.0, toggles={"feeder_fsm_bug": True})
		self.assertEqual(r["code"], "fsm_jam_loop")

	def test_t3_on_demo_shows_delay_per_motor(self):
		s = tests_def.T3.steps[0]
		r, _ = run_demo(tests_def.T3, s.sid, s.demo, 3.5)
		self.assertEqual(r["status"], "pass")
		self.assertTrue(any(l.startswith("delay to 0 after the switch edge, per output (ms)") for l in r["table"]))
		self.assertEqual(r["thresholds"]["zero_within_ms"], 10.0)

	def test_pitch_speed_warning(self):
		step = next(s for s in tests_def.T6.steps if s.sid == "b_level")
		self.assertIn("use the mouse or a light touch", step.warning(tests_def.Ctx(OMNI)))
		slow = macros.MacroSet(dict(OMNI_BODIES, REMOTE_PITCH_SPEED="-0.03"), "t")
		self.assertEqual(step.warning(tests_def.Ctx(slow)), "")


# ---------------------------------------------------------------------------
# G3 pitch limits, G4 gimbal feel
# ---------------------------------------------------------------------------
class TestPitchLimits(unittest.TestCase):
	FL = {"PITCH_MIN_ANG": -0.5, "PITCH_MAX_ANG": 0.5, "IMU_PITCH_INVERT": 1}

	def test_limits(self):
		code, m, sug = an.pitch_limits({"pit": -0.42, "enc": 1.52}, {"pit": 0.55, "enc": 0.55},
			{"pit": -0.30, "enc": 1.40}, self.FL)
		self.assertEqual(code, "measured")
		self.assertEqual(sug, {"PITCH_MIN_ANG": -0.37, "PITCH_MAX_ANG": 0.5, "PITCH_ENC_MIN": 0.6,
			"PITCH_ENC_MAX": 1.47, "PITCH_ENC_SIGN": -1})
		done = dict(self.FL, PITCH_MIN_ANG=-0.37, PITCH_MAX_ANG=0.5, PITCH_ENC_MIN=0.6, PITCH_ENC_MAX=1.47,
			PITCH_ENC_SIGN=-1, PITCH_ENC_LIMITS=True)
		self.assertEqual(an.pitch_limits({"pit": -0.42, "enc": 1.52}, {"pit": 0.55, "enc": 0.55},
			{"pit": -0.30, "enc": 1.40}, done)[0], "pass")

	def test_direct_drive_ratio(self):
		# the test_limits stops: enc 1.52 -> 0.55 while imu -0.42 -> 0.55, r = -0.97 / 0.97 = -1
		r, ok, note = an.drive_ratio({"pit": -0.42, "enc": 1.52}, {"pit": 0.55, "enc": 0.55})
		self.assertAlmostEqual(r, -1.0, places=6)
		self.assertTrue(ok)
		self.assertEqual(note, "r = -1.000: direct drive OK")
		# geared 2:1 (encoder moves half as far): not 1:1
		r, ok, note = an.drive_ratio({"pit": -0.42, "enc": 1.52}, {"pit": 0.55, "enc": 1.035})
		self.assertAlmostEqual(r, -0.5, places=6)
		self.assertFalse(ok)
		self.assertEqual(note, "r = -0.500: not 1:1 - don't enable PITCH_ENC_LIMITS until the ratio is in the clamp")
		# the 5% edge, either sign
		self.assertTrue(an.drive_ratio({"pit": 0.0, "enc": 0.0}, {"pit": 1.0, "enc": 1.04})[1])
		self.assertTrue(an.drive_ratio({"pit": 0.0, "enc": 0.0}, {"pit": 1.0, "enc": -0.96})[1])
		self.assertFalse(an.drive_ratio({"pit": 0.0, "enc": 0.0}, {"pit": 1.0, "enc": 1.06})[1])
		self.assertFalse(an.drive_ratio({"pit": 0.0, "enc": 0.0}, {"pit": 1.0, "enc": -0.94})[1])
		# both stops at the same imu reading: no ratio, no crash
		r, ok, note = an.drive_ratio({"pit": 0.3, "enc": 0.0}, {"pit": 0.3, "enc": 1.0})
		self.assertIsNone(r)
		self.assertFalse(ok)

	def test_ratio_in_result_and_action_no_gate(self):
		# direct drive: in measured and in the "measured" action text
		code, m, sug = an.pitch_limits({"pit": -0.42, "enc": 1.52}, {"pit": 0.55, "enc": 0.55},
			{"pit": -0.30, "enc": 1.40}, self.FL)
		self.assertEqual((m["enc_ratio"], m["direct_drive"]), (-1.0, True))
		c = {"macros": CFG, "m": dict(m, **{"suggest_" + k: v for k, v in sug.items()})}
		a = rules.render(rules.match("T6", "a_limits", code, c), c)
		self.assertTrue(a["text"].endswith("r = -1.000: direct drive OK"))
		# geared: same code and same suggestions (no gate), the action says not 1:1
		code2, m2, sug2 = an.pitch_limits({"pit": -0.42, "enc": 1.52}, {"pit": 0.55, "enc": 1.035},
			{"pit": -0.30, "enc": 1.46}, self.FL)
		self.assertEqual(code2, "measured")
		self.assertEqual((sug2["PITCH_MIN_ANG"], sug2["PITCH_MAX_ANG"], sug2["PITCH_ENC_SIGN"]), (-0.37, 0.5, -1))
		self.assertEqual((m2["enc_ratio"], m2["direct_drive"]), (-0.5, False))
		c = {"macros": CFG, "m": dict(m2, **{"suggest_" + k: v for k, v in sug2.items()})}
		a = rules.render(rules.match("T6", "a_limits", code2, c), c)
		self.assertIn("r = -0.500: not 1:1 - don't enable PITCH_ENC_LIMITS until the ratio is in the clamp", a["text"])
		# the imu_inverted action carries it too
		code3, m3, sug3 = an.pitch_limits({"pit": 0.42, "enc": 1.52}, {"pit": -0.55, "enc": 0.55},
			{"pit": 0.30, "enc": 1.40}, self.FL)
		c = {"macros": CFG, "m": dict(m3, **{"suggest_" + k: v for k, v in sug3.items()})}
		a = rules.render(rules.match("T6", "a_limits", code3, c), c)
		self.assertIn("r = 1.000: direct drive OK", a["text"])

	def test_imu_inverted_and_no_move(self):
		code, m, sug = an.pitch_limits({"pit": 0.42, "enc": 1.52}, {"pit": -0.55, "enc": 0.55},
			{"pit": 0.30, "enc": 1.40}, self.FL)
		self.assertEqual(code, "imu_inverted")
		self.assertEqual(sug["IMU_PITCH_INVERT"], -1)
		self.assertEqual((sug["PITCH_MIN_ANG"], sug["PITCH_MAX_ANG"]), (-0.37, 0.5))  # after the flip
		self.assertEqual(an.pitch_limits({"pit": 0, "enc": 1}, {"pit": 0.5, "enc": 0.5}, {"pit": 0.001, "enc": 1},
			self.FL)[0], "no_move")

	def test_rule_lines(self):
		m = {"suggest_PITCH_MIN_ANG": -0.37, "suggest_PITCH_MAX_ANG": 0.5, "suggest_PITCH_ENC_MIN": 0.6,
			"suggest_PITCH_ENC_MAX": 1.47, "suggest_PITCH_ENC_SIGN": -1, "flashed_PITCH_MIN_ANG": "-0.50",
			"flashed_PITCH_MAX_ANG": "0.50"}
		c = {"macros": CFG, "m": m}
		a = rules.render(rules.match("T6", "a_limits", "measured", c), c)
		self.assertEqual([l.split()[1] for l in a["lines"]], ["PITCH_MIN_ANG", "PITCH_MAX_ANG", "PITCH_ENC_MIN",
			"PITCH_ENC_MAX", "PITCH_ENC_SIGN", "PITCH_ENC_LIMITS"])
		self.assertEqual(a["lines"][0].split()[-1], "-0.37")
		c = {"macros": CFG, "m": dict(m, suggest_IMU_PITCH_INVERT=-1)}
		a = rules.render(rules.match("T6", "a_limits", "imu_inverted", c), c)
		self.assertEqual(a["lines"][0].split()[1:], ["IMU_PITCH_INVERT", "-1"])

	def test_on_demo(self):
		s = tests_def.T6.steps[0]
		self.assertEqual((s.sid, s.kind), ("a_limits", "points"))
		r, _ = run_demo(tests_def.T6, "a_limits", s.demo, 6.0)
		self.assertEqual((r["code"], r["status"]), ("measured", "info"))
		self.assertAlmostEqual(r["measured"]["suggest_PITCH_MIN_ANG"], -0.42 + 0.05, delta=0.02)
		self.assertAlmostEqual(r["measured"]["suggest_PITCH_MAX_ANG"], 0.55 - 0.05, delta=0.02)
		self.assertEqual(r["measured"]["suggest_PITCH_ENC_SIGN"], -1)
		r, _ = run_demo(tests_def.T6, "a_limits", s.demo, 6.0, toggles={"imu_pitch_inverted": True})
		self.assertEqual(r["code"], "imu_inverted")


class TestSticks(unittest.TestCase):
	def rows(self, ry):
		return [(i * 0.01, {"left_x": 0, "left_y": 0, "right_x": 0, "right_y": ry}) for i in range(200)]

	def test_drift(self):
		self.assertEqual(an.stick_drift(self.rows(0), None)[0], "pass")
		self.assertEqual(an.stick_drift(self.rows(4), None)[0], "drift")
		self.assertEqual(an.stick_drift(self.rows(4), 10)[0], "pass")
		self.assertEqual(an.stick_drift(self.rows(12), 10)[0], "over_deadband")
		self.assertIsNone(an.stick_drift([], None))
		r, _ = run_demo(tests_def.T6, "a_sticks", [(0, {"rsw": 1})], 2.0, toggles={"stick_drift": True})
		self.assertEqual((r["status"], r["code"]), ("warn", "drift"))
		self.assertIn("no deadband in this build", r["text"])
		a = rules.render(rules.match("T6", "a_sticks", "drift", {"macros": CFG, "m": r["measured"]}),
			{"macros": CFG, "m": r["measured"]})
		self.assertTrue(a["lines"][0].startswith("#define REMOTE_DEADBAND"))

	def test_pitch_gyro_kd_row_only_when_present(self):
		lp = fw.loops(OMNI)["pitch"]
		self.assertEqual(lp.extras[:2], [("pitch_gyro_kd", "pitch_gyro_kd"),
			("pitch_gyro_lpf_tau", "pitch_gyro_lpf_tau")])

	def test_gyro_brake_rows_only_when_present(self):
		ls = fw.loops(OMNI)
		self.assertEqual(ls["yaw"].extras[:2], [("yaw_gyro_kd", "yaw_gyro_kd"),
			("yaw_gyro_lpf_tau", "yaw_gyro_lpf_tau")])
		# main before G2: only pitch_gyro_kd is in the ELF
		old = {"pitch_gyro_kd"}.__contains__
		self.assertEqual(ls["yaw"].present_extras(old), [])
		self.assertEqual(ls["pitch"].present_extras(old), [("pitch_gyro_kd", "pitch_gyro_kd")])
		# a G2 build has all four
		new = {"pitch_gyro_kd", "yaw_gyro_kd", "pitch_gyro_lpf_tau", "yaw_gyro_lpf_tau"}.__contains__
		self.assertEqual([n for n, _ in ls["yaw"].present_extras(new)], ["yaw_gyro_kd", "yaw_gyro_lpf_tau"])
		self.assertEqual([n for n, _ in ls["pitch"].present_extras(new)], ["pitch_gyro_kd", "pitch_gyro_lpf_tau"])
		# an ELF without any of them (older builds): no extra rows anywhere
		for lp in ls.values():
			self.assertEqual(lp.present_extras(lambda e: False), [])
		# the demo board has them, so the demo Tune tab shows the rows
		for e in ("yaw_gyro_kd", "pitch_gyro_lpf_tau", "yaw_gyro_lpf_tau"):
			self.assertIn(e, [v for v, _ in demo._layout()])

	def test_target_ff_rows_only_when_present(self):
		ls = fw.loops(OMNI)
		g2 = {"pitch_gyro_kd", "yaw_gyro_kd", "pitch_gyro_lpf_tau", "yaw_gyro_lpf_tau"}
		g3 = g2 | {"pitch_vel_ff", "pitch_friction_ff", "yaw_vel_ff"}
		# a G2 build (main after #53): no FF rows
		self.assertEqual([n for n, _ in ls["yaw"].present_extras(g2.__contains__)],
			["yaw_gyro_kd", "yaw_gyro_lpf_tau"])
		self.assertEqual([n for n, _ in ls["pitch"].present_extras(g2.__contains__)],
			["pitch_gyro_kd", "pitch_gyro_lpf_tau"])
		# a G3 build: the FF rows after the brake rows, each row writes its own variable
		self.assertEqual(ls["yaw"].present_extras(g3.__contains__), [("yaw_gyro_kd", "yaw_gyro_kd"),
			("yaw_gyro_lpf_tau", "yaw_gyro_lpf_tau"), ("yaw_vel_ff", "yaw_vel_ff")])
		self.assertEqual(ls["pitch"].present_extras(g3.__contains__), [("pitch_gyro_kd", "pitch_gyro_kd"),
			("pitch_gyro_lpf_tau", "pitch_gyro_lpf_tau"), ("pitch_vel_ff", "pitch_vel_ff"),
			("pitch_friction_ff", "pitch_friction_ff")])
		# no FF row on any other loop
		for k, lp in ls.items():
			if k not in ("yaw", "pitch"):
				self.assertEqual(lp.present_extras(g3.__contains__), [])
		# the demo board has them, at 0 (= today's output)
		lay = [v for v, _ in demo._layout()]
		for e in ("pitch_vel_ff", "pitch_friction_ff", "yaw_vel_ff"):
			self.assertIn(e, lay)
			self.assertEqual(demo.DEFAULTS[e.upper()], 0.0)


# ---------------------------------------------------------------------------
# G5 referee strip
# ---------------------------------------------------------------------------
def _ref_rows(rx_bps, txno_hz, reset_every, seconds=8.0, dt=0.02):
	rows, t = [], 0.0
	while t < seconds:
		rows.append((t, {"rx": int(rx_bps * t), "txno": int(txno_hz * t), "robot_txno": int(txno_hz * t),
			"resets": int(t / reset_every) if reset_every else 0, "robot_id": 3 if txno_hz else 0,
			"buffer": 60 if txno_hz else 0}))
		t += dt
	return rows


class TestReferee(unittest.TestCase):
	def test_diagnosis(self):
		r = an.ref_link(_ref_rows(0, 0, 2.0))
		self.assertEqual(r["code"], "no_bytes")
		self.assertIn("wiring / TX-RX crossed / PM02 power", r["text"])
		r = an.ref_link(_ref_rows(1100, 0, 0.5))
		self.assertEqual(r["code"], "no_frames")
		self.assertIn("baud or lead", r["text"])
		r = an.ref_link(_ref_rows(1100, 9.74, None))
		self.assertEqual(r["code"], "ok")
		self.assertEqual(r["text"], "link OK")
		self.assertEqual(an.ref_link(_ref_rows(1100, 3, None))["code"], "rate")
		self.assertEqual(an.ref_link([(t, {"txno": 1}) for t in range(8)])["code"], "old_build")
		self.assertIn("link OK", an.ref_strip_text(an.ref_link(_ref_rows(1100, 9.74, None))))
		self.assertEqual(fw.ref_timeouts(OMNI), (2000, 500))

	def test_t4_on_demo(self):
		for tg, code in (({}, "pass"), ({"ref_unplugged": True}, "no_bytes"), ({"ref_wrong_baud": True}, "no_frames")):
			r, _ = run_demo(tests_def.T4, "b_referee", [], 9.0, toggles=tg)
			self.assertEqual(r["code"], code, tg)
			self.assertTrue(r["table"][0].startswith("referee: rx"))
		c = {"macros": CFG, "m": {"reset_every_s": 2.0, "rx_bps": 0}}
		self.assertIn("wiring", rules.render(rules.match("T4", "b_referee", "no_bytes", c), c)["text"])
		self.assertIn("baud", rules.render(rules.match("T4", "b_referee", "no_frames", c), c)["text"])


class TestSlowStrip(unittest.TestCase):
	def test_referee_strip_read_every_10th_sample(self):
		import time
		p = FakeDemo(OMNI)
		got = []
		smp = bd.Sampler(bd.Board(p, p.syms), lambda t, v: got.append(v), lambda e: None, rate_cap=0)
		smp.set_exprs(["uwTick"], slow=list(fw.REF.values()))
		smp.start()
		time.sleep(0.3)
		smp.stop()
		smp.join(1)
		with_rx = [v for v in got if "g_ref_rx_bytes" in v]
		self.assertGreater(len(got), 20)
		self.assertAlmostEqual(len(with_rx) / len(got), 0.1, delta=0.02)
		self.assertIn("g_ref_power_limit_applied", smp.missing)  # not on this board: reported, not fatal


class TestHistoryT7(unittest.TestCase):
	def test_t7_in_history(self):
		self.assertIn("T7", history.TESTS)
		self.assertIn("follow_event", history.TYPES)
		self.assertIn("write_reverted", history.TYPES)
		with tempfile.TemporaryDirectory() as d:
			h = history.History(d)
			h.start_session()
			steps = {"a_return": {"status": "fail", "code": "slow", "measured": {"t05_median_s": 1.1}}}
			ev, opened, _ = history.record_test_result(h, "T7", "fail", steps, {"CHASSIS_YAW_KP": "0.7"},
				{"macros": dict(CFG, CHASSIS_YAW_KP="0.7"), "board_ok": True, "live": {}})
			self.assertEqual(len(opened), 1)
			acts = history.open_actions(h.events())
			self.assertEqual(acts[0]["id"], "T7.slow")


if __name__ == "__main__":
	unittest.main()
