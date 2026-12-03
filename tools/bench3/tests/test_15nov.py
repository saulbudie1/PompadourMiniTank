"""Bench GUI v3, 15 Nov follow-up: two-term pitch gravity feedforward (7), stick rates x 70 (8), chips (9), the
baseline feed on every sample (C), and no "(not defined)" for main's config.

py -m unittest discover -s tools/bench3/tests
"""
import collections
import math
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import rules  # noqa: E402
import thresholds as th  # noqa: E402
from benchlib import demo, fw, history, macros, tests_def  # noqa: E402
from benchlib.baseline import Baseline  # noqa: E402
from test_14nov import NOV14, _Rec, _app_module, sim  # noqa: E402

REPO = Path(HERE).resolve().parents[2]
# main since #51 / #53 / #54 (darknus_2026_config.h)
MAIN = macros.MacroSet(dict(NOV14.bodies, PITCH_GRAVITY_FF_COS="9850", PITCH_GRAVITY_FF_SIN="-8260",
	PITCH_MOTOR_DIR="-1", YAW_D_LPF_TAU="0.02f", REMOTE_PITCH_SPEED="0.020", REMOTE_YAW_SPEED="0.043"), "test")
OLD = macros.MacroSet(dict(NOV14.bodies, PITCH_GRAVITY_FF="3000"), "test")  # a build before #51
NONE = NOV14  # no gravity feedforward at all


def hold(ms, sid="b_level", seconds=None):
	"""Run a T6 hold step on the demo board -> its result (rows after the step's demo lead)."""
	s = next(x for x in tests_def.T6.steps if x.sid == sid)
	ctx = tests_def.Ctx(ms)
	rows, _ = sim(tests_def.T6, s.demo_script(ctx), s.demo_lead + th.T6_HOLD_S, ms=ms)
	return s.evaluate([r for r in rows if r[0] >= s.demo_lead], ctx)


# ---------------------------------------------------------------------------
# 7. PITCH_GRAVITY_FF_COS / _SIN, PITCH_GRAVITY_FF on old builds
# ---------------------------------------------------------------------------
class TestGravityFF(unittest.TestCase):
	def test_read_with_fallback(self):
		self.assertEqual(macros.gravity_ff(MAIN), {"cos": 9850, "sin": -8260, "source": "cos_sin"})
		self.assertEqual(macros.gravity_ff(OLD), {"cos": 3000, "sin": 0, "source": "old"})
		self.assertEqual(macros.gravity_ff(NONE), {"cos": 0, "sin": 0, "source": "none"})
		only_cos = macros.MacroSet({"PITCH_GRAVITY_FF_COS": "500"}, "t")  # _SIN defaults to 0 in the firmware
		self.assertEqual(macros.gravity_ff(only_cos), {"cos": 500, "sin": 0, "source": "cos_sin"})
		self.assertIn("PITCH_GRAVITY_FF_COS", macros.WATCH)
		self.assertIn("PITCH_GRAVITY_FF_SIN", macros.WATCH)
		self.assertIn("PITCH_GRAVITY_FF", macros.WATCH)  # still read, for old builds

	def test_value_at_the_angle(self):
		g = macros.gravity_ff(MAIN)
		self.assertAlmostEqual(macros.gravity_ff_at(g, -0.2), 9850 * math.cos(-0.2) - 8260 * math.sin(-0.2))
		self.assertAlmostEqual(macros.gravity_ff_at(g, -0.2), 11294.7, delta=0.5)
		self.assertEqual(macros.gravity_ff_text(g, -0.2), "PITCH_GRAVITY_FF_COS 9850 x cos(-0.200) + "
			"PITCH_GRAVITY_FF_SIN -8260 x sin(-0.200) = 11295 counts")
		self.assertEqual(macros.gravity_ff_text(macros.gravity_ff(OLD), -0.2),
			"PITCH_GRAVITY_FF 3000 x cos(-0.200) = 2940 counts (a build before #51: one term)")
		# the 14 Nov fit pushes up over the whole travel, hardest with the barrel down (config comment)
		for p in (-0.35, 0.0, 0.35, 0.686):
			self.assertGreater(macros.gravity_ff_at(g, p), 0)
		self.assertGreater(macros.gravity_ff_at(g, -0.35), macros.gravity_ff_at(g, 0.686))

	def test_t6_chips_show_the_terms_the_build_has(self):
		self.assertEqual([n for n in macros.visible(MAIN, tests_def.T6.chips) if "GRAVITY" in n],
			["PITCH_GRAVITY_FF_COS", "PITCH_GRAVITY_FF_SIN"])
		self.assertEqual([n for n in macros.visible(OLD, tests_def.T6.chips) if "GRAVITY" in n], ["PITCH_GRAVITY_FF"])
		self.assertIn("PITCH_MOTOR_DIR", macros.visible(MAIN, tests_def.T6.chips))

	def test_hold_result_and_hints_at_the_test_angle(self):
		rows = [(i * 0.01, {"pit": -0.25, "target": -0.20}) for i in range(300)]  # sags 0.05 rad
		s = next(x for x in tests_def.T6.steps if x.sid == "d_down")
		r = s.evaluate(rows, tests_def.Ctx(MAIN))
		self.assertEqual(r["code"], "sag")
		m = r["measured"]
		self.assertEqual((m["gravity_ff_cos"], m["gravity_ff_sin"], m["gravity_ff_source"]), (9850, -8260, "cos_sin"))
		self.assertEqual(m["gravity_ff_at_pit"], round(9850 * math.cos(-0.25) - 8260 * math.sin(-0.25)))
		self.assertTrue(r["table"][0].startswith("gravity feedforward where it held: PITCH_GRAVITY_FF_COS 9850 x "
			"cos(-0.250) + PITCH_GRAVITY_FF_SIN -8260 x sin(-0.250) = "))
		self.assertIn("before PITCH_MOTOR_DIR -1", r["table"][0])
		c = {"macros": {}, "m": m}
		a = rules.render(rules.match("T6", "d_down", "sag", c), c)
		self.assertIn("the gravity feedforward there is PITCH_GRAVITY_FF_COS 9850 x cos(-0.250)", a["text"])
		# more push up at pit < 0: raise COS, or make SIN more negative (sin(pit) < 0)
		self.assertIn("raise PITCH_GRAVITY_FF_COS (x cos = 0.97) or lower PITCH_GRAVITY_FF_SIN (x sin = -0.25)",
			a["text"])
		self.assertEqual(a["macros"][:3], ["PITCH_GRAVITY_FF_COS", "PITCH_GRAVITY_FF_SIN", "PITCH_GRAVITY_FF"])
		# sits high nose-up: less push there -> lower COS or lower SIN (sin > 0)
		up = [(i * 0.01, {"pit": 0.40, "target": 0.35}) for i in range(300)]
		r = next(x for x in tests_def.T6.steps if x.sid == "c_up").evaluate(up, tests_def.Ctx(MAIN))
		self.assertEqual(r["code"], "high")
		c = {"macros": {}, "m": r["measured"]}
		a = rules.render(rules.match("T6", "c_up", "high", c), c)
		self.assertIn("too much at this angle: lower PITCH_GRAVITY_FF_COS (x cos = 0.92) or lower "
			"PITCH_GRAVITY_FF_SIN (x sin = +0.39)", a["text"])
		# an old build: one term
		r = s.evaluate(rows, tests_def.Ctx(OLD))
		c = {"macros": {}, "m": r["measured"]}
		a = rules.render(rules.match("T6", "d_down", "sag", c), c)
		self.assertIn("PITCH_GRAVITY_FF 3000 x cos(-0.250) = 2907 counts (a build before #51: one term)", a["text"])
		self.assertEqual(r["table"][0], "gravity feedforward where it held: PITCH_GRAVITY_FF 3000 x cos(-0.250) = "
			"2907 counts (a build before #51: one term) (controller frame)")  # no PITCH_MOTOR_DIR in that build
		self.assertIn("raise PITCH_GRAVITY_FF (a build before #51", a["text"])
		self.assertNotIn("(not defined)", a["text"])

	def test_demo_plant_uses_both_terms(self):
		# the demo barrel is the robot's (9850 cos + -8260 sin): main's feedforward holds it at every angle
		self.assertEqual(demo.PITCH_PLANT_GRAVITY, (9850.0, -8260.0))
		for sid in ("b_level", "d_down"):
			r = hold(MAIN, sid)
			self.assertEqual(r["code"], "pass", (sid, r["text"]))
		# an old one-term build (3000 x cos) leaves most of it to the PID: it sags, and says so
		r = hold(OLD)
		self.assertEqual(r["code"], "sag", r["text"])
		self.assertEqual(r["measured"]["gravity_ff_source"], "old")
		# the demo firmware takes the old name as the cos term, like gimbal_control_task.c
		p = demo.DemoProbe(OLD)
		p.close()
		self.assertEqual((p.k["PITCH_GRAVITY_FF_COS"], p.k["PITCH_GRAVITY_FF_SIN"]), (3000, 0))
		p = demo.DemoProbe(NONE)
		p.close()
		self.assertEqual((p.k["PITCH_GRAVITY_FF_COS"], p.k["PITCH_GRAVITY_FF_SIN"]), (0, 0))
		p = demo.DemoProbe()  # no build: main's values
		p.close()
		self.assertEqual((p.k["PITCH_GRAVITY_FF_COS"], p.k["PITCH_GRAVITY_FF_SIN"]), (9850, -8260))


# ---------------------------------------------------------------------------
# 8. stick rates: REMOTE_*_SPEED x 70 rad/s (once per DR16 frame)
# ---------------------------------------------------------------------------
class TestStickRate(unittest.TestCase):
	def test_threshold_is_25_rads(self):
		self.assertEqual(th.DR16_FRAMES_PER_S, 70)
		self.assertEqual(th.T6_PITCH_RATE_HIGH, 2.5)
		self.assertAlmostEqual(th.T6_PITCH_SPEED_HIGH * 70, 2.5)
		self.assertAlmostEqual(tests_def.stick_rate(0.020), 1.4)
		self.assertAlmostEqual(tests_def.stick_rate(-0.043), 3.01)
		self.assertIsNone(tests_def.stick_rate(None))

	def test_warning(self):
		s = next(x for x in tests_def.T6.steps if x.sid == "b_level")
		self.assertEqual(s.warning(tests_def.Ctx(MAIN)), "")  # 0.020 x 70 = 1.4 rad/s
		w = lambda v: s.warning(tests_def.Ctx(macros.MacroSet(dict(MAIN.bodies, REMOTE_PITCH_SPEED=v), "t")))
		self.assertEqual(w("0.05"), "stick pitch rate is high: REMOTE_PITCH_SPEED 0.05 x 70 = 3.5 rad/s at full "
			"stick (> 2.5): use the mouse or a light touch")
		self.assertEqual(w("0.035"), "")  # 2.45 rad/s
		self.assertTrue(w("-0.036").startswith("stick pitch rate is high"))  # 2.52 rad/s, either sign
		self.assertEqual(w("0.008"), "")

	def test_config_window_shows_the_rates(self):
		lines = macros.config_lines(MAIN)
		self.assertIn("REMOTE_PITCH_SPEED 0.020 x 70 = 1.4 rad/s at full stick (once per DR16 frame, ~14 ms)", lines)
		self.assertIn("REMOTE_YAW_SPEED 0.043 x 70 = 3.0 rad/s at full stick (once per DR16 frame, ~14 ms)", lines)


# ---------------------------------------------------------------------------
# 9. chips: PITCH_MOTOR_DIR and YAW_D_LPF_TAU when present
# ---------------------------------------------------------------------------
class TestChips(unittest.TestCase):
	def test_new_chips_when_present(self):
		texts = [macros.chip_text(MAIN, c)[0] for c in macros.chips(MAIN)]
		self.assertIn("PITCH_MOTOR_DIR -1", texts)
		self.assertIn("YAW_D_LPF_TAU 0.02f", texts)
		texts = [macros.chip_text(NOV14, c)[0] for c in macros.chips(NOV14)]
		self.assertFalse(any(t.startswith(("PITCH_MOTOR_DIR", "YAW_D_LPF_TAU")) for t in texts))

	def test_build_options_read_on_off(self):
		self.assertEqual(MAIN.show("PITCH_ENC_LIMITS"), "off")
		self.assertEqual(MAIN.show("WHEELS_OMNI"), "on")
		self.assertEqual(tests_def.Ctx(MAIN).macro("CHASSIS_BENCH_LIMITS"), "off")
		self.assertEqual(MAIN.text("PITCH_ENC_LIMITS"), "(not defined)")  # History snapshots keep the raw text


# ---------------------------------------------------------------------------
# main's config: nothing the GUI shows reads "(not defined)"
# ---------------------------------------------------------------------------
class TestMainConfig(unittest.TestCase):
	@classmethod
	def setUpClass(cls):
		cls.ms = macros.from_source(REPO, "HEAD")
		if not cls.ms.bodies:
			raise unittest.SkipTest("no git checkout to read the config from")

	def test_every_watched_macro_is_in_main_or_known_optional(self):
		names = set(macros.WATCH) | set(macros.CHIPS) | set(macros.CHIPS_IF_DEFINED)
		for t in tests_def.TESTS:
			names |= set(t.chips)
		missing = sorted(n for n in names if not self.ms.defined(n) and n not in macros.FLAGS)
		self.assertEqual([n for n in missing if n not in macros.OPTIONAL], [])
		for n in ("PITCH_GRAVITY_FF_COS", "PITCH_GRAVITY_FF_SIN", "PITCH_MOTOR_DIR", "YAW_D_LPF_TAU", "REF_SILENT_MS",
				"REF_STUCK_MS", "REMOTE_PITCH_SPEED", "REMOTE_YAW_SPEED", "FEEDER_KD", "PITCH_MIN_ANG"):
			self.assertTrue(self.ms.defined(n), n)

	def test_nothing_shows_not_defined(self):
		ms = self.ms
		self.assertFalse([l for l in macros.config_lines(ms) if "(not defined)" in l])
		self.assertFalse([t for t in (macros.chip_text(ms, c)[0] for c in macros.chips(ms)) if "(not defined)" in t])
		for t in tests_def.TESTS:
			for n in macros.visible(ms, t.chips):
				self.assertNotIn("(not defined)", ms.show(n), (t.tid, n))
		self.assertEqual(macros.gravity_ff(ms)["source"], "cos_sin")
		self.assertEqual(tests_def.Ctx(ms).macro("PITCH_ENC_LIMITS"), "off")


# ---------------------------------------------------------------------------
# C. the baseline feed and the reset check run on every sample
# ---------------------------------------------------------------------------
@unittest.skipIf(_app_module() is None, "tkinter not available")
class TestBaselineFeed(unittest.TestCase):
	def make(self):
		app = _app_module()
		a = types.SimpleNamespace()
		a.loops = fw.loops(MAIN)
		a.base = Baseline(a.loops)
		a.baseline = a.base.values
		a.ages, a.ref_rows = collections.deque(), collections.deque()
		a.hist = history.History(tempfile.mkdtemp())
		a.hist.start_session()
		a.tune = _Rec()
		a.update_exprs = lambda: None
		a._baseline_settled = lambda settled, up: app.App._baseline_settled(a, settled, up)
		self.exprs = a.base.exprs()
		return a, app

	def sample(self, t, tick, ref=False):
		v = {e: 1.5 for e in self.exprs}
		v[fw.HEADER["tick"]] = tick
		if ref:
			v[fw.REF["rx"]] = 100
		return (t, v)

	def test_settles_in_normal_time_and_sees_a_reset_on_the_next_sample(self):
		a, app = self.make()
		t, tick, settled_at = 100.0, 30000, None
		for b in range(40):  # 1 s at 400 samples/s, 10 per pump batch; a referee row on every 10th
			batch = []
			for i in range(10):
				batch.append(self.sample(t, tick, ref=(i == 0)))
				t, tick = t + 0.0025, tick + 2.5
			app.App._baseline_feed(a, batch)
			if settled_at is None and not a.base.pending:
				settled_at = t - 100.0
		self.assertIsNotNone(settled_at, "no baseline within 1 s")
		self.assertLess(settled_at, th.BASELINE_STABLE_S + 0.1)  # ~0.5 s, not after REF_WINDOW_S (6 s)
		evs = a.hist.events()
		self.assertEqual(sorted(l for e in evs if e["type"] == "baseline" for l in e["loops"]), sorted(a.loops))
		# reset: uwTick goes back on the very next sample, the first one of a batch
		app.App._baseline_feed(a, [self.sample(t, 5), self.sample(t + 0.0025, 7.5)])
		resets = [e for e in a.hist.events() if e["type"] == "reset"]
		self.assertEqual(len(resets), 1)
		self.assertEqual(resets[0]["uptime_ms"], 5)  # seen on that sample, not on the batch's last
		self.assertEqual(a.base.pending, set(a.loops))
		self.assertEqual(a.tune.calls.count("on_baseline"), 2)  # the settle, then the reset
		# the referee strip is still pruned to its window
		self.assertTrue(all(r[0] >= t - th.REF_WINDOW_S for r in a.ref_rows))

	def test_every_sample_of_a_batch_is_fed(self):
		a, app = self.make()
		fed = []
		real = a.base.feed
		a.base.feed = lambda t, v: (fed.append(t), real(t, v))[1]
		app.App._baseline_feed(a, [self.sample(1.0 + i * 0.0025, 1000 + i) for i in range(10)])
		self.assertEqual(len(fed), 10)


if __name__ == "__main__":
	unittest.main()
