"""Bench GUI v3, T8 spin rate and power + the Tune spin loop: the power estimate, the chassis rates, the steady-window
picker, the YAW_REL_SIGN and suggested-cap rules, the actions, and a full T8 run on the demo board.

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
from benchlib import board as bd  # noqa: E402
from benchlib import fw, history, macros, spin, tests_def  # noqa: E402
from benchlib.baseline import Baseline  # noqa: E402
from benchlib.tune import c_float, define_lines, rads_text, traces  # noqa: E402
from test_14nov import NOV14  # noqa: E402
from test_bench3 import CFG, FakeDemo  # noqa: E402

# main's omni build with darknus_2026_spin.h and the 14 Nov gains
MAIN = macros.MacroSet(dict(NOV14.bodies, YAWRPM_KP="10000", CHASSIS_KP="6.0", CHASSIS_KI="1", CHASSIS_MAX_CURRENT="4000",
	SPIN_RATE_MAX="0.20f", SPIN_DIRECTION="1", YAW_REL_SIGN="1", YAW_FF_GAIN="0.0f"), "test")
G = 3591 / 187
W = 2 * math.pi / 60


def run_t8(ms=MAIN, toggles=None, sids=None, meter=False, has_var=True):
	"""Run T8 steps on the demo board like "Demo: act it out": play the step's script, capture from its demo_lead to the
	end (capture_s, or the script's last change + 1 s, as the Tests tab's Stop). meter: type the demo's watt meter
	(read 7 s in) into each b step. -> ({sid: result}, probe)."""
	p = FakeDemo(ms)
	p.toggles.update(toggles or {})
	b = bd.Board(p, p.syms)
	ctx = tests_def.Ctx(ms, has_expr=lambda e: has_var)
	keys = tests_def.T8.keys(ctx)
	results = {}
	for s in tests_def.T8.steps:
		if sids is not None and s.sid not in sids:
			continue
		if s.kind == "summary":
			results[s.sid] = s.evaluate(results, ctx)
			continue
		script = s.demo_script(ctx)
		p.play(script)
		end = s.capture_s + s.demo_lead if s.capture_s else max(t for t, _ in script) + 1.0
		rows, t, reading = [], 0.0, None
		for i in range(int(end / 0.002)):
			p.step(0.002)
			if i % 2 == 0 and t >= s.demo_lead:
				vals = b.read(list(keys.values()))
				rows.append((t, {k: vals.get(e) for k, e in keys.items()}))
			if reading is None and t >= 7.0:
				reading = p.state["p_meter"]
			t += 0.002
		ctx.fields = {tests_def.METER_FIELD: "%.1f" % reading} if meter and s.sid.startswith("b_") else {}
		results[s.sid] = s.evaluate(rows, ctx)
	return results, p


# ---------------------------------------------------------------------------
# the power estimate
# ---------------------------------------------------------------------------
class TestPowerEstimate(unittest.TestCase):
	def test_constants(self):
		self.assertAlmostEqual(spin.amps(16384), 20.0)
		self.assertAlmostEqual(spin.amps(-8192), -10.0)
		self.assertAlmostEqual(th.KT_ROTOR, 0.38 / 19.2)
		self.assertEqual((th.K_CU, th.P0), (0.3, 2.0))

	def test_one_wheel(self):
		# 1638.4 counts = 2 A at 3000 rpm: 0.38 / 19.2 x 2 x 314.16 + 0.3 x 4
		p = spin.wheel_power(1638.4, 3000)
		self.assertAlmostEqual(p, 0.38 / 19.2 * 2.0 * 3000 * W + 0.3 * 4.0, places=9)
		self.assertAlmostEqual(p, 13.6355, places=4)
		# the same current against the speed (braking): no mechanical term, only the copper loss
		self.assertAlmostEqual(spin.wheel_power(-1638.4, 3000), 1.2, places=9)
		self.assertAlmostEqual(spin.wheel_power(1638.4, -3000), 1.2, places=9)
		self.assertAlmostEqual(spin.wheel_power(-1638.4, -3000), p, places=9)
		self.assertAlmostEqual(spin.wheel_power(0, 5000), 0.0)
		self.assertIsNone(spin.wheel_power(None, 100))

	def test_chassis(self):
		outs, rpms = [1638.4, 1638.4, -1638.4, 0], [3000, 3000, -3000, 0]
		one = spin.wheel_power(1638.4, 3000)
		self.assertAlmostEqual(spin.p_est(outs, rpms), 3 * one + 4 * 2.0, places=9)  # sum P_i + 4 x P0
		self.assertAlmostEqual(spin.p_est([0] * 4, [0] * 4), 8.0)
		self.assertIsNone(spin.p_est([1, 2, None, 4], [0] * 4))  # a wheel not read: no estimate

	def test_fit_p0(self):
		# meter = sum P_i + 4 x 3.0 on two steps: the fit gives back 3.0
		pe = [20.0, 50.0]  # P_est with P0 = 2.0: wheels 12 and 42 W
		meter = [12.0 + 12.0, 42.0 + 12.0]
		self.assertAlmostEqual(spin.fit_p0(list(zip(meter, pe))), 3.0)
		# noisy readings: least squares = the mean residual / 4
		self.assertAlmostEqual(spin.fit_p0([(25.0, 20.0), (55.0, 50.0)]), (13.0 + 13.0) / 2 / 4)
		self.assertIsNone(spin.fit_p0([(None, 20.0)]))


# ---------------------------------------------------------------------------
# rates
# ---------------------------------------------------------------------------
class TestRates(unittest.TestCase):
	def test_factor_and_wheel_rate(self):
		geo = spin.Geometry(MAIN)
		self.assertAlmostEqual(geo.factor, 7.25, places=2)
		self.assertAlmostEqual(geo.cmd(0.6), 0.6 * geo.factor)
		# every wheel at the cap's target: wheel rate = commanded rate
		rpm = 0.6 * geo.signs["FR"] * MAIN.value("FR_YAW_MULT") * 8353
		self.assertAlmostEqual(geo.wheel({w: rpm for w in fw.WHEELS}), geo.cmd(0.6), places=6)
		# rpm x sign(YAW_MULT) / CHASSIS_GEARBOX / 60 x WHEEL_CIRC / OMNI_R, cm over cm
		self.assertAlmostEqual(geo.wheel({w: 1000 for w in fw.WHEELS}), 1000 / G / 60 * (math.pi * 15.4) / 21.8,
			places=6)
		self.assertIsNone(geo.wheel({w: None for w in fw.WHEELS}))
		self.assertIsNone(spin.Geometry(None).wheel({"FR": 1000}))  # no OMNI_R: no wheel rate

	def test_sign_of_yaw_mult(self):
		neg = macros.MacroSet(dict(MAIN.bodies, FR_YAW_MULT="(-OMNI_K)", FL_YAW_MULT="(-OMNI_K)", BL_YAW_MULT="(-OMNI_K)",
			BR_YAW_MULT="(-OMNI_K)"), "t")
		geo = spin.Geometry(neg)
		self.assertAlmostEqual(geo.wheel({w: -1000 for w in fw.WHEELS}), spin.Geometry(MAIN).wheel(
			{w: 1000 for w in fw.WHEELS}))

	def test_derive_one_sample(self):
		geo = spin.Geometry(MAIN)
		v = {"act_yaw": 0.4, "dbg.omega_c_filt": 2.8, "dbg.heading_err": 0.2, "cap": 0.4}
		v.update({w + ".rpm": 1500 for w in fw.WHEELS})
		v.update({w + ".out": 400 for w in fw.WHEELS})
		d = spin.derive(v, geo)
		self.assertAlmostEqual(d["cmd"], 0.4 * geo.factor)
		self.assertEqual((d["gyro"], d["heading"], d["cap"]), (2.8, 0.2, 0.4))
		self.assertAlmostEqual(d["p_est"], 4 * spin.wheel_power(400, 1500) + 8.0)


# ---------------------------------------------------------------------------
# the steady window
# ---------------------------------------------------------------------------
def act_rows(profile, dt=0.01):
	"""profile: [(seconds, act_yaw or f(t))] pieces -> rows with act_yaw only."""
	rows, t = [], 0.0
	for dur, a in profile:
		for _ in range(int(round(dur / dt))):
			rows.append((t, {"act_yaw": a(t) if callable(a) else a}))
			t += dt
	return rows


class TestSteadyWindow(unittest.TestCase):
	def test_last_5_s_of_the_hold(self):
		rows = act_rows([(1.0, 0.0), (0.5, lambda t: (t - 1.0) * 1.2), (8.5, 0.6), (1.0, 0.0)])
		win, longest = spin.steady_window(rows, 0.6)
		self.assertAlmostEqual(win[1], 9.99, places=2)  # the last sample at the cap
		self.assertAlmostEqual(win[1] - win[0], th.T8_STEADY_S)
		self.assertGreater(longest, 8.4)

	def test_within_2_percent_and_the_sign(self):
		self.assertIsNotNone(spin.steady_window(act_rows([(6.0, 0.6 * 1.019)]), 0.6)[0])
		self.assertIsNone(spin.steady_window(act_rows([(6.0, 0.6 * 1.021)]), 0.6)[0])
		self.assertIsNone(spin.steady_window(act_rows([(6.0, 0.6 * 0.979)]), 0.6)[0])
		# SPIN_DIRECTION -1: act_yaw is negative at the cap
		self.assertIsNotNone(spin.steady_window(act_rows([(6.0, -0.6)]), 0.6)[0])

	def test_too_short_and_the_longest_run(self):
		win, longest = spin.steady_window(act_rows([(4.0, 0.6), (1.0, 0.3), (3.0, 0.6)]), 0.6)
		self.assertIsNone(win)
		self.assertAlmostEqual(longest, 3.99, places=2)

	def test_the_last_run_that_is_long_enough(self):
		# two long runs: the later one; a short run after it doesn't count
		rows = act_rows([(6.0, 0.6), (1.0, 0.0), (7.0, 0.6), (1.0, 0.0), (2.0, 0.6)])
		win, _ = spin.steady_window(rows, 0.6)
		self.assertAlmostEqual(win[1], 13.99, places=2)

	def test_a_gap_or_an_unread_sample_ends_a_run(self):
		rows = act_rows([(3.0, 0.6)])
		rows += [(t + 3.5, v) for t, v in act_rows([(3.0, 0.6)])]  # 0.5 s without samples
		self.assertIsNone(spin.steady_window(rows, 0.6)[0])
		rows = act_rows([(3.0, 0.6)]) + [(3.0, {"act_yaw": None})] + [(t + 3.01, v) for t, v in act_rows([(3.0, 0.6)])]
		self.assertIsNone(spin.steady_window(rows, 0.6)[0])

	def test_no_cap(self):
		self.assertEqual(spin.steady_window(act_rows([(6.0, 0.6)]), None), (None, 0.0))


# ---------------------------------------------------------------------------
# YAW_REL_SIGN and the suggested cap
# ---------------------------------------------------------------------------
class TestRules(unittest.TestCase):
	def test_yaw_rel_sign(self):
		self.assertEqual(spin.yaw_rel_sign([(0.2, -1.4), (0.4, -2.8), (0.6, -4.2)]), ("flip", 3, 3))
		self.assertEqual(spin.yaw_rel_sign([(0.2, 1.4), (0.4, 2.8)]), ("ok", 0, 2))
		self.assertEqual(spin.yaw_rel_sign([(0.2, 1.4), (0.4, -2.8)]), ("ok", 1, 2))  # not every step: no flip
		# too slow to say anything: left out
		self.assertEqual(spin.yaw_rel_sign([(0.02, -0.1)]), ("unknown", 0, 0))
		self.assertEqual(spin.yaw_rel_sign([(0.02, -0.1), (0.4, -2.8)]), ("flip", 1, 1))
		# SPIN_DIRECTION -1: act_yaw is already negative (rate x SPIN_DIRECTION), CW, and so is omega_c: OK
		self.assertEqual(spin.yaw_rel_sign([(-0.2, -1.4), (-0.4, -2.8)])[0], "ok")
		self.assertEqual(spin.yaw_rel_sign([(-0.2, 1.4), (-0.4, 2.8)])[0], "flip")

	def test_suggested_cap(self):
		steps = [(0.2, 9.7), (0.4, 15.4), (0.6, 26.2), (0.8, 43.2), (1.0, 67.3)]
		self.assertEqual(spin.suggest_cap(steps), 0.6)
		self.assertEqual(spin.suggest_cap(steps, budget=43.2), 0.8)  # at the budget counts
		self.assertEqual(spin.suggest_cap([(0.4, 15.0), (0.2, 50.0)]), 0.4)  # by P_est, not by order
		self.assertIsNone(spin.suggest_cap([(0.2, 36.0)]))
		self.assertIsNone(spin.suggest_cap([(0.2, None)]))
		self.assertEqual(th.T8_P_BUDGET, 35.0)
		self.assertEqual(th.T8_P_LIMIT, 45.0)

	def _summary(self, steps, ms=MAIN):
		res = {}
		for cap, p, act, gyro in steps:
			res[tests_def.b_sid(cap)] = tests_def.R("pass", "pass", "", {"cap": cap, "p_est_w": p, "act_yaw_mean": act,
				"gyro_rads": gyro, "cmd_rads": cap * 7.25, "cmd_revs": 1, "wheel_rads": 1, "ratio": 1,
				"droop_pct_mean": 1, "heading_mean": 0.1, "heading_pp": 0.1, "maxout_pct_max": 0, "temp_max": 30})
		return tests_def._summary(res, tests_def.Ctx(ms))

	def test_paste_ready_lines(self):
		r = self._summary([(0.2, 9.7, 0.2, 1.4), (0.4, 15.4, 0.4, 2.8), (0.6, 26.2, 0.6, 4.3), (0.8, 43.2, 0.8, 5.7)])
		self.assertEqual(r["status"], "info")
		self.assertEqual(r["measured"]["suggest_SPIN_RATE_MAX"], 0.6)
		line = next(l for l in r["table"] if "#define SPIN_RATE_MAX" in l)
		self.assertEqual(line.split()[:3], ["#define", "SPIN_RATE_MAX", "0.60f"])
		self.assertIn("ESTIMATE", line)
		self.assertTrue(any("YAW_REL_SIGN 1: sign OK" in l for l in r["table"]))
		self.assertFalse(any("#define YAW_REL_SIGN" in l for l in r["table"]))
		# opposite on every step: flip the flashed sign
		r = self._summary([(0.2, 9.7, 0.2, -1.4), (0.4, 15.4, 0.4, -2.8)])
		line = next(l for l in r["table"] if "#define YAW_REL_SIGN" in l)
		self.assertEqual(line.split()[:3], ["#define", "YAW_REL_SIGN", "-1"])
		r = self._summary([(0.2, 9.7, 0.2, -1.4)], ms=macros.MacroSet(dict(MAIN.bodies, YAW_REL_SIGN="-1"), "t"))
		self.assertEqual(next(l for l in r["table"] if "#define YAW_REL_SIGN" in l).split()[2], "1")
		# nothing under the budget: no #define, say how low it would have to go
		r = self._summary([(0.4, 40.0, 0.4, 2.8)])
		self.assertIsNone(r["measured"]["suggest_SPIN_RATE_MAX"])
		self.assertFalse(any("#define SPIN_RATE_MAX" in l for l in r["table"]))
		# no steady step at all
		r = tests_def._summary({}, tests_def.Ctx(MAIN))
		self.assertEqual((r["status"], r["code"]), ("warn", "no_data"))

	def test_actions(self):
		ctx = {"macros": dict(CFG, CHASSIS_MAX_CURRENT="4000", CHASSIS_KI="1", YAW_FF_GAIN="0.0f"), "board_ok": True,
			"live": {}}
		m = {"cap": 0.8, "maxout_wheels": "FR,BL", "maxout_pct_max": 12.5, "ratio": 0.8, "droop_pct_mean": 20.0,
			"wheel_ki": 1.0, "heading_mean": 0.9, "heading_pp": 0.2, "p_est_w": 50.0}
		steps = {"b_080": {"status": "warn", "code": "current_limited", "codes": ["current_limited", "droop", "heading"],
			"measured": m}, "b_020": {"status": "pass", "code": "pass", "measured": {}}}
		acts = {a["id"]: a for a in rules.actions_for("T8", steps, ctx)}
		self.assertEqual(sorted(acts), ["T8.current_limited", "T8.droop", "T8.heading"])
		self.assertIn("current-limited", acts["T8.current_limited"]["text"])
		self.assertIn("FR,BL at max_out 12.5 %", acts["T8.current_limited"]["text"])
		self.assertIn("droop: raise CHASSIS_KI", acts["T8.droop"]["text"])
		self.assertIn("0.8 (< 0.85", acts["T8.droop"]["text"])
		self.assertTrue(acts["T8.droop"]["live"])
		self.assertIn("gimbal can't hold heading: fit YAW_FF before going faster", acts["T8.heading"]["text"])
		# a step without "codes" still matches on its code
		one = rules.actions_for("T8", {"b_100": {"code": "droop", "measured": m}}, ctx)
		self.assertEqual([a["id"] for a in one], ["T8.droop"])
		for c in th.T8_CAPS:
			for code in ("current_limited", "droop", "heading"):
				self.assertIsNotNone(rules.match("T8", tests_def.b_sid(c), code, ctx))

	def test_history_opens_one_action_per_code(self):
		h = history.History(tempfile.mkdtemp())
		h.start_session()
		steps = {"b_100": {"status": "warn", "code": "current_limited", "codes": ["current_limited", "droop"],
			"measured": {"cap": 1.0, "ratio": 0.5}}}
		_, opened, _ = history.record_test_result(h, "T8", "partial", steps, {"CHASSIS_KI": "1"},
			{"macros": {"CHASSIS_KI": "1"}, "board_ok": True, "live": {}})
		self.assertEqual(sorted(u.split("@")[0] for u in opened), ["T8.current_limited", "T8.droop"])
		self.assertIn("T8", history.TESTS)


# ---------------------------------------------------------------------------
# the spin loop (Tune) and the build
# ---------------------------------------------------------------------------
class TestSpinLoop(unittest.TestCase):
	def test_loop_with_and_without_s1(self):
		lp = fw.loops(MAIN)["spin"]
		self.assertEqual(lp.fields, ["g_spin_rate_max"])
		self.assertEqual(lp.exprs("g_spin_rate_max"), ["g_spin_rate_max"])
		self.assertEqual(lp.macros["g_spin_rate_max"], "SPIN_RATE_MAX")
		self.assertIn("spin", fw.LOOP_ORDER)
		old = fw.loops(MAIN, has_expr=lambda e: e != "g_spin_rate_max")["spin"]
		self.assertEqual(old.fields, [])  # SPIN_RATE_MAX read-only
		self.assertEqual(fw.loops(MAIN)["wheels"].fields, fw.GAIN_FIELDS)
		# every signal the brief lists is recorded
		sig = set(lp.signals.values())
		for e in ["act_yaw", "g_spin_rate_max", "imu_heading.yaw", "ref_power_data.buffer_energy",
				"ref_robot_data.chassis_power_limit"] + ["spin_dbg." + f for f in spin.DBG]:
			self.assertIn(e, sig)
		for w, i in fw.wheel_index(MAIN).items():
			for f in ("raw_data.rpm", "rpm_pid.error[0]", "rpm_pid.output", "raw_data.temp"):
				self.assertIn("chassis_wheel[%d].%s" % (i, f), sig)

	def test_baseline_and_revert_like_a_gain(self):
		loops = fw.loops(MAIN)
		b = Baseline(loops)
		self.assertIn("spin", b.pending)
		self.assertIn("g_spin_rate_max", b.exprs())
		vals = {e: 1.0 for e in b.exprs()}
		vals.update({fw.HEADER["tick"]: 10000, "g_spin_rate_max": 0.2})
		b.feed(0.0, vals)
		b.feed(0.6, dict(vals, uwTick=10600))
		self.assertEqual(b.values["spin.g_spin_rate_max"], [0.2])
		old = fw.loops(MAIN, has_expr=lambda e: e != "g_spin_rate_max")
		self.assertNotIn("spin", Baseline(old).pending)  # nothing to take, nothing to wait for

	def test_define_line_is_a_float_literal(self):
		lp = fw.loops(MAIN)["spin"]
		self.assertEqual(define_lines(lp, {"g_spin_rate_max": 0.6})[0].split(), ["#define", "SPIN_RATE_MAX", "0.6f"])
		self.assertEqual(c_float(1.0), "1.0f")
		self.assertEqual(c_float(0.65), "0.65f")
		self.assertEqual(rads_text(0.6, 7.25), "= 4.35 rad/s (0.69 rev/s)")
		self.assertEqual(rads_text(None, 7.25), "")

	def test_tune_traces(self):
		geo = spin.Geometry(MAIN)
		labs, axis, fn, ml = traces("spin", None, geo=geo)
		self.assertEqual(axis, {"heading rad": "R"})
		v = {"act_yaw": 0.6, "dbg.omega_c_filt": 4.2, "dbg.heading_err": 0.4}
		v.update({w + ".rpm": 2200 for w in fw.WHEELS})
		v.update({w + ".out": 750 for w in fw.WHEELS})
		out = fn(v)
		self.assertAlmostEqual(out["cmd rad/s"], 0.6 * geo.factor)
		self.assertEqual(out["gyro rad/s"], 4.2)
		self.assertAlmostEqual(out["P_est W/10"], spin.derive(v, geo)["p_est"] / 10)
		self.assertEqual(out["heading rad"], 0.4)

	def test_tune_numbers_over_the_last_3_s(self):
		geo = spin.Geometry(MAIN)
		rows = []
		for i in range(300):
			v = {"act_yaw": 0.6, "dbg.omega_c_filt": 4.2, "dbg.heading_err": 0.4 + (0.05 if i % 2 else -0.05)}
			v.update({w + ".rpm": 2200 for w in fw.WHEELS})
			v.update({w + ".err": 58 for w in fw.WHEELS})
			v.update({w + ".out": 750 for w in fw.WHEELS})
			rows.append((i * 0.01, v))
		m = spin.tune_numbers(rows, geo)
		self.assertAlmostEqual(m["ratio"], round(geo.wheel({"FR": 2200}) / geo.cmd(0.6), 3))
		self.assertAlmostEqual(m["droop_pct_mean"], round(58 / 2258 * 100, 1))
		self.assertAlmostEqual(m["heading_mean"], 0.4)
		self.assertAlmostEqual(m["heading_pp"], 0.1)

	def test_watched_and_chips(self):
		for n in ("SPIN_RATE_MAX", "SPIN_DIRECTION", "YAW_REL_SIGN", "YAW_FF_GAIN"):
			self.assertIn(n, macros.WATCH)
		self.assertIn("YAW_FF_ENABLE", macros.FLAGS)
		self.assertEqual(tests_def.T8.chips, ["SPIN_RATE_MAX", "SPIN_DIRECTION", "YAW_REL_SIGN", "CHASSIS_KP",
			"CHASSIS_KI", "CHASSIS_MAX_CURRENT", "OMNI_R", "WHEEL_CIRC"])
		self.assertIs(tests_def.BY_ID["T8"], tests_def.T8)


# ---------------------------------------------------------------------------
# the demo board's spin plant
# ---------------------------------------------------------------------------
class TestDemoSpin(unittest.TestCase):
	def run_board(self, p, seconds, script=()):
		p.play(list(script))
		for _ in range(int(seconds / 0.002)):
			p.step(0.002)

	def test_q_latches_e_stops_and_the_cap_is_writable(self):
		p = FakeDemo(MAIN)
		b = bd.Board(p, p.syms)
		self.assertAlmostEqual(b.read(["g_spin_rate_max"])["g_spin_rate_max"], 0.2, places=6)
		b.write("g_spin_rate_max", 0.5)  # the Tune tab's write
		self.run_board(p, 2.0, [(0, {"rsw": 2, "mode": 1, "keys": []}), (0.1, {"keys": ["Q"]}), (0.3, {"keys": []})])
		self.assertAlmostEqual(p.get("act_yaw"), 0.5, places=3)  # still spinning after Q is released
		self.assertEqual(p.get("spin_dbg.spin_active"), 1)
		self.run_board(p, 1.0, [(0, {"keys": ["E"]}), (0.1, {"keys": []})])
		self.assertEqual(p.get("spin_dbg.spin_active"), 0)

	def test_ramp_up_and_brake(self):
		p = FakeDemo(MAIN)
		p.set("g_spin_rate_max", 1.0)
		self.run_board(p, 0.5, [(0, {"rsw": 2, "mode": 1, "keys": ["Q"]})])
		self.assertAlmostEqual(p.get("act_yaw"), 1.2 * 0.5, delta=0.02)  # SPIN_ACCELERATION 1.2 /s

	def test_dial_needs_arming_and_left_switch_down(self):
		p = FakeDemo(MAIN)
		self.run_board(p, 0.3, [(0, {"rsw": 2, "mode": 2, "lsw": 2, "side_dial": 660})])  # turned before it was centred
		self.assertEqual(p.get("spin_dbg.spin_active"), 0)
		self.run_board(p, 1.0, [(0, {"side_dial": 0}), (0.1, {"side_dial": 660})])
		self.assertAlmostEqual(p.get("act_yaw"), 0.2, places=3)  # full dial = the cap
		self.run_board(p, 0.3, [(0, {"lsw": 3})])
		self.assertEqual(p.get("spin_dbg.spin_active"), 0)

	def test_gyro_sign_toggle_and_heading(self):
		for wrong in (False, True):
			p = FakeDemo(MAIN)
			p.toggles["yaw_rel_sign_wrong"] = wrong
			p.set("g_spin_rate_max", 0.6)
			self.run_board(p, 4.0, [(0, {"rsw": 2, "mode": 1, "keys": ["Q"]})])
			w = p.get("spin_dbg.omega_c_filt")
			self.assertAlmostEqual(abs(w), 0.6 * 7.25, delta=0.25)
			self.assertEqual(w < 0, wrong)
			# 960 x omega_c / YAWRPM_KP, plus the ripple
			self.assertAlmostEqual(p.get("spin_dbg.heading_err"), 960 * 4.3 / 10000, delta=0.12)

	def test_droop_grows_with_speed(self):
		ms = macros.MacroSet(dict(MAIN.bodies, CHASSIS_KI="0"), "t")  # P only: droop = I_hold / KP
		droop = []
		for cap in (0.2, 1.0):
			p = FakeDemo(ms)
			p.set("g_spin_rate_max", cap)
			self.run_board(p, 4.0, [(0, {"rsw": 2, "mode": 1, "keys": ["Q"]})])
			err = rpm = 0.0
			for _ in range(500):  # the mean over 1 s: one sample is too noisy
				p.step(0.002)
				for i in range(4):
					err += p.get("chassis_wheel[%d].rpm_pid.error[0]" % i)
					rpm += p.get("chassis_wheel[%d].raw_data.rpm" % i)
			droop.append(err / (err + rpm))
		self.assertGreater(droop[0], 0.02)
		self.assertGreater(droop[1], droop[0] + 0.01)

	def test_demo_scripts_start_from_rest(self):
		# T8 a and c flick the right switch UP and DOWN first: after a spin, chassis follow would still be turning
		p = FakeDemo(MAIN)
		self.run_board(p, 3.0, [(0, {"rsw": 2, "mode": 1, "keys": ["Q"]}), (0.2, {"keys": []}),
			(2.0, {"keys": ["E"]}), (2.2, {"keys": []})])
		ctx = tests_def.Ctx(MAIN)
		a = tests_def.T8.steps[0]
		self.run_board(p, a.demo_lead, a.demo_script(ctx))
		self.assertLess(abs(p.get("act_yaw")), th.T8_SPIN_ON)
		self.assertEqual(p.get("spin_dbg.spin_active"), 0)
		self.assertEqual(p.get("g_remote_cmd.right_switch"), 2)


# ---------------------------------------------------------------------------
# a full T8 on the demo board
# ---------------------------------------------------------------------------
class TestT8OnDemo(unittest.TestCase):
	@classmethod
	def setUpClass(cls):
		cls.r, cls.p = run_t8(meter=True)

	def test_every_step(self):
		r = self.r
		self.assertEqual([s.sid for s in tests_def.T8.steps], ["a_idle", "b_020", "b_040", "b_060", "b_080", "b_100",
			"c_spinup", "d_result"])
		self.assertEqual(r["a_idle"]["code"], "idle")
		self.assertAlmostEqual(r["a_idle"]["measured"]["p_est_w"], 8.0, delta=0.5)
		for c in th.T8_CAPS:
			m = r[tests_def.b_sid(c)]["measured"]
			self.assertAlmostEqual(m["cap"], c, places=5)
			self.assertAlmostEqual(m["cmd_rads"], c * 7.25, delta=0.01)
			self.assertGreater(m["ratio"], th.T8_RATIO_LOW)
			self.assertAlmostEqual(m["gyro_rads"], m["wheel_rads"], delta=0.1)
			self.assertEqual(m["window_s"], th.T8_STEADY_S)
			self.assertTrue(m["ref_power_live"] and m["ref_robot_live"])
			self.assertEqual(m["p_lim_w"], 45)
			self.assertIn("meter_w", m)
		pe = [r[tests_def.b_sid(c)]["measured"]["p_est_w"] for c in th.T8_CAPS]
		self.assertEqual(pe, sorted(pe))  # more power the faster it spins
		# main's YAWRPM_KP holds the heading up to 0.8; at 1.0 the p-p is over 0.3
		self.assertEqual([r[tests_def.b_sid(c)]["status"] for c in th.T8_CAPS], ["pass"] * 4 + ["warn"])
		self.assertEqual(r["b_100"]["codes"], ["heading"])
		c = r["c_spinup"]
		self.assertEqual(c["code"], "measured")
		self.assertAlmostEqual(c["measured"]["cap"], th.T8_DEMO_SPINUP_CAP, places=5)
		self.assertAlmostEqual(c["measured"]["t95_cmd_s"], 0.95 * 0.6 / 1.2, delta=0.05)  # the SPIN_ACCELERATION ramp
		self.assertGreaterEqual(c["measured"]["t95_wheel_s"], c["measured"]["t95_cmd_s"])
		self.assertEqual(c["measured"]["p_lim_source"], "0x0201 chassis_power_limit")

	def test_result_table(self):
		d = self.r["d_result"]
		self.assertEqual((d["status"], d["code"]), ("info", "summary"))
		self.assertEqual(d["measured"]["suggest_SPIN_RATE_MAX"], 0.6)
		self.assertEqual(d["measured"]["yaw_rel_sign"], "ok")
		self.assertAlmostEqual(d["measured"]["p0_fit_w"], 2.6, delta=0.4)  # the demo meter's P0
		t = "\n".join(d["table"])
		self.assertIn("#define SPIN_RATE_MAX\t\t\t0.60f\t// ESTIMATE", t)
		self.assertIn("least-squares P0", t)
		self.assertEqual(sum(1 for l in d["table"] if l.startswith("b_")), len(th.T8_CAPS))
		self.assertLessEqual(max(len(l.expandtabs(8)) for l in d["table"]), 120)  # fits the Tests tab's text box

	def test_wrong_yaw_rel_sign(self):
		r, _ = run_t8(toggles={"yaw_rel_sign_wrong": True}, sids={"b_020", "b_060", "d_result"})
		d = r["d_result"]
		self.assertEqual(d["measured"]["yaw_rel_sign"], "flip")
		self.assertTrue(any(l.split()[:3] == ["#define", "YAW_REL_SIGN", "-1"] for l in d["table"]))

	def test_current_limited_wheels(self):
		r, _ = run_t8(toggles={"current_limited": True}, sids={"b_080"})
		self.assertEqual(r["b_080"]["codes"], ["current_limited", "droop"])
		self.assertEqual(r["b_080"]["status"], "warn")

	def test_build_without_s1(self):
		# g_spin_rate_max isn't read: b analyses at its own cap, and the firmware's SPIN_RATE_MAX caps the spin
		ctx = tests_def.Ctx(MAIN, has_expr=lambda e: e != "g_spin_rate_max")
		self.assertFalse(ctx.spin_var)
		s = next(x for x in tests_def.T8.steps if x.sid == "b_040")
		self.assertIn("no g_spin_rate_max", s.warning(ctx))
		rows = [(i * 0.01, {"act_yaw": 0.2}) for i in range(900)]
		r = s.evaluate(rows, ctx)
		self.assertEqual(r["code"], "no_steady")
		self.assertIn("SPIN_RATE_MAX 0.20f", r["text"])
		self.assertIn("0.40", r["text"])
		self.assertEqual(s.warning(tests_def.Ctx(MAIN, has_expr=lambda e: True)), "")


if __name__ == "__main__":
	unittest.main()
