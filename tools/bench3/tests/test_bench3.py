"""py -m unittest discover -s tools/bench3/tests   (or, from tools/bench3: py -m unittest)"""
import json
import math
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import rules  # noqa: E402
from benchlib import analysis as an  # noqa: E402
from benchlib import board as bd  # noqa: E402
from benchlib.baseline import Baseline  # noqa: E402
from benchlib import demo, fw, history, macros, tests_def  # noqa: E402
from benchlib.probe import FakeProbe  # noqa: E402
from benchlib.symbols import SymbolError  # noqa: E402
from benchlib.tune import define_lines  # noqa: E402

CFG = {"MAX_SPEED": "0.34", "CHASSIS_MAX_CURRENT": "4000", "MECANUM_45_HAND": "MECANUM_45_HAND_A",
	"FEEDER_INVERT": "1", "YAW_CENTER": "2690", "PITCH_GRAVITY_FF": "(not defined)", "CHASSIS_BENCH_LIMITS": "(not defined)",
	"FR_VY_MULT": "MECANUM_45_T", "FL_VY_MULT": "0", "BL_VY_MULT": "(-MECANUM_45_T)", "BR_VY_MULT": "0",
	"FR_VX_MULT": "0", "FL_VX_MULT": "(-MECANUM_45_T)", "BL_VX_MULT": "0", "BR_VX_MULT": "MECANUM_45_T",
	"FR_YAW_MULT": "MECANUM_45_K", "FL_YAW_MULT": "MECANUM_45_K", "BL_YAW_MULT": "MECANUM_45_K",
	"BR_YAW_MULT": "MECANUM_45_K", "FRICTION_INVERT": "-1", "PITCHRPM_KP": "20000", "PITCHRPM_KD": "0",
	"CHASSIS_KP": "6.0"}


OMNI_CFG = dict(CFG, WHEELS_OMNI="(defined)", MECANUM_45_HAND="(not defined)", OMNI_R="21.8f",
	FR_VY_MULT="OMNI_T", FL_VY_MULT="(-OMNI_T)", BL_VY_MULT="(-OMNI_T)", BR_VY_MULT="OMNI_T",
	FR_VX_MULT="OMNI_T", FL_VX_MULT="OMNI_T", BL_VX_MULT="(-OMNI_T)", BR_VX_MULT="(-OMNI_T)",
	FR_YAW_MULT="OMNI_K", FL_YAW_MULT="OMNI_K", BL_YAW_MULT="OMNI_K", BR_YAW_MULT="OMNI_K",
	FR_MOTOR_ID="1", FL_MOTOR_ID="2", BL_MOTOR_ID="3", BR_MOTOR_ID="0")


class FakeDemo(demo.DemoProbe):
	"""DemoProbe without its simulation thread, already past its init."""

	def __init__(self, *a, **k):
		super().__init__(*a, **k)
		self.close()
		self.thread.join(1)
		self._init_ram()
		self._inited = True


class TestSymbolsAndWrites(unittest.TestCase):
	def setUp(self):
		self.p = FakeDemo()
		self.b = bd.Board(self.p, self.p.syms)

	def test_lookup(self):
		l = self.b.leaf("chassis_wheel[3].rpm_pid.kp")
		self.assertEqual((l.size, l.kind), (4, "f"))
		self.assertEqual(self.b.leaf("g_remote_cmd.right_switch").kind, "i")
		with self.assertRaises(SymbolError):
			self.b.leaf("no_such_thing")

	def test_plan_groups_and_reports_missing(self):
		ok, missing, blocks = self.b.plan(["chassis_wheel[0].rpm_pid.kp", "chassis_wheel[0].rpm_pid.ki", "nope"])
		self.assertEqual(len(ok), 2)
		self.assertIn("nope", missing)
		self.assertEqual(len(blocks), 1)

	def test_group_write_hits_every_instance(self):
		loops = fw.loops(None)
		wheels = loops["wheels"]
		for e in wheels.exprs("kp"):
			self.b.write(e, 9.5)
		vals = self.b.read(wheels.exprs("kp"))
		self.assertEqual(sorted(set(vals.values())), [9.5])
		self.assertEqual(len(vals), 4)
		# wheel index from *_MOTOR_ID: FR is chassis_wheel[3]
		self.assertEqual(wheels.instances[0], "chassis_wheel[3].rpm_pid")

	def test_int_write_and_read(self):
		self.b.write("g_remote_cmd.left_y", -321)
		self.assertEqual(self.b.read(["g_remote_cmd.left_y"])["g_remote_cmd.left_y"], -321)

	def test_write_changes_sim(self):
		self.b.write("chassis_wheel[3].rpm_pid.kp", 0.0)
		self.b.write("chassis_wheel[3].rpm_pid.kd", 0.0)
		self.p.rc.update({"rsw": 2, "left_y": 660})
		for _ in range(500):
			self.p.step(0.002)
		self.assertLess(abs(self.p.get("chassis_wheel[3].raw_data.rpm")), 200)  # kp 0, ki 0: nothing drives


class TestBaselineAndRemote(unittest.TestCase):
	def setUp(self):
		self.p = FakeDemo()
		self.b = bd.Board(self.p, self.p.syms)
		self.loops = fw.loops(None)
		self.base = Baseline(self.loops)
		self.ex = list(fw.HEADER.values()) + self.base.exprs()

	def run_board(self, seconds, t0=0.0, every=5):
		"""Step the demo board and feed the tracker like the sampler does. -> (events, settled loops, t)."""
		events, settled, t = [], [], t0
		for i in range(int(seconds / 0.002)):
			self.p.step(0.002)
			t += 0.002
			if i % every == 0:
				ev, s = self.base.feed(t, self.b.read(self.ex))
				events += [ev] if ev else []
				settled += s
		return events, settled, t

	def test_no_baseline_before_init_after_flash(self):
		_, settled, t = self.run_board(1.0)  # running board: settles from its real gains
		self.assertEqual(sorted(settled), sorted(self.loops))
		self.p.reset()  # Flash ELF
		self.base.restart("flash")
		events, settled, t = self.run_board(0.35, t)  # gains still 0 (init at 0.4 s)
		self.assertEqual(settled, [])
		self.assertEqual(self.base.values, {})
		self.assertEqual(self.b.read(["chassis_wheel[3].rpm_pid.kp"])["chassis_wheel[3].rpm_pid.kp"], 0.0)
		events, settled, t = self.run_board(1.0, t)
		self.assertIn("wheels", settled)
		self.assertEqual(self.base.values["wheels.kp"][0], self.p.k["CHASSIS_KP"])
		self.assertNotEqual(self.base.values["wheels.kp"][0], 0)

	def test_reset_detected_from_uwtick(self):
		_, _, t = self.run_board(2.0)
		self.assertFalse(self.base.pending)
		self.p.reset()  # e.g. the reset button: the window did not flash
		events, settled, t = self.run_board(0.2, t)
		self.assertEqual(events, ["reset"])
		self.assertEqual(self.base.values, {})
		_, settled, _ = self.run_board(1.0, t)
		self.assertEqual(sorted(settled), sorted(self.loops))

	def test_reconnect_without_reset_keeps_baseline(self):
		_, _, t = self.run_board(1.0)
		kp = self.base.values["wheels.kp"][0]
		self.b.write("chassis_wheel[3].rpm_pid.kp", kp * 2)  # a tuned gain
		for _ in range(1500):  # 3 s unplugged: board keeps running, nothing read
			self.p.step(0.002)
		events, settled, _ = self.run_board(1.0, t + 3.0)
		self.assertEqual((events, settled), ([], []))
		self.assertEqual(self.base.values["wheels.kp"][0], kp)

	def test_all_zero_loop_after_uptime_and_write_before_settle(self):
		vals = {fw.HEADER["tick"]: 100}
		vals.update({e: 0.0 for e in self.base.exprs()})
		self.base.feed(0.0, vals)
		self.base.feed(1.0, dict(vals, uwTick=1100))
		self.assertTrue(self.base.pending == set(self.loops))  # all zero, board up 1.1 s: still init
		vals["uwTick"] = 6000
		self.base.feed(1.5, vals)
		self.base.feed(2.1, dict(vals, uwTick=6600))
		self.assertFalse(self.base.pending)
		b2 = Baseline(self.loops)
		v = dict(vals)
		v.update({e: 3.0 for e in b2.exprs()})
		b2.feed(0.0, v)
		self.assertTrue(b2.before_write("yaw"))
		self.assertEqual(b2.values["yaw.kp"], [3.0])

	def test_switch_text_and_remote_state(self):
		self.assertEqual([fw.switch_text(v) for v in (1, 3, 2, 0, None)], ["UP", "MID", "DOWN", "none", "not read"])
		self.assertFalse(fw.remote_state([5], 0, 0, 50)[0])
		self.assertTrue(fw.remote_state([0, 7, 14, 3], 2, 1, 50)[0])
		saw = list(range(0, 220, 10))  # firmware restamps last_time every ~200 ms with no frames
		self.assertFalse(fw.remote_state(saw, 2, 1, 50)[0])

	def test_demo_remote_off_saws_and_switches_zero_after_reset(self):
		self.p.toggles["remote_online"] = False
		self.p.reset()
		ages = []
		for i in range(500):
			self.p.step(0.002)
			ages.append(fw.frame_age(self.b.read(list(fw.HEADER.values()))))
		v = self.b.read(list(fw.HEADER.values()))
		self.assertEqual((v[fw.HEADER["lsw"]], v[fw.HEADER["rsw"]]), (0, 0))
		self.assertGreater(max(ages), 150)
		self.assertLess(min(ages[100:]), 10)


class TestMacros(unittest.TestCase):
	def test_eval(self):
		ms = macros.MacroSet({"A": "(3591.0f / 187.0f)", "B": "A", "H": "MECANUM_45_HAND_A", "MECANUM_45_HAND_A": "1",
			"F": "47.75f", "X": ""}, "test")
		self.assertAlmostEqual(ms.value("B"), 19.2032, places=3)
		self.assertEqual(ms.value("H"), 1)
		self.assertEqual(ms.value("F"), 47.75)
		self.assertTrue(ms.defined("X"))
		self.assertIsNone(ms.value("X"))
		self.assertEqual(ms.show("H"), "MECANUM_45_HAND_A (= 1)")
		self.assertEqual(ms.text("Q"), "(not defined)")

	def test_preprocess(self):
		src = """
		#define ONE 1
		//#define OFF
		#ifdef OFF
		#define V 1
		#elif ONE == 1
		#define V 2
		#else
		#define V 3
		#endif
		#if !defined(A) && !defined(B)
		#define BOTH_OFF
		#endif
		#ifndef W
		#define W ((uint16_t)0x01<<3)
		#endif
		"""
		b = macros.preprocess(src, {}, lambda n: None)
		ms = macros.MacroSet(b, "t")
		self.assertEqual(ms.value("V"), 2)
		self.assertTrue(ms.defined("BOTH_OFF"))
		self.assertFalse(ms.defined("OFF"))
		self.assertEqual(ms.value("W"), 8)


class TestRules(unittest.TestCase):
	def ctx(self, **k):
		c = {"macros": dict(CFG), "m": {}, "board_ok": True, "live": {"wheels.kp": 6.0}}
		c.update(k)
		return c

	def test_every_rule_renders(self):
		for r in rules.RULES:
			out = rules.render(r, self.ctx())
			self.assertTrue(out["text"], r.action)
			for line in out["lines"]:
				self.assertTrue(line.startswith("#define") or line.startswith("//#define"), line)

	def test_every_rule_matches_its_key(self):
		for r in rules.RULES:
			cfg = dict(OMNI_CFG if r.action == "T1.omni_corner" else CFG, MAX_SPEED="0.30")
			c = self.ctx(macros=cfg, board_ok=None)
			got = rules.match(r.test, r.step, r.code, c)
			self.assertIsNotNone(got, r.action)

	def test_specific(self):
		a = rules.render(rules.match("T1", "c_forward", "sideways", self.ctx()), self.ctx())
		self.assertEqual(a["id"], "T1.mecanum_hand")
		self.assertIn("MECANUM_45_HAND_B", a["lines"][0])
		a = rules.render(rules.match("T1", "c_forward", "reversed", self.ctx()), self.ctx())
		self.assertEqual(a["lines"][0].split()[-1], "(-MECANUM_45_T)")
		self.assertEqual(a["lines"][2].split()[-1], "MECANUM_45_T")
		c = self.ctx(m={"median_raw": 2702})
		a = rules.render(rules.match("T1", "b_yaw_centre", "fail", c), c)
		self.assertEqual(a["text"], "set YAW_CENTER 2702 (now 2690)")
		self.assertIn("2702", a["lines"][0])
		self.assertEqual(rules.match("T5", "b_feeds", "no", self.ctx(board_ok=False)).action, "T5.flash_first")
		# 14 Nov: "feeds away" is a FEEDER_INVERT question only when T5 a saw the feeder run steady
		steady = self.ctx(steps={"a_auto": {"code": "pass", "measured": {"feeder_steady": True}}})
		a = rules.render(rules.match("T5", "b_feeds", "no", steady), steady)
		self.assertEqual(a["id"], "T5.feeder_invert")
		self.assertIn("change to -1", a["text"])
		self.assertEqual(rules.match("T5", "b_feeds", "no", self.ctx()).action, "T5.feeder_no_steady")
		self.assertIsNone(rules.match("T2", "speed", "max_speed_limited", self.ctx(macros=dict(CFG, MAX_SPEED="0.5"))))
		a = rules.render(rules.match("T2", "speed", "gain_soft", self.ctx()), self.ctx())
		self.assertIn("now 6", a["text"])
		self.assertIsNone(rules.match("T1", "a_up", "pass", self.ctx()))

	def test_neg(self):
		self.assertEqual(rules._neg("-1"), "1")
		self.assertEqual(rules._neg("1"), "-1")
		self.assertEqual(rules._neg("(-MECANUM_45_T)"), "MECANUM_45_T")
		self.assertEqual(rules._neg("0"), "0")


def _t2_rows(target, actual, out, n=200, wheels=("FR", "BL")):
	rows = []
	for i in range(n):
		v = {}
		for w in wheels:
			v.update({w + ".rpm": actual, w + ".err": target - actual, w + ".out": out})
		rows.append((i * 0.005, v))
	return rows


class TestT2(unittest.TestCase):
	MEC = {w: {"VX": vx, "VY": vy, "YAW": 0.53} for w, (vx, vy) in demo.HANDS[1].items()}
	VALS = {"MAX_SPEED": 0.34, "CHASSIS_SPEED_BOOST": 0.15, "max_rpm": 8353, "gearbox": 3591 / 187,
		"WHEEL_CIRC": 47.75, "bench_limits": False, "mults": MEC}

	def test_verdicts(self):
		code, m, table = an.t2_analyse(_t2_rows(5788, 5600, 1400), 4000, self.VALS)
		self.assertEqual(code, "max_speed_limited")
		self.assertAlmostEqual(m["ratio_min"], 5600 / 5788, places=4)
		self.assertEqual(m["sat_pct_max"], 0.0)
		code, m, _ = an.t2_analyse(_t2_rows(5788, 4500, 4000), 4000, self.VALS)
		self.assertEqual(code, "current_limited")
		self.assertEqual(m["sat_pct_max"], 100.0)
		code, _, _ = an.t2_analyse(_t2_rows(5788, 4500, 3000), 4000, self.VALS)
		self.assertEqual(code, "gain_soft")
		code, _, _ = an.t2_analyse(_t2_rows(5788, 5600, 1400), 4000, dict(self.VALS, bench_limits=True))
		self.assertEqual(code, "bench_limits")

	def test_speed_maths(self):
		_, m, _ = an.t2_analyse(_t2_rows(5788, 5788, 1400), 4000, self.VALS)
		g = 3591 / 187
		self.assertAlmostEqual(m["v_est_mps"], 5788 / g / 60 * 0.4775 / math.sqrt(2), places=4)
		self.assertAlmostEqual(m["v_top_mps"], 0.49 * 8353 / g / 60 * 0.4775, places=4)

	def test_window_detection(self):
		rows = [(i * 0.01, {"left_y": 660 if 100 <= i < 400 else 0}) for i in range(500)]
		self.assertEqual(an.full_stick_window(rows), (1.0, 3.99))
		short = [(i * 0.01, {"left_y": 660 if 100 <= i < 200 else 0}) for i in range(500)]
		self.assertIsNone(an.full_stick_window(short))


class TestAnalysis(unittest.TestCase):
	def test_kill(self):
		def rows_(zero_b_at, dt=0.004):
			rows = []
			for i in range(100):
				up = i >= 50
				rows.append((i * dt, {"rsw": 1 if up else 2, "out:a": 0 if up else 300.0,
					"out:b": 0 if i >= zero_b_at else 5.0}))
			return rows
		rows = rows_(52)  # b zero 8 ms after the edge: within 2 control cycles (10 ms)
		i = an.kill_edge(rows)
		self.assertEqual(i, 50)
		st, m = an.kill_analyse(rows, {"a": "out:a", "b": "out:b"}, i)
		self.assertEqual(st, "pass")
		self.assertEqual(m["per_motor_ms"], {"a": 0.0, "b": 8.0})
		rows = rows_(54)  # 16 ms: too late
		st, m = an.kill_analyse(rows, {"a": "out:a", "b": "out:b"}, an.kill_edge(rows))
		self.assertEqual(st, "fail")
		self.assertEqual(m["motor"], "b")
		self.assertEqual(m["delay_ms"], 16.0)
		rows = rows_(51, dt=0.020)  # one sample late, but a sample is 20 ms: can't tell
		st, m = an.kill_analyse(rows, {"a": "out:a", "b": "out:b"}, an.kill_edge(rows))
		self.assertEqual(st, "warn")
		st, m = an.kill_analyse(rows, {"a": "out:a"}, an.kill_edge(rows))
		self.assertEqual(st, "pass")

	def test_keys(self):
		t0, rows = 0.0, []
		order = an._SHEET_ORDER
		for k, a, b in an.key_windows(t0):
			for i in range(int(a * 100), int(b * 100)):
				rows.append((i / 100, {"keys": 1 << order.index(k)}))
		code, overall, table = an.keys_analyse(sorted(rows), t0)
		self.assertEqual(code, "datasheet")
		self.assertEqual(an.key_order_verdict([("W", [0]), ("Shift", [4])]), "repo order correct")

	def test_wheel_signs_ignore_idle(self):
		idle = [(i * 0.01, {"FR.rpm": 0, "FL.rpm": 0, "BL.rpm": 0, "BR.rpm": 0}) for i in range(800)]
		drive = [(8 + i * 0.01, {"FR.rpm": 900, "FL.rpm": 5, "BL.rpm": -900, "BR.rpm": 0}) for i in range(150)]
		self.assertEqual(an.wheel_signs(idle + drive), {"FR": "+", "FL": "0", "BL": "-", "BR": "0"})

	def test_pitch(self):
		rows = [(i * 0.01, {"target": 0.35, "pit": 0.30}) for i in range(300)]
		self.assertEqual(an.pitch_hold(rows)[0], "sag")
		rows = [(i * 0.01, {"target": 0.0, "pit": 0.003 * (-1) ** i}) for i in range(300)]
		self.assertEqual(an.pitch_hold(rows)[0], "pass")
		rows = [(i * 0.01, {"target": 0.0, "pit": 0.008 * (-1) ** i}) for i in range(300)]
		self.assertEqual(an.pitch_hold(rows)[0], "ripple")

	def test_loop_metrics(self):
		tgt = [(i * 0.01, 0.0 if i < 100 else 1000.0) for i in range(400)]
		act = [(t, 0.0 if t < 1.0 else (1200.0 if t < 1.5 else 990.0)) for t, _ in tgt]
		out = [(t, 4000.0 if 1.0 <= t < 1.2 else 100.0) for t, _ in tgt]
		m = an.loop_metrics(tgt, act, out, 4000)
		self.assertAlmostEqual(m["overshoot_pct"], 20.0)
		self.assertAlmostEqual(m["sse"], 10.0)
		self.assertEqual(m["ripple"], 0.0)
		self.assertAlmostEqual(m["sat_pct"], 5.0)


class TestHistory(unittest.TestCase):
	def setUp(self):
		self.d = tempfile.mkdtemp()
		self.h = history.History(self.d)
		self.h.set_build("abc123", "deadbee")
		self.h.start_session()

	def test_append_read_filter(self):
		self.h.add("note", text="hello world")
		self.h.add("gain_write", loop="wheels", field="kp", old=6.0, new=8.0)
		evs = self.h.events()
		self.assertEqual([e["type"] for e in evs], ["session_start", "note", "gain_write"])
		self.assertTrue(all(e["session"] == self.h.session and e["elf_hash"] == "abc123" and e["git_head"] == "deadbee"
			for e in evs))
		self.assertEqual(len(history.filter_events(evs, type_="note")), 1)
		self.assertEqual(len(history.filter_events(evs, loop="wheels")), 1)
		self.assertEqual(len(history.filter_events(evs, text="HELLO")), 1)
		lines = open(os.path.join(self.d, "history.jsonl"), encoding="utf-8").read().splitlines()
		self.assertEqual(len(lines), 3)
		json.loads(lines[-1])
		self.assertEqual(history.session_gains(evs, self.h.session), {"wheels.kp": 8.0})

	def test_recording_roundtrip(self):
		f = self.h.new_folder("rec", "x")
		history.write_recording(f, ["a", "b"], [(1.0, {"a": 1, "b": 2.5}), (1.1, {"a": 2})], {"loop": "yaw"})
		meta, cols = history.read_recording(f)
		self.assertEqual(meta["loop"], "yaw")
		self.assertEqual(cols["a"], [(1.0, 1.0), (1.1, 2.0)])
		self.assertEqual(cols["b"], [(1.0, 2.5)])

	def _t1(self, code, status, cfg):
		steps = {"c_forward": {"status": status, "code": code, "measured": {}}}
		ctx = {"macros": cfg, "board_ok": True, "live": {}}
		return history.record_test_result(self.h, "T1", "fail" if status == "fail" else "pass", steps, cfg, ctx)

	def test_action_auto_close(self):
		cfg = dict(CFG)
		_, opened, closed = self._t1("sideways", "fail", cfg)
		self.assertEqual(len(opened), 1)
		# failing again does not open a duplicate
		_, opened2, _ = self._t1("sideways", "fail", cfg)
		self.assertEqual(opened2, [])
		# passing on the SAME build does not close it (the related macro did not change)
		_, _, closed = self._t1("ok", "pass", cfg)
		self.assertEqual(closed, [])
		# passing on a build where MECANUM_45_HAND changed closes it
		_, _, closed = self._t1("ok", "pass", dict(cfg, MECANUM_45_HAND="MECANUM_45_HAND_B"))
		self.assertEqual(closed, opened)
		acts = history.open_actions(self.h.events())
		self.assertEqual(acts[0]["status"], "closed")
		self.assertEqual(acts[0]["close_how"], "auto")

	def test_live_action_closes_on_pass(self):
		steps = {"speed": {"status": "fail", "code": "gain_soft", "measured": {}}}
		ctx = {"macros": CFG, "live": {"wheels.kp": 6.0}}
		_, opened, _ = history.record_test_result(self.h, "T2", "fail", steps, CFG, ctx)
		steps = {"speed": {"status": "pass", "code": "max_speed_limited", "measured": {}}}
		_, _, closed = history.record_test_result(self.h, "T2", "pass", steps, CFG, dict(ctx, macros=dict(CFG,
			MAX_SPEED="0.5")))
		self.assertEqual(closed, opened)

	def test_manual_close_and_diff(self):
		_, opened, _ = self._t1("sideways", "fail", dict(CFG))
		self.h.add("action_closed", uid=opened[0], how="manual", note="fixed by hand")
		self.assertEqual(history.open_actions(self.h.events())[0]["close_note"], "fixed by hand")
		s1 = self.h.session
		self.h.add("build_config", macros={"MAX_SPEED": "0.34"})
		self.h.start_session()
		self.h.add("build_config", macros={"MAX_SPEED": "0.45"})
		out = "\n".join(history.diff_sessions(self.h.events(), s1, self.h.session))
		self.assertIn("0.45", out)

	def test_pack(self):
		self._t1("sideways", "fail", dict(CFG))
		self.h.add("note", text="packed note")
		p = history.pack(self.h, {self.h.session})
		import zipfile
		with zipfile.ZipFile(p) as z:
			s = z.read("summary.md").decode()
		self.assertIn("MECANUM_45_HAND", s)
		self.assertIn("packed note", s)


class TestExportAndBoardCheck(unittest.TestCase):
	def test_define_export(self):
		lp = fw.loops(None)["wheels"]
		lines = define_lines(lp, {"kp": 7.5, "ki": 0.0, "kd": 0.2, "int_max": 5000.0, "max_out": 4000.0})
		self.assertEqual(lines[0].split(), ["#define", "CHASSIS_KP", "7.5"])
		self.assertEqual([l.split()[1] for l in lines], ["CHASSIS_KP", "CHASSIS_KI", "CHASSIS_KD", "CHASSIS_INT_MAX"])
		lp = fw.loops(None)["follow"]
		lines = define_lines(lp, {"kp": 0.7, "ki": 0.05, "kd": 3.0, "int_max": 0.1, "max_out": 0.55})
		self.assertIn("rewritten every frame", lines[0])
		self.assertEqual(lines[-1].split()[:3], ["#define", "CHASSIS_YAW_MAX_RPM", "0.55"])

	def test_board_check(self):
		img = [(0x08000000, bytes(range(256)) * 64), (0x08010000, b"\x11" * 5000)]
		good = FakeProbe(blocks=img)
		r = bd.check_flash(img, good.read)
		self.assertTrue(r["match"])
		self.assertEqual(r["mode"], "full")
		self.assertEqual(r["bytes"], r["total"])
		bad_img = [(a, bytearray(d)) for a, d in img]
		bad_img[1][1][4100] ^= 1
		bad = FakeProbe(blocks=bad_img)
		r = bd.check_flash(img, bad.read)
		self.assertFalse(r["match"])
		self.assertEqual(r["first_diff"], 0x08010000 + 4100)
		self.assertIn("DIFFERENT", bd.check_text(r))

	def test_board_check_sampled(self):
		img = [(0x08000000, bytes(4096 * 32))]
		p = FakeProbe(blocks=img)
		t = [0.0]

		def clock():
			t[0] += 1.0
			return t[0]
		r = bd.check_flash(img, p.read, budget_s=3.0, clock=clock)
		self.assertEqual(r["mode"], "sampled")
		self.assertLess(r["bytes"], r["total"])
		self.assertTrue(r["match"])

	def test_demo_different_build(self):
		p = FakeDemo()
		self.assertTrue(bd.check_flash(p.flash_image, p.read)["match"])
		p.toggles["different_build"] = True
		self.assertFalse(bd.check_flash(p.flash_image, p.read)["match"])


class TestDemoTests(unittest.TestCase):
	"""Run test steps against the simulated board, no window."""

	def run_steps(self, test, sid, script, seconds, toggles=None):
		p = FakeDemo()
		p.toggles.update(toggles or {})
		b = bd.Board(p, p.syms)
		ctx = tests_def.Ctx(None)
		keys = test.keys(ctx)
		step = next(s for s in test.steps if s.sid == sid)
		p.play(script)
		rows, t = [], 0.0
		for i in range(int(seconds / 0.002)):
			p.step(0.002)
			if i % 2 == 0:
				vals = b.read(list(keys.values()))
				rows.append((t, {k: vals.get(e) for k, e in keys.items()}))
			t += 0.002
		return step.evaluate(rows, ctx)

	def test_t2_on_demo(self):
		r = self.run_steps(tests_def.T2, "speed", tests_def.T2.steps[0].demo, 4.5)
		self.assertEqual(r["code"], "max_speed_limited")
		r = self.run_steps(tests_def.T2, "speed", tests_def.T2.steps[0].demo, 4.5, {"current_limited": True})
		self.assertEqual(r["code"], "current_limited")

	def test_t3_on_demo(self):
		s = tests_def.T3.steps[0]
		r = self.run_steps(tests_def.T3, s.sid, s.demo, 3.5)
		self.assertEqual(r["status"], "pass")
		self.assertEqual(r["measured"]["precondition"], "ok")

	def test_verdict(self):
		self.assertEqual(tests_def.verdict({"a": {"status": "pass"}, "b": {"status": "fail"}}), "fail")
		self.assertEqual(tests_def.verdict({"a": {"status": "pass"}}), "pass")
		self.assertEqual(tests_def.verdict({"a": {"status": "pass"}, "b": {"status": "skip"}}), "partial")


if __name__ == "__main__":
	unittest.main()
