"""Bench GUI v3, 14 Nov fixes: macros re-read on a new ELF, T6 a soft stops + encoder wrap, T6 d_down inside the
flashed limits, demo output root, T5 feeder stall / chatter / steady direction.

py -m unittest discover -s tools/bench3/tests
"""
import json
import math
import os
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import rules  # noqa: E402
import thresholds as th  # noqa: E402
from benchlib import analysis as an  # noqa: E402
from benchlib import board as bd  # noqa: E402
from benchlib import fw, history, macros, store, tests_def  # noqa: E402
from test_bench3 import CFG, FakeDemo  # noqa: E402
from test_followup import OMNI_BODIES  # noqa: E402

# the 14 Nov ELF (main checkout, 57dbcf1d): PITCH_MIN_ANG -0.35, PITCH_MAX_ANG 0.686, FEEDER_KD 3,
# FEEDER_MAX_CURRENT 10000, PITCH_ENC_MIN/MAX/SIGN defined, PITCH_ENC_LIMITS not
NOV14 = macros.MacroSet(dict(OMNI_BODIES, PITCH_MIN_ANG="-0.35", PITCH_MAX_ANG="0.686", FEEDER_KD="3",
	FEEDER_MAX_CURRENT="10000", FEEDER_INVERT="1", PITCH_ENC_MIN="-0.50", PITCH_ENC_MAX="0.50", PITCH_ENC_SIGN="1"),
	"test")


def sim(test, script, seconds, ms=NOV14, toggles=None, every=2, writes=None):
	"""Run the demo board (no window) and sample test.keys every `every` 2 ms steps. writes: [(t, expr, value)]
	written through the board like the Tune tab. -> (rows, probe)."""
	p = FakeDemo(ms)
	p.toggles.update(toggles or {})
	b = bd.Board(p, p.syms)
	keys = test.keys(tests_def.Ctx(ms))
	p.play([(t, {k: v for k, v in c.items() if k != "_click"}) for t, c in script])
	writes = sorted(writes or [])
	rows, t = [], 0.0
	for i in range(int(seconds / 0.002)):
		p.step(0.002)
		while writes and t >= writes[0][0]:
			_, e, v = writes.pop(0)
			b.write(e, v)
		if i % every == 0:
			vals = b.read(list(keys.values()))
			rows.append((t, {k: vals.get(e) for k, e in keys.items()}))
		t += 0.002
	return rows, p


def firing(n, dt=0.005, t0=0.0, state=5, rpm=0.0, target=5400.0, out=10000.0, max_out=10000.0):
	"""n synthetic feeder samples. rpm / out may be functions of the sample index."""
	f = lambda x, i: x(i) if callable(x) else x
	return [(t0 + i * dt, {"state": state, "feeder.rpm": f(rpm, i), "feeder.err": target - f(rpm, i),
		"feeder.out": f(out, i), "feeder.max": max_out}) for i in range(n)]


# ---------------------------------------------------------------------------
# 1. build macros re-read after Flash ELF / when the ELF hash changes
# ---------------------------------------------------------------------------
class TestElfWatch(unittest.TestCase):
	def setUp(self):
		self.d = tempfile.mkdtemp()
		self.elf = Path(self.d) / "darkstd.elf"
		self.elf.write_bytes(b"build one")

	def test_hash_change_after_settle(self):
		w = store.ElfWatch(self.elf, store.elf_hash(self.elf), settle_s=1.0)
		self.assertIsNone(w.poll(100.0))  # nothing changed
		self.elf.write_bytes(b"build two, longer")
		self.assertIsNone(w.poll(101.0))  # changed: wait until it stands still (CubeIDE may still write)
		self.assertIsNone(w.poll(101.5))
		h = w.poll(102.5)
		self.assertEqual(h, store.elf_hash(self.elf))
		self.assertIsNone(w.poll(110.0))  # reported once

	def test_same_content_rewritten_is_not_a_change(self):
		h0 = store.elf_hash(self.elf)
		w = store.ElfWatch(self.elf, h0, settle_s=0.0)
		st = os.stat(self.elf)
		os.utime(self.elf, ns=(st.st_atime_ns, st.st_mtime_ns + 5_000_000_000))  # touched, same bytes
		self.assertIsNone(w.poll(1.0))
		self.assertIsNone(w.poll(2.0))
		self.assertEqual(w.hash, h0)

	def test_mark_after_reload_and_missing_file(self):
		w = store.ElfWatch(self.elf, "", settle_s=0.0)
		w.mark(store.elf_hash(self.elf))  # the macros were just read (Flash ELF)
		self.assertIsNone(w.poll(1.0))
		self.elf.unlink()
		self.assertIsNone(w.poll(2.0))
		self.assertIsNone(w.poll(3.0))  # no file: nothing to read, no crash
		self.assertEqual(store.elf_hash(self.elf), "")


def _app_module():
	try:
		from benchlib import app
		return app
	except ImportError:  # no tkinter on this Python
		return None


class _Rec:
	def __init__(self):
		self.calls = []

	def __getattr__(self, name):
		return lambda *a, **k: self.calls.append(name)


@unittest.skipIf(_app_module() is None, "tkinter not available")
class TestReloadBuild(unittest.TestCase):
	"""App.reload_build / _flashed / _watch_elf on a stand-in for the window (no Tk needed)."""

	def make(self, demo=False):
		app = _app_module()
		a = types.SimpleNamespace(demo=demo, no_elf=False, board=None, sampler=None)
		a.hist = history.History(tempfile.mkdtemp())
		a.hist.start_session()
		a.ms = macros.MacroSet(dict(CFG), "ELF macro info")
		a.elf_info = {"sha256": "aaaaaaaaaaaaaaaa", "head": "2226e83"}
		a.hist.set_build(a.elf_info["sha256"], a.elf_info["head"])
		a.loops = fw.loops(a.ms)
		a.base = app.Baseline(a.loops)
		a.reverted = {("pitch", "kp"): "x"}
		a.elf_watch = None
		a.tune, a.tests = _Rec(), _Rec()
		a.recon = []
		a.elf = Path(tempfile.mkdtemp()) / "darkstd.elf"
		a.connect = lambda: None
		a.config = lambda: a.ms.snapshot()
		a._build_text = lambda: None
		a._chips = lambda: None
		a._reconnect = lambda: a.recon.append(1)

		def load():  # the new build: another hash, FEEDER_KD 0, FR moved to index 0
			a.ms = macros.MacroSet(dict(CFG, FEEDER_KD="0", FR_MOTOR_ID="0", FL_MOTOR_ID="3"), "ELF macro info")
			a.elf_info = {"sha256": "bbbbbbbbbbbbbbbb", "head": "abc1234"}
		a._load_elf = load
		a.reload_build = lambda reason, reconnect=True: app.App.reload_build(a, reason, reconnect)
		return a

	def test_reload_records_new_hash_and_changed_macros(self):
		app = _app_module()
		a = self.make()
		a.board = object()
		a.sampler = _Rec()
		live_sampler = a.sampler
		changed = app.App.reload_build(a, "ELF hash changed (bbbbbbbb)")
		self.assertEqual(live_sampler.calls, ["stop"])  # stopped before the board is reconnected
		self.assertIsNone(a.sampler)
		self.assertIn("FEEDER_KD", changed)
		self.assertIn("FR_MOTOR_ID", changed)
		ev = [e for e in a.hist.events() if e["type"] == "build_config"][-1]
		self.assertEqual((ev["elf_hash"], ev["old_elf_hash"], ev["git_head"]), ("bbbbbbbbbbbbbbbb", "aaaaaaaaaaaaaaaa",
			"abc1234"))
		self.assertEqual(ev["macros"]["FEEDER_KD"], "0")
		self.assertEqual(a.macros_read[1], "ELF hash changed (bbbbbbbb)")
		self.assertEqual(a.hist.add("note", text="x")["elf_hash"], "bbbbbbbbbbbbbbbb")  # every later event
		self.assertEqual(a.loops["wheels"].instances[0], "chassis_wheel[0].rpm_pid")  # loops from the new build
		self.assertEqual(a.base.reason, "build changed")
		self.assertEqual(a.reverted, {})
		self.assertEqual((a.tune.calls, a.tests.calls), (["on_build"], ["on_build"]))
		self.assertEqual(a.recon, [1])  # new symbols: reconnect

	def test_flash_rereads_even_with_the_same_hash(self):
		app = _app_module()
		a = self.make()
		a._load_elf = lambda: None  # same ELF
		app.App._flashed(a, True, "ok")
		evs = a.hist.events()
		self.assertEqual([e["type"] for e in evs][-2:], ["flash", "build_config"])
		self.assertEqual(evs[-1]["reason"], "Flash ELF")
		self.assertEqual(evs[-1]["changed"], [])
		self.assertEqual(a.recon, [])  # _flashed reconnects by itself (connect())
		a2 = self.make()
		a2._load_elf = lambda: self.fail("a failed flash must not re-read")
		a2.connect = lambda: None
		app.messagebox = types.SimpleNamespace(showerror=lambda *x: None)
		try:
			app.App._flashed(a2, False, "error")
		finally:
			import tkinter.messagebox as mb
			app.messagebox = mb

	def test_watch_triggers_reload_on_hash_change(self):
		app = _app_module()
		a = self.make()
		d = tempfile.mkdtemp()
		elf = Path(d) / "darkstd.elf"
		elf.write_bytes(b"one")
		a.elf_watch = store.ElfWatch(elf, store.elf_hash(elf), settle_s=0.0)
		a._elf_poll_t = 0.0
		got = []
		a.reload_build = lambda reason, reconnect=True: got.append(reason)
		app.App._watch_elf(a, 10.0)
		self.assertEqual(got, [])
		elf.write_bytes(b"two!")
		app.App._watch_elf(a, 11.0)  # too soon after the last poll (ELF_POLL_S)
		app.App._watch_elf(a, 10.0 + th.ELF_POLL_S)  # sees the change
		app.App._watch_elf(a, 10.0 + 2 * th.ELF_POLL_S)  # settled: hash it
		self.assertEqual(len(got), 1)
		self.assertTrue(got[0].startswith("ELF hash changed ("))


# ---------------------------------------------------------------------------
# 2. T6 a: soft stops -> "measured", tolerance 0.06; drive ratio across the encoder wrap
# ---------------------------------------------------------------------------
class TestSoftStops(unittest.TestCase):
	B, T, U = {"pit": -0.42, "enc": 1.52}, {"pit": 0.55, "enc": 0.55}, {"pit": -0.30, "enc": 1.40}
	# suggestions from these stops: MIN -0.37, MAX 0.5, ENC_MIN 0.6, ENC_MAX 1.47, ENC_SIGN -1

	def flashed(self, d):
		return {"PITCH_MIN_ANG": -0.37 + d, "PITCH_MAX_ANG": 0.5 - d, "PITCH_ENC_MIN": 0.6 + d, "PITCH_ENC_MAX": 1.47 - d,
			"PITCH_ENC_SIGN": -1, "IMU_PITCH_INVERT": 1, "PITCH_ENC_LIMITS": True}

	def test_tolerance_is_006(self):
		self.assertEqual(th.T6_LIMIT_TOL_RAD, 0.06)
		self.assertEqual(an.pitch_limits(self.B, self.T, self.U, self.flashed(0.05))[0], "pass")  # one soft-stop spread
		self.assertEqual(an.pitch_limits(self.B, self.T, self.U, self.flashed(0.059))[0], "pass")
		self.assertEqual(an.pitch_limits(self.B, self.T, self.U, self.flashed(0.07))[0], "measured")

	def test_measured_is_info_with_paste_ready_lines(self):
		ctx = tests_def.Ctx(NOV14)
		pts = {"bottom": self.B, "top": self.T, "up": self.U}
		r = tests_def._limits(pts, ctx)
		self.assertEqual((r["status"], r["code"]), ("info", "measured"))
		self.assertTrue(r["text"].startswith("measured: PITCH_MIN_ANG -0.37, PITCH_MAX_ANG 0.5 (flashed -0.35 / 0.686"))
		i = r["table"].index("paste-ready:")
		self.assertEqual([l.split()[1] for l in r["table"][i + 1:i + 7]], ["PITCH_MIN_ANG", "PITCH_MAX_ANG",
			"PITCH_ENC_MIN", "PITCH_ENC_MAX", "PITCH_ENC_SIGN", "PITCH_ENC_LIMITS"])
		self.assertIn("PITCH_ENC_LIMITS is off in this build (the clamp is in the firmware since PR #50)",
			" ".join(r["table"]))
		self.assertEqual(tests_def.verdict({"a_limits": r}), "pass")  # a reading, not a failed test
		c = {"macros": CFG, "m": r["measured"]}
		a = rules.render(rules.match("T6", "a_limits", "measured", c), c)
		self.assertEqual(a["id"], "T6.pitch_limits")
		self.assertIn("soft", a["text"])
		self.assertEqual(a["lines"][0].split()[1:], ["PITCH_MIN_ANG", "-0.37"])
		# the other codes keep their status
		self.assertEqual(tests_def._limits({"bottom": self.B, "top": self.T, "up": {"pit": -0.4195, "enc": 1.52}},
			ctx)["status"], "fail")  # no_move: redo

	def test_drive_ratio_across_the_encoder_wrap(self):
		# the barrel moves +0.97 rad 1:1, but adj_ang crosses +pi between the stops
		b, t = {"pit": -0.42, "enc": 2.90}, {"pit": 0.55, "enc": 2.90 + 0.97 - 2 * math.pi}
		r, ok, note = an.drive_ratio(b, t)
		self.assertAlmostEqual(r, 1.0, places=6)
		self.assertTrue(ok)
		self.assertEqual(note, "r = 1.000: direct drive OK")
		# and the other way round (sign -1, crossing -pi)
		b, t = {"pit": -0.42, "enc": -2.90}, {"pit": 0.55, "enc": -2.90 - 0.97 + 2 * math.pi}
		self.assertAlmostEqual(an.drive_ratio(b, t)[0], -1.0, places=6)
		self.assertAlmostEqual(an.wrap_pi(3.5), 3.5 - 2 * math.pi)
		self.assertAlmostEqual(an.wrap_pi(-3.5), -3.5 + 2 * math.pi)
		self.assertAlmostEqual(an.wrap_pi(0.3), 0.3)

	def test_small_move_sign_across_the_wrap(self):
		b = {"pit": -0.42, "enc": 3.10}
		up = {"pit": -0.30, "enc": 3.10 + 0.12 - 2 * math.pi}  # +0.12 rad, read across the wrap
		top = {"pit": 0.55, "enc": 3.10 + 0.97 - 2 * math.pi}
		code, m, sug = an.pitch_limits(b, top, up, {"PITCH_MIN_ANG": -0.5, "PITCH_MAX_ANG": 0.5, "IMU_PITCH_INVERT": 1})
		self.assertEqual(sug["PITCH_ENC_SIGN"], 1)
		self.assertAlmostEqual(m["d_enc_small"], 0.12, places=3)
		self.assertTrue(m["direct_drive"])
		self.assertTrue(m["enc_wraps"])  # still flagged: linear PITCH_ENC_MIN/MAX can't span the wrap

	def test_on_demo_is_info(self):
		s = tests_def.T6.steps[0]
		rows, p = sim(tests_def.T6, s.demo, 6.0)
		self.assertGreater(len(rows), 100)
		from test_followup import run_demo
		r, _ = run_demo(tests_def.T6, "a_limits", s.demo, 6.0, ms=NOV14)
		self.assertEqual((r["status"], r["code"]), ("info", "measured"))


# ---------------------------------------------------------------------------
# 3. T6 d_down: inside the flashed limits
# ---------------------------------------------------------------------------
class TestDownAim(unittest.TestCase):
	def test_aim_from_pitch_min_ang(self):
		ctx = tests_def.Ctx(NOV14)
		self.assertAlmostEqual(tests_def.down_aim(ctx), -0.20, places=6)
		s = next(x for x in tests_def.T6.steps if x.sid == "d_down")
		txt = s.text(ctx)
		self.assertIn("about -0.20 rad = PITCH_MIN_ANG -0.35 + 0.15", txt)
		self.assertNotIn("-20 deg", txt)
		self.assertEqual(s.title, "Hold low (MIN + 0.15)")
		no_min = tests_def.Ctx(macros.MacroSet({}, "test"))
		self.assertIsNone(tests_def.down_aim(no_min))
		self.assertIn("no PITCH_MIN_ANG in this build", s.text(no_min))

	def test_demo_holds_at_the_aim(self):
		s = next(x for x in tests_def.T6.steps if x.sid == "d_down")
		ctx = tests_def.Ctx(NOV14)
		rows, p = sim(tests_def.T6, s.demo_script(ctx), s.demo_lead + th.T6_HOLD_S)
		tail = [r for r in rows if r[0] >= s.demo_lead]
		r = s.evaluate(tail, ctx)
		self.assertAlmostEqual(r["measured"]["target"], -0.20, delta=0.03)  # the target sits at the aim
		self.assertGreater(r["measured"]["target"], NOV14.value("PITCH_MIN_ANG"))  # inside the flashed limit
		self.assertEqual(r["measured"]["aim_rad"], -0.2)
		self.assertIn("low (aim -0.20)", r["text"])
		c = {"macros": CFG, "m": dict(r["measured"], mean_err=0.05)}
		a = rules.render(rules.match("T6", "d_down", "sag", c), c)
		self.assertIn("pitch sags at low (PITCH_MIN_ANG + 0.15)", a["text"])


# ---------------------------------------------------------------------------
# 4. --demo never sets or changes the real output root
# ---------------------------------------------------------------------------
class TestDemoOutRoot(unittest.TestCase):
	REAL = os.path.join(tempfile.gettempdir(), "real_root_for_test", "Bench3_runs")  # Settings' out_root

	def test_out_root(self):
		s = {"out_root": self.REAL}
		self.assertEqual(store.out_root(s, demo=False), (Path(self.REAL), ""))
		self.assertEqual(store.out_root(s, demo=False, out="D:/x")[0], Path("D:/x"))
		root, note = store.out_root(s, demo=True)
		self.assertEqual(root, store.demo_out_root())
		self.assertNotEqual(os.path.normcase(str(root)), os.path.normcase(self.REAL))
		self.assertIn("never the real output root", note)
		root, note = store.out_root(s, demo=True, out=self.REAL + os.sep)  # the real one, spelled differently
		self.assertEqual(root, store.demo_out_root())
		self.assertIn("not used", note)
		if os.name == "nt":  # Windows paths are case-insensitive
			self.assertEqual(store.out_root(s, demo=True, out=self.REAL.upper())[0], store.demo_out_root())
		root, _ = store.out_root(s, demo=True, out=store.DEFAULTS["out_root"])  # nor the default
		self.assertEqual(root, store.demo_out_root())
		other = os.path.join(tempfile.gettempdir(), "elsewhere")
		self.assertEqual(store.out_root(s, demo=True, out=other), (Path(other), ""))

	def test_demo_settings_save_keeps_the_real_out_root(self):
		d = tempfile.mkdtemp()
		f = Path(d) / ".bench3.json"
		old = store.SETTINGS_FILE
		store.SETTINGS_FILE = f
		try:
			f.write_text(json.dumps({"out_root": self.REAL, "theme": "light"}))
			s = store.load_settings()
			s.update(out_root="C:/somewhere/else", theme="dark")
			store.save_settings(s, keep=("out_root",))
			disk = json.loads(f.read_text())
			self.assertEqual((disk["out_root"], disk["theme"]), (self.REAL, "dark"))
			f.write_text(json.dumps({"theme": "light"}))  # no out_root in the file: the demo doesn't set one
			store.save_settings(store.load_settings(), keep=("out_root",))
			self.assertNotIn("out_root", json.loads(f.read_text()))
			store.save_settings(dict(s, out_root="C:/real/run"))  # a real run still saves it
			self.assertEqual(json.loads(f.read_text())["out_root"], "C:/real/run")
		finally:
			store.SETTINGS_FILE = old


# ---------------------------------------------------------------------------
# 5. T5 feeder: output recorded; stalled, chattering, direction only from a steady segment
# ---------------------------------------------------------------------------
class TestFeeder(unittest.TestCase):
	def test_output_is_recorded(self):
		keys = tests_def.T5.keys(tests_def.Ctx(NOV14))
		self.assertEqual(keys["feeder.out"], "feeder_motor.rpm_pid.output")
		self.assertEqual(keys["feeder.err"], "feeder_motor.rpm_pid.error[0]")
		self.assertEqual(keys["feeder.max"], "feeder_motor.rpm_pid.max_out")
		self.assertIn("feeder.out", tests_def.T5.steps[0].watch)

	def test_stall(self):
		m = an.feeder_analyse(firing(80, rpm=lambda i: 30 * (-1) ** i))  # 0.395 s at +max_out, not turning
		self.assertTrue(m["feeder_stalled"])
		self.assertAlmostEqual(m["feeder_stall_s"], 0.395, places=3)
		self.assertFalse(m["feeder_chatter"])
		self.assertIsNone(m["feeder_sign"])  # no direction from a stalled feeder
		self.assertFalse(an.feeder_analyse(firing(60))["feeder_stalled"])  # 0.295 s: not yet (> 0.3 s)
		self.assertFalse(an.feeder_analyse(firing(80, out=8900))["feeder_stalled"])  # below 0.9 x max_out
		self.assertFalse(an.feeder_analyse(firing(80, out=-10000))["feeder_stalled"])  # full current the wrong way
		self.assertFalse(an.feeder_analyse(firing(80, rpm=600))["feeder_stalled"])  # turning (> 10 % of 5400)
		self.assertTrue(an.feeder_analyse(firing(80, max_out=None), max_out=10000)["feeder_stalled"])  # FEEDER_MAX_CURRENT
		self.assertFalse(an.feeder_analyse(firing(80, state=3))["feeder_stalled"])  # only while FIRING

	def test_stall_through_jams(self):
		# 14 Nov 16:22: FIRING ~50 ms at +10000 / rpm ~0 -> JAM ~50 ms at -10000 -> SPINUP -> FIRING ...
		rows, t = [], 0.0
		for k in range(8):
			rows += firing(10, t0=t, rpm=lambda i: 40 - 9 * i)
			t += 0.05
			rows += firing(10, t0=t, state=3, out=-10000, target=-18000)
			t += 0.05
		m = an.feeder_analyse(rows)
		self.assertTrue(m["feeder_stalled"])  # 8 x 45 ms of FIRING (+ capped gaps) > 0.3 s
		code, mm = an.launcher_analyse([(t_, dict(v, **{"L.rpm": 6355, "R.rpm": -6355, "lsw": 1, "firing": 1}))
			for t_, v in rows], 6355, 300, "1", feeder_max_out=10000)
		self.assertEqual(code, "feeder_stalled")  # ahead of the jam loop it causes
		self.assertGreater(mm["jams_in_10s"], th.T5_JAM_MAX)

	def test_spin_up_is_not_a_stall(self):
		m = an.feeder_analyse(firing(300, rpm=lambda i: min(5300, 1200 * i), out=lambda i: 10000 if i < 5 else 1800))
		self.assertFalse(m["feeder_stalled"])
		self.assertTrue(m["feeder_steady"])
		self.assertEqual((m["feeder_sign"], m["feeder_target_sign"]), ("+", "+"))

	def test_chatter(self):
		# 14 Nov 16:27: FIRING, output +/-10000 flipping, rpm within +/-510, target ~5220
		m = an.feeder_analyse(firing(400, target=5220, rpm=lambda i: 480 * (-1) ** (i // 2),
			out=lambda i: 10000 * (-1) ** i))
		self.assertTrue(m["feeder_chatter"])
		self.assertGreaterEqual(m["feeder_flip_frac"], 0.9)
		self.assertFalse(m["feeder_stalled"])
		self.assertIsNone(m["feeder_sign"])
		# flipping while tracking (|rpm| near the target) is not chatter
		self.assertFalse(an.feeder_analyse(firing(400, rpm=5300, out=lambda i: 200 * (-1) ** i))["feeder_chatter"])
		# steady output, no flips
		self.assertFalse(an.feeder_analyse(firing(400, rpm=100, out=4000))["feeder_chatter"])
		# too short a stretch (< 0.3 s)
		self.assertFalse(an.feeder_analyse(firing(50, rpm=0, out=lambda i: 10000 * (-1) ** i))["feeder_chatter"])

	def test_direction_only_from_a_steady_segment(self):
		self.assertFalse(an.feeder_analyse(firing(400, rpm=2700))["feeder_steady"])  # 50 % of the target
		m = an.feeder_analyse(firing(90, rpm=5000))  # 0.445 s steady: not enough
		self.assertEqual((m["feeder_steady"], m["feeder_sign"]), (False, None))
		m = an.feeder_analyse(firing(110, rpm=5000))  # 0.545 s
		self.assertEqual((m["feeder_steady"], m["feeder_sign"], m["feeder_steady_rpm"]), (True, "+", 5000))
		m = an.feeder_analyse(firing(200, rpm=-5200, target=-5400))  # FEEDER_INVERT -1
		self.assertEqual((m["feeder_sign"], m["feeder_target_sign"]), ("-", "-"))
		# old recordings without the output: nothing judged
		m = an.feeder_analyse([(i * 0.01, {"state": 5, "feeder.rpm": 0}) for i in range(100)])
		self.assertEqual((m["feeder_firing_n"], m["feeder_stalled"], m["feeder_chatter"]), (0, False, False))

	def test_actions(self):
		code, m = an.launcher_analyse([(t, dict(v, **{"L.rpm": 6355, "R.rpm": -6355, "lsw": 1, "firing": 1}))
			for t, v in firing(100)], 6355, 300, "1", feeder_max_out=10000)
		self.assertEqual(code, "feeder_stalled")
		c = {"macros": dict(CFG, FEEDER_KD="3"), "m": m}
		a = rules.render(rules.match("T5", "a_auto", "feeder_stalled", c), c)
		self.assertEqual(a["id"], "T5.feeder_stall")
		self.assertIn("feeder stalled: motor not turning at full current", a["text"])
		self.assertIn("max_out 10000)", a["text"])
		# D (15 Nov): the C610 steps themselves, no pointer to a doc that isn't in the repo
		self.assertTrue(a["text"].endswith("C610 LED: 2 green blinks/s = OK. Calibrate: motor free, hold SET until "
			"fast green blink. Fast red = failed -> reseat 3-phase + 4-pin cables, retry, then swap the M2006 or C610."))
		self.assertNotIn("MOTOR_ID_SETUP", a["text"])
		self.assertEqual(a["lines"], [])
		m2 = an.feeder_analyse(firing(400, rpm=0, out=lambda i: 10000 * (-1) ** i))
		c = {"macros": dict(CFG, FEEDER_KD="3"), "m": m2}
		a = rules.render(rules.match("T5", "a_auto", "feeder_chatter", c), c)
		self.assertEqual(a["id"], "T5.feeder_chatter")
		self.assertIn("kd too high for the per-second D", a["text"])
		self.assertIn("Try kd 0", a["text"])
		self.assertIn("FEEDER_KD now 3", a["text"])
		self.assertEqual(a["lines"][0].split(), ["#define", "FEEDER_KD", "0"])
		self.assertTrue(a["live"])

	def test_feeds_away_needs_a_steady_segment(self):
		base = {"macros": dict(CFG), "board_ok": True, "live": {}}
		steps = {"a_auto": {"status": "fail", "code": "feeder_stalled", "measured": {"feeder_steady": False}},
			"b_feeds": {"status": "fail", "code": "no", "measured": {}}}
		acts = rules.actions_for("T5", steps, base)
		ids = [a["id"] for a in acts]
		self.assertEqual(ids, ["T5.feeder_stall", "T5.feeder_no_steady"])  # no FEEDER_INVERT line
		self.assertIn("(it found the feeder stalled)", acts[1]["text"])
		self.assertEqual(acts[1]["lines"], [])
		steps["a_auto"] = {"status": "pass", "code": "pass", "measured": {"feeder_steady": True}}
		self.assertEqual([a["id"] for a in rules.actions_for("T5", steps, base)], ["T5.feeder_invert"])
		only_b = {"b_feeds": steps["b_feeds"]}
		a = rules.actions_for("T5", only_b, base)
		self.assertEqual(a[0]["id"], "T5.feeder_no_steady")
		self.assertIn("(T5 a not run)", a[0]["text"])
		self.assertEqual(rules.actions_for("T5", only_b, dict(base, board_ok=False))[0]["id"], "T5.flash_first")

	def test_t5_step_text(self):
		rows = [(t, dict(v, **{"L.rpm": 6355, "R.rpm": -6355, "lsw": 1, "firing": 1}))
			for t, v in firing(400, rpm=0, out=lambda i: 10000 * (-1) ** i)]
		r = tests_def._t5(rows, tests_def.Ctx(NOV14))
		self.assertEqual((r["status"], r["code"]), ("fail", "feeder_chatter"))
		self.assertTrue(r["text"].startswith("feeder chattering: the output flips sign on 1.00 of the samples"))
		self.assertIn("FEEDER_KD 3; try kd 0", r["text"])
		self.assertTrue(any(l.startswith("feeder direction: no verdict - no steady FIRING segment") for l in r["table"]))
		self.assertEqual(r["thresholds"]["stall_s"], 0.3)


class TestFeederDemo(unittest.TestCase):
	S = tests_def.T5.steps[0]

	def run_t5(self, every=2, toggles=None, writes=None):
		rows, p = sim(tests_def.T5, self.S.demo, 9.0, toggles=toggles, every=every, writes=writes)
		return tests_def._t5(rows, tests_def.Ctx(NOV14)), p

	def test_healthy_demo_passes_with_a_direction(self):
		r, _ = self.run_t5()
		self.assertEqual(r["code"], "pass")
		self.assertTrue(r["measured"]["feeder_steady"])
		self.assertEqual(r["measured"]["feeder_sign"], "+")

	def test_stalled_demo(self):
		r, _ = self.run_t5(toggles={"feeder_stalled": True})
		self.assertEqual(r["code"], "feeder_stalled")
		strip = r["table"][0]
		self.assertIn("JAM", strip)  # FIRING -> JAM -> FIRING, as on the bench

	def test_chatter_demo_and_kd_0_fixes_it(self):
		# the demo steps every 2 ms and its chatter flips every step; sample off that beat (the window's sampler
		# runs on its own clock)
		r, _ = self.run_t5(every=3, toggles={"feeder_chatter": True})
		self.assertEqual(r["code"], "feeder_chatter")
		r, _ = self.run_t5(every=3, toggles={"feeder_chatter": True},
			writes=[(0.5, "feeder_motor.rpm_pid.kd", 0.0)])  # "try kd 0" in Tune
		self.assertEqual(r["code"], "pass")
		self.assertTrue(r["measured"]["feeder_steady"])


if __name__ == "__main__":
	unittest.main()
