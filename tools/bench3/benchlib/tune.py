"""Tab 1: Tune. Pick a loop, type gains (written as typed to every instance), watch one plot.

The spin loop is not a PID: its one writable row is g_spin_rate_max (S1), the spin cap. A build without it shows
SPIN_RATE_MAX read-only ("rebuild (needs S1)")."""
import collections
import math
import time
import tkinter as tk
from tkinter import ttk

import struct

from . import analysis as an
from . import chassis, follow, fw, history, spin
from .scope import Scope

import thresholds as th


def _g(v):
	return "-" if v is None else ("%.6g" % v)


E_LAB = "follow error e (rad)"
# spin: P_est is drawn / 10 so it shares the rad/s axis (the number under the plot is in W)
SPIN_LABS = ["cmd rad/s", "gyro rad/s", "wheel rad/s", "P_est W/10", "heading rad"]


def traces(loop_key, wheel, dirs=(1, 1), geo=None):
	"""-> (labels, axis map, fn(sig dict) -> {label: value}, metrics (target, actual, output) labels).
	geo: spin.Geometry of the build (the spin loop's rad/s)."""
	if loop_key == "spin":
		g = geo or spin.Geometry(None)

		def fn(s):
			d = spin.derive(s, g)
			return {"cmd rad/s": d["cmd"], "gyro rad/s": d["gyro"], "wheel rad/s": d["wheel"],
				"P_est W/10": None if d["p_est"] is None else d["p_est"] / 10.0, "heading rad": d["heading"]}
		return list(SPIN_LABS), {"heading rad": "R"}, fn, (None, None, None)
	if loop_key == "wheels":
		if wheel == "all 4 actual":
			labs = ["%s rpm" % w for w in fw.WHEELS]
			return labs, {}, lambda s: {"%s rpm" % w: s.get(w + ".rpm") for w in fw.WHEELS}, (None, None, None)
		w = wheel
		return (["target rpm", "actual rpm", "output"], {"output": "R"},
			lambda s: {"target rpm": _add(s.get(w + ".err"), s.get(w + ".rpm")), "actual rpm": s.get(w + ".rpm"),
				"output": s.get(w + ".out")}, ("target rpm", "actual rpm", "output"))
	if loop_key == "yaw":
		# the target heading is where the gimbal is going: imu_heading.yaw + delta_yaw (what is left to turn)
		return (["imu_heading.yaw (rad)", "target heading", "output"], {"output": "R"},
			lambda s: {"imu_heading.yaw (rad)": s.get("yaw"), "target heading": _add(s.get("yaw"), s.get("dyaw")),
				"output": s.get("out")}, ("target heading", "imu_heading.yaw (rad)", "output"))
	if loop_key == "pitch":
		return (["imu_heading.pit", "target", "output"], {"output": "R"},
			lambda s: {"imu_heading.pit": s.get("pit"), "target": s.get("target"), "output": s.get("out")},
			("target", "imu_heading.pit", "output"))
	if loop_key == "follow":
		return ([E_LAB, "target (0)", "act_yaw", "follow output"], {"follow output": "R"},
			lambda s: {E_LAB: follow.follow_error(s.get("yaw_ang"), s.get("face")),
				"target (0)": 0.0 if s.get("yaw_ang") is not None else None, "act_yaw": s.get("act_yaw"),
				"follow output": s.get("out")}, ("target (0)", E_LAB, "follow output"))
	if loop_key == "flywheels":
		ld, rd = dirs
		mul = lambda v, d: None if v is None else v * d
		return (["L raw", "L logical", "L target", "R raw", "R logical", "R target"], {},
			lambda s: {"L raw": s.get("L.rpm"), "L logical": mul(s.get("L.rpm"), ld),
				"L target": _add(s.get("L.err"), s.get("L.rpm")), "R raw": s.get("R.rpm"),
				"R logical": mul(s.get("R.rpm"), rd), "R target": _add(s.get("R.err"), s.get("R.rpm"))},
			("L target", "L raw", None))
	return (["rpm", "target", "output"], {"output": "R"},
		lambda s: {"rpm": s.get("rpm"), "target": _add(s.get("err"), s.get("rpm")), "output": s.get("out")},
		("target", "rpm", "output"))


def reverted(wrote, read, rel=th.WRITEBACK_REL):
	"""True if a read-back value isn't what was written (after the float32 round trip)."""
	if read is None:
		return False
	try:
		w32 = struct.unpack("<f", struct.pack("<f", float(wrote)))[0]
	except (OverflowError, struct.error):
		w32 = float(wrote)
	return abs(read - w32) > rel * max(1.0, abs(w32))


def _add(a, b):
	return None if a is None or b is None else a + b


def define_lines(loop, live, ms=None):
	"""'#define CHASSIS_KP  6' lines from the live gains of the loop's first instance (spin: '#define SPIN_RATE_MAX
	0.6f', a float literal like darknus_2026_spin.h: the F407 does doubles in software)."""
	out = []
	for f in loop.fields:
		v = live.get(f)
		if v is None:
			continue
		name = loop.macros[f]
		note = "" if not loop.readonly(f) else "\t// %s" % loop.readonly(f)
		if f == "max_out" and loop.key == "wheels":
			continue  # CHASSIS_MAX_CURRENT is scaled by the power buffer every cycle; not a live gain
		out.append("#define %-20s %s%s" % (name, c_float(v) if loop.key == "spin" else _g(v), note))
	return out


def c_float(v):
	"""0.6 -> '0.6f', 1.0 -> '1.0f' (a C float literal needs the point)."""
	t = "%.6g" % v
	return (t if any(c in t for c in ".e") else t + ".0") + "f"


def rads_text(cap, factor):
	"""What a spin cap means: '= 4.35 rad/s (0.69 rev/s)'."""
	if cap is None or factor is None:
		return ""
	r = cap * factor
	return "= %.2f rad/s (%.2f rev/s)" % (r, abs(r) / (2 * math.pi))


class TuneTab(ttk.Frame):
	def __init__(self, nb, app):
		super().__init__(nb, padding=6)
		self.app = app
		self.loop_key, self.wheel = "wheels", "FR"
		self.live = {}  # field -> [values per instance]
		self._t_live = self._t_draw = self._t_metrics = 0.0
		self.detector = follow.Detector(chassis.yaw_factor(app.ms)[0])
		self.follow_events = []  # last FOLLOW_KEEP finished events (newest last)
		self.geo = spin.Geometry(app.ms)
		self.spin_rows = collections.deque()  # (t, signals) of the spin loop, for the numbers under the plot
		self.spin_rads = tk.StringVar(value="")
		left = ttk.Frame(self)
		left.pack(side="left", fill="y")
		ttk.Label(left, text="Loop", font=("Segoe UI", 10, "bold")).pack(anchor="w")
		self.loop_var = tk.StringVar(value=self.loop_key)
		for k in fw.LOOP_ORDER:
			ttk.Radiobutton(left, text=app.loops[k].title, value=k, variable=self.loop_var,
				command=self.pick_loop).pack(anchor="w")
		self.grid_f = ttk.Frame(left, padding=(0, 6))
		self.grid_f.pack(fill="x")
		self.notes = tk.StringVar()
		btns = ttk.Frame(left)
		btns.pack(fill="x", pady=4)
		ttk.Button(btns, text="Revert all", command=self.revert_all).pack(side="left")
		ttk.Button(btns, text="Clear integrator", command=self.clear_integrator).pack(side="left", padx=4)
		btns2 = ttk.Frame(left)
		btns2.pack(fill="x")
		ttk.Button(btns2, text="Copy as #defines", command=self.copy_defines).pack(side="left")
		ttk.Button(btns2, text="Compare with...", command=self.compare).pack(side="left", padx=4)
		self.msg = tk.StringVar()
		ttk.Label(left, textvariable=self.msg, wraplength=380, foreground="#1565c0").pack(anchor="w", pady=6)
		ttk.Label(left, textvariable=self.notes, wraplength=380, foreground="#888").pack(anchor="w")
		right = ttk.Frame(self)
		right.pack(side="left", fill="both", expand=True, padx=(10, 0))
		top = ttk.Frame(right)
		top.pack(fill="x")
		self.wheel_lbl = ttk.Label(top, text="Wheel:")
		self.wheel_var = tk.StringVar(value=self.wheel)
		self.wheel_cb = ttk.Combobox(top, textvariable=self.wheel_var, values=fw.WHEELS + ["all 4 actual"], width=12,
			state="readonly")
		self.wheel_cb.bind("<<ComboboxSelected>>", lambda e: self.pick_wheel())
		thm = app.theme
		self.scope = Scope(right, 10.0, 320, {"bg": thm["plot"], "grid": thm["grid"], "fg": thm["muted"]})
		self.scope.pack(fill="both", expand=True)
		self.metrics = tk.StringVar(value="")
		ttk.Label(right, textvariable=self.metrics, font=("Segoe UI", 10, "bold"), wraplength=1100).pack(anchor="w",
			pady=4)
		# follow events (chassis-follow loop only)
		self.ev_frame = ttk.Frame(right)
		evbar = ttk.Frame(self.ev_frame)
		evbar.pack(fill="x")
		ttk.Label(evbar, text="Follow events (|e| > %.2f rad until < %.2f rad for %.1f s, or %.0f s)" % (
			th.FOLLOW_START_RAD, th.FOLLOW_END_RAD, th.FOLLOW_END_HOLD_S, th.FOLLOW_TIMEOUT_S),
			font=("Segoe UI", 9, "bold")).pack(side="left")
		ttk.Button(evbar, text="Compare with History...", command=self.compare_events).pack(side="right")
		ttk.Button(evbar, text="Overlay selected", command=self.overlay_event).pack(side="right", padx=4)
		cols = ("time", "side", "start", "t010", "t005", "over", "rate", "maxout", "kp", "ki", "kd")
		self.ev_tree = ttk.Treeview(self.ev_frame, columns=cols, show="headings", height=6, selectmode="browse")
		for c, h, w in zip(cols, ("time", "side", "start |e| rad", "to 0.10 s", "to 0.05 s", "overshoot rad",
				"peak rad/s", "at max_out", "kp", "ki", "kd"), (70, 40, 90, 70, 70, 90, 80, 80, 60, 60, 60)):
			self.ev_tree.heading(c, text=h)
			self.ev_tree.column(c, width=w, anchor="e")
		self.ev_tree.pack(fill="x")
		self.pick_loop()

	# --- loop / rows ------------------------------------------------------------
	def loop(self):
		return self.app.loops[self.loop_key]

	def pick_loop(self):
		self.loop_key = self.loop_var.get()
		if self.loop_key == "wheels":
			self.wheel_lbl.pack(side="left")
			self.wheel_cb.pack(side="left", padx=4)
		else:
			self.wheel_lbl.pack_forget()
			self.wheel_cb.pack_forget()
		self.live = {}
		self.spin_rows.clear()
		self._rows()
		self._traces()
		if self.loop_key == "follow":
			self.ev_frame.pack(fill="x", pady=(2, 0))
		else:
			self.ev_frame.pack_forget()
		self.detector.reset()
		self.app.update_exprs()

	def pick_wheel(self):
		self.wheel = self.wheel_var.get()
		self._traces()

	def _traces(self):
		labs, axis, self.fn, self.mlabels = traces(self.loop_key, self.wheel, fw.flywheel_dirs(self.app.ms)[:2],
			self.geo)
		if self.loop_key == "spin":  # the heading error on the right axis
			self.scope.set_traces(labs, axis, (-th.TUNE_SPIN_HEADING_RAD, th.TUNE_SPIN_HEADING_RAD))
			return
		mo = self._max_out()
		self.scope.set_traces(labs, axis, (-mo * 1.05, mo * 1.05) if mo and axis else None)

	def _max_out(self):
		v = (self.live.get("max_out") or [None])[0]
		name = self.loop().macros.get("max_out")
		if v is None and name:
			v = self.app.ms.value(name)
		return abs(v) if v else None

	def _rows(self):
		for w in self.grid_f.winfo_children():
			w.destroy()
		lp = self.loop()
		inst = ", ".join(i.replace(".rpm_pid", "") + (" %s" % l if l else "") for i, l in zip(lp.instances, lp.labels))
		head = "%d instance%s: %s" % (len(lp.instances), "s" if len(lp.instances) > 1 else "", inst)
		if lp.key == "spin":
			head = ("g_spin_rate_max: the spin cap, normalised (1.0 = top wheel speed); x %s = chassis rad/s (%s)" % (
				"%.3g" % self.geo.factor if self.geo.factor else "?", self.geo.factor_note) if lp.fields else
				"this ELF has no g_spin_rate_max (S1): the cap is the build's SPIN_RATE_MAX")
		ttk.Label(self.grid_f, text=head, wraplength=380, foreground="#555").grid(row=0, column=0, columnspan=6,
			sticky="w")
		for c, h in enumerate(("field", "baseline", "live", "new value", "")):
			ttk.Label(self.grid_f, text=h, font=("Segoe UI", 9, "bold")).grid(row=1, column=c, sticky="w", padx=3)
		self.row_vars = {}
		notes = []
		self.spin_rads.set("")
		if lp.key == "spin" and not lp.fields:  # read-only: the #define of a build without S1
			ttk.Label(self.grid_f, text="SPIN_RATE_MAX", font=("Consolas", 9, "bold"), foreground="#999").grid(
				row=2, column=0, sticky="w", padx=3)
			ttk.Label(self.grid_f, text=self.app.ms.text("SPIN_RATE_MAX"), width=14, font=("Consolas", 9)).grid(row=2,
				column=2, sticky="w")
			ttk.Label(self.grid_f, text="rebuild (needs S1)", foreground="#999").grid(row=2, column=3, columnspan=2,
				sticky="w")
			self.spin_rads.set(rads_text(self.app.ms.value("SPIN_RATE_MAX"), self.geo.factor))
			notes.append("SPIN_RATE_MAX: a #define in this build. S1 (feat/spin-rate-runtime) makes it g_spin_rate_max, "
				"writable here")
		for r, f in enumerate(lp.fields, start=2):
			ro = lp.readonly(f) or self.app.reverted.get((self.loop_key, f))
			ttk.Label(self.grid_f, text=f, font=("Consolas", 9, "bold")).grid(row=r, column=0, sticky="w", padx=3)
			bv, lv, ev = tk.StringVar(value="-"), tk.StringVar(value="-"), tk.StringVar()
			ttk.Label(self.grid_f, textvariable=bv, width=10, font=("Consolas", 9)).grid(row=r, column=1, sticky="w")
			ttk.Label(self.grid_f, textvariable=lv, width=14, font=("Consolas", 9)).grid(row=r, column=2, sticky="w")
			if ro:
				ttk.Label(self.grid_f, text="rebuild to change", foreground="#999").grid(row=r, column=3, sticky="w")
				ttk.Label(self.grid_f, text=f, font=("Consolas", 9, "bold"), foreground="#999").grid(row=r, column=0,
					sticky="w", padx=3)
				notes.append("%s: %s" % (f, ro))
			else:
				e = ttk.Entry(self.grid_f, textvariable=ev, width=11)
				e.grid(row=r, column=3, sticky="w")
				e.bind("<Return>", lambda ev_, f=f: self.write(f))
				ttk.Button(self.grid_f, text="Revert", width=7, command=lambda f=f: self.revert(f)).grid(row=r, column=4)
			self.row_vars[f] = (bv, lv, ev)
		self.extras = lp.present_extras(self.app.has_expr)
		n_rows = len(lp.fields)
		if lp.key == "spin":  # what the cap means, under its row
			n_rows = 2
			ttk.Label(self.grid_f, textvariable=self.spin_rads, foreground="#1565c0").grid(row=3, column=1, columnspan=4,
				sticky="w", padx=3)
		for r, (n, e_) in enumerate(self.extras, start=n_rows + 2):
			ttk.Label(self.grid_f, text=n, font=("Consolas", 9, "bold")).grid(row=r, column=0, sticky="w", padx=3)
			bv, lv, ev = tk.StringVar(value="-"), tk.StringVar(value="-"), tk.StringVar()
			ttk.Label(self.grid_f, textvariable=bv, width=10, font=("Consolas", 9)).grid(row=r, column=1, sticky="w")
			ttk.Label(self.grid_f, textvariable=lv, width=14, font=("Consolas", 9)).grid(row=r, column=2, sticky="w")
			ro = self.app.reverted.get((self.loop_key, n))
			if ro:
				ttk.Label(self.grid_f, text="rebuild to change", foreground="#999").grid(row=r, column=3, sticky="w")
				notes.append("%s: %s" % (n, ro))
			else:
				en = ttk.Entry(self.grid_f, textvariable=ev, width=11)
				en.grid(row=r, column=3, sticky="w")
				en.bind("<Return>", lambda ev_, n=n: self.write(n))
			self.row_vars[n] = (bv, lv, ev)
		self.notes.set(("Greyed = information, not a limit. " + "; ".join(notes)) if notes else "")
		names = [lp.macros[f] for f in lp.fields] or list(lp.macros.values())
		ttk.Label(self.grid_f, text="#defines: " + ", ".join(names), wraplength=380,
			foreground="#888").grid(row=n_rows + len(self.extras) + 2, column=0, columnspan=5, sticky="w",
			pady=(4, 0))
		self._show_baseline()

	def _show_baseline(self):
		for f, (bv, lv, ev) in self.row_vars.items():
			if f not in self.loop().fields:
				continue
			b = self.app.baseline.get("%s.%s" % (self.loop_key, f))
			bv.set(_g(b[0]) if b else ("waiting" if self.loop_key in self.app.base.pending else "-"))

	def on_connected(self):
		self._show_baseline()

	def on_build(self):
		"""The build macros were re-read: new loops (indices from *_MOTOR_ID), read-only fields, follow rad/s."""
		self.detector = follow.Detector(chassis.yaw_factor(self.app.ms)[0])
		self.geo = spin.Geometry(self.app.ms)
		self.pick_loop()

	def on_baseline(self):
		self._show_baseline()

	# --- sampler ------------------------------------------------------------------
	def exprs(self):
		lp = self.loop()
		ex = [e for f in lp.fields for e in lp.exprs(f)]
		return ex + list(lp.signals.values()) + [e for _, e in getattr(self, "extras", [])]

	def on_show(self):
		pass

	def on_samples(self, batch):
		lp = self.loop()
		for t, vals in batch:
			sig = {k: vals.get(e) for k, e in lp.signals.items()}
			for lab, v in self.fn(sig).items():
				self.scope.push(lab, t, v)
			if self.loop_key == "follow":
				ev = self.detector.feed(t, follow.follow_error(sig.get("yaw_ang"), sig.get("face")), sig.get("act_yaw"),
					sig.get("out"), sig.get("max_out"), {k: sig.get(k) for k in ("kp", "ki", "kd")})
				if ev:
					self._follow_event(ev)
			if self.loop_key == "spin":
				self.spin_rows.append((t, sig))
		while self.spin_rows and self.spin_rows[0][0] < batch[-1][0] - 3 * self.scope.seconds:
			self.spin_rows.popleft()
		now = time.time()
		last = batch[-1][1]
		if now - self._t_live > 0.25:
			self._t_live = now
			for f in lp.fields:
				self.live[f] = [last.get(e) for e in lp.exprs(f)]
				vs = self.live[f]
				txt = _g(vs[0]) if len(set(vs)) == 1 else " / ".join(_g(v) for v in vs)
				self.row_vars[f][1].set(txt)
			if lp.key == "spin" and lp.fields:
				self.spin_rads.set(rads_text(self.live[fw.SPIN_VAR][0], self.geo.factor))
			for n, e in self.extras:
				self.live[n] = [last.get(e)]
				self.row_vars[n][1].set(_g(last.get(e)))
		if now - self._t_draw > 0.1:
			self._t_draw = now
			self.scope.redraw()
		if now - self._t_metrics > 0.5:
			self._t_metrics = now
			self._metrics()

	def _metrics(self):
		if self.loop_key == "spin":
			self._spin_metrics()
			return
		tl, al, ol = self.mlabels
		if al is None:
			self.metrics.set("pick one wheel for overshoot / steady-state error / ripple / saturation")
			return
		w = self.scope.window
		m = an.loop_metrics(w(tl) if tl else None, w(al), w(ol) if ol else None, self._max_out())
		f = lambda v, fmt: "-" if v is None else fmt % v
		self.metrics.set("Visible window:  overshoot %s %%   |   steady-state error %s   |   ripple p-p %s   |   "
			"at max_out %s %% of samples      (error and ripple: last 1 s)" % (f(m["overshoot_pct"], "%.1f"), f(m["sse"], "%.4g"),
			f(m["ripple"], "%.4g"), f(m["sat_pct"], "%.0f")))

	def _spin_metrics(self):
		"""Under the spin plot: the last TUNE_SPIN_S of the visible window."""
		t1 = self.scope.span()[1]
		m = spin.tune_numbers([r for r in self.spin_rows if t1 - th.TUNE_SPIN_S <= r[0] <= t1], self.geo)
		f = lambda v, fmt="%.2f": "-" if v is None else fmt % v
		self.metrics.set("Last %.0f s:  commanded %s  |  gyro %s  |  wheels %s rad/s  |  wheel / commanded %s\n"
			"mean droop %s %%  |  P_est %s W (an estimate, from the commanded current)\n"
			"heading error %s rad mean, %s p-p" % (th.TUNE_SPIN_S, f(m["cmd_rads"]), f(m["gyro_rads"]),
			f(m["wheel_rads"]), f(m["ratio"], "%.3f"), f(m["droop_pct_mean"], "%.1f"), f(m["p_est_w"], "%.1f"),
			f(m["heading_mean"], "%+.3f"), f(m["heading_pp"], "%.3f")))

	# --- writes -------------------------------------------------------------------
	def write(self, field, value=None, kind="gain_write"):
		lp = self.loop()
		if value is None:
			txt = self.row_vars[field][2].get().strip()
			try:
				value = float(txt)
			except ValueError:
				self.msg.set("'%s' is not a number" % txt)
				return
		exprs = lp.exprs(field) if field in lp.fields else [e for n, e in self.extras if n == field]
		old = list(self.live.get(field) or [None] * len(exprs))
		if field in lp.fields and self.app.base.before_write(self.loop_key):  # keep the firmware's values
			self.app._baseline_settled([self.loop_key], self.app.latest.get(fw.HEADER["tick"]))
		try:
			for e in exprs:
				self.app.write(e, value)
		except Exception as err:
			self.msg.set("write failed: %s" % err)
			return
		self.app.hist.add(kind, loop=self.loop_key, field=field, instances=exprs, old=old[0] if
			len(set(old)) == 1 else old, new=value)
		self.msg.set("%s %s.%s: %s -> %s%s" % ("Wrote" if kind == "gain_write" else "Reverted", self.loop_key, field,
			_g(old[0]) if old else "-", _g(value), " (all %d instances)" % len(exprs) if len(exprs) > 1 else ""))
		self.row_vars[field][2].set("")
		self.after(int(th.WRITEBACK_S * 1000), lambda: self.check_writeback(self.loop_key, field, exprs, value))

	def check_writeback(self, loop_key, field, exprs, value):
		"""Read every written field back WRITEBACK_S later; if the firmware put it back, grey the row."""
		if not self.app.board:
			return
		try:
			got = self.app.board.read(exprs)
		except Exception:
			return
		bad = [(e, got.get(e)) for e in exprs if reverted(value, got.get(e))]
		if not bad:
			return
		why = "firmware rewrites this every cycle (rebuild needed)"
		self.app.reverted[(loop_key, field)] = why
		self.app.hist.add("write_reverted", loop=loop_key, field=field, instances=[e for e, _ in bad], wrote=value,
			read=bad[0][1], after_s=th.WRITEBACK_S)
		self.msg.set("%s.%s: wrote %s, read back %s %.1f s later: %s" % (loop_key, field, _g(value), _g(bad[0][1]),
			th.WRITEBACK_S, why))
		if loop_key == self.loop_key:
			self._rows()

	def revert(self, field):
		b = self.app.baseline.get("%s.%s" % (self.loop_key, field))
		if not b or any(v is None for v in b):
			self.msg.set("no baseline yet: it is taken once the firmware has initialised (gains stable and "
				"non-zero for %.1f s after connect, reset or flash). Nothing written." % th.BASELINE_STABLE_S)
			return
		lp = self.loop()
		old = list(self.live.get(field) or [None])
		try:
			for e, v in zip(lp.exprs(field), b):
				self.app.write(e, v)
		except Exception as err:
			self.msg.set("write failed: %s" % err)
			return
		self.app.hist.add("revert", loop=self.loop_key, field=field, instances=lp.exprs(field), old=old[0], new=b[0])
		self.msg.set("Reverted %s.%s to %s" % (self.loop_key, field, _g(b[0])))

	def revert_all(self):
		lp = self.loop()
		for f in lp.fields:
			if lp.readonly(f):
				continue
			b = self.app.baseline.get("%s.%s" % (self.loop_key, f))
			if b and self.live.get(f) and list(self.live[f]) != list(b):
				self.revert(f)

	def clear_integrator(self):
		lp = self.loop()
		if not lp.instances:
			self.msg.set("%s has no PID: no integrator to clear. Nothing written." % lp.title)
			return
		ex = ["%s.integral" % i for i in lp.instances]
		try:
			for e in ex:
				self.app.write(e, 0.0)
		except Exception as err:
			self.msg.set("write failed: %s" % err)
			return
		self.app.hist.add("clear_integrator", loop=self.loop_key, instances=ex)
		self.msg.set("integral = 0 on %d instance(s)" % len(ex))

	def copy_defines(self):
		live = {f: (self.live.get(f) or [None])[0] for f in self.loop().fields}
		lines = define_lines(self.loop(), live)
		text = "\n".join(lines)
		self.clipboard_clear()
		self.clipboard_append(text)
		self.app.hist.add("export", loop=self.loop_key, lines=lines)
		self.msg.set("Copied:\n" + text)

	# --- follow events ----------------------------------------------------------------
	def _follow_event(self, ev):
		ev["clock"] = time.strftime("%H:%M:%S", time.localtime(ev["t"]))
		self.follow_events = (self.follow_events + [ev])[-th.FOLLOW_KEEP:]
		self.app.hist.add("follow_event", **{k: v for k, v in ev.items() if k != "t"})
		self._event_rows()

	def _event_rows(self):
		self.ev_tree.delete(*self.ev_tree.get_children())
		f = lambda v, fmt: "-" if v is None else fmt % v
		for i, e in enumerate(reversed(self.follow_events)):
			self.ev_tree.insert("", "end", iid=str(i), values=(e.get("clock", ""), e["side"], "%.3f" % e["start_abs"],
				f(e["t_to_010"], "%.2f"), f(e["t_to_005"], "%.2f") + ("" if e["end"] == "settled" else " *"),
				"%.3f" % e["overshoot"], f(e["peak_rate"], "%.2f"),
				"-" if e.get("sat_frac") is None else "%d %%" % round(100 * e["sat_frac"]), _g(e["kp"]), _g(e["ki"]),
				_g(e["kd"])))

	def _overlay_trace(self, ev, what):
		tr = ev.get("trace") or []
		if not tr:
			return
		t0, _ = self.scope.span()
		self.scope.set_overlay({E_LAB: [(t0 + 0.5 + dt, v) for dt, v in tr]})
		self.msg.set("Overlay (dashed): %s, |e| from its peak (shown at +0.5 s from the left edge)" % what)

	def overlay_event(self):
		sel = self.ev_tree.selection()
		if not sel:
			self.msg.set("Pick an event in the table first.")
			return
		ev = list(reversed(self.follow_events))[int(sel[0])]
		self._overlay_trace(ev, "event at %s, kp %s kd %s" % (ev.get("clock"), _g(ev["kp"]), _g(ev["kd"])))

	def compare_events(self):
		evs = [e for e in self.app.hist.events() if e.get("type") == "follow_event"][::-1]
		if not evs:
			self.msg.set("No follow events in History yet.")
			return
		w = tk.Toplevel(self)
		w.title("Compare follow events")
		lb = tk.Listbox(w, width=110, height=14, font=("Consolas", 9))
		lb.pack(fill="both", expand=True)
		for e in evs:
			lb.insert("end", "%s  %s" % (e.get("time"), follow.event_line(e)))

		def go():
			sel = lb.curselection()
			if sel:
				e = evs[sel[0]]
				self._overlay_trace(e, "%s (kp %s kd %s)" % (e.get("time"), e.get("kp"), e.get("kd")))
				w.destroy()
		ttk.Button(w, text="Overlay", command=go).pack(pady=4)

	# --- recordings -----------------------------------------------------------------
	def record_columns(self):
		lp = self.loop()
		return "tune-" + self.loop_key, dict(lp.signals), {"loop": self.loop_key, "wheel": self.wheel}

	def _rec_traces(self, folder):
		meta, cols = history.read_recording(folder)
		ts = sorted({t for s in cols.values() for t, _ in s})
		by_t = {t: {} for t in ts}
		for k, s in cols.items():
			for t, v in s:
				by_t[t][k] = v
		out = {}
		for t in ts:
			for lab, v in self.fn(by_t[t]).items():
				if v is not None:
					out.setdefault(lab, []).append((t, v))
		return meta, out

	def show_recording(self, folder, overlay=None):
		meta, _ = history.read_recording(folder)
		if meta.get("loop") and meta["loop"] != self.loop_key:
			self.loop_var.set(meta["loop"])
			self.pick_loop()
		_, tr = self._rec_traces(folder)
		self.scope.load_static(tr)
		if overlay:
			self.overlay(overlay)
		self.app.nb.select(0)

	def overlay(self, folder):
		_, tr = self._rec_traces(folder)
		t0, t1 = self.scope.span()
		first = min((s[0][0] for s in tr.values() if s), default=0.0)
		shift = t0 - first
		self.scope.set_overlay({k: [(t + shift, v) for t, v in s] for k, s in tr.items()})
		self.msg.set("Overlay (dashed): %s, aligned to the left edge of the plot" % folder)

	def compare(self):
		evs = [e for e in self.app.hist.events() if e.get("type") == "recording_stop" and e.get("loop") == self.loop_key]
		if not evs:
			self.msg.set("No recordings of this loop in History yet (Record in the header).")
			return
		w = tk.Toplevel(self)
		w.title("Compare with...")
		lb = tk.Listbox(w, width=90, height=12)
		lb.pack(fill="both", expand=True)
		evs = evs[::-1]
		for e in evs:
			lb.insert("end", "%s  %s  %s rows  %s s" % (e.get("time"), e.get("folder"), e.get("rows"), e.get("seconds")))

		def go():
			sel = lb.curselection()
			if sel:
				self.overlay(evs[sel[0]]["folder"])
				w.destroy()
		ttk.Button(w, text="Overlay", command=go).pack(pady=4)
