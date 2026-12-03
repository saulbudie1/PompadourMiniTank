"""Tab 2: Tests. The eight tests on the left (latest verdict from History), the runner on the right.
Any test, any step, any order: Redo and Skip everywhere, nothing locks."""
import time
import tkinter as tk
from tkinter import ttk

from . import analysis as an
from . import history, macros
from .tests_def import BY_ID, TESTS, Ctx, R, motion_check, stick_rate, verdict

COL = {"pass": "#2e7d32", "fail": "#c62828", "warn": "#b58900", "skip": "#777", "partial": "#b58900", "info": "#1565c0"}


class TestsTab(ttk.Frame):
	def __init__(self, nb, app):
		super().__init__(nb, padding=6)
		self.app = app
		self.test, self.idx, self.results = None, 0, {}
		self.rows, self.all_rows, self.capture = [], [], None
		self._t_eval = self._t_live = 0.0
		left = ttk.Frame(self)
		left.pack(side="left", fill="y")
		self.tree = ttk.Treeview(left, columns=("verdict", "date"), height=9, selectmode="browse")
		self.tree.heading("#0", text="Test")
		self.tree.heading("verdict", text="Latest")
		self.tree.heading("date", text="Date")
		self.tree.column("#0", width=250)
		self.tree.column("verdict", width=60)
		self.tree.column("date", width=120)
		self.tree.pack(fill="y")
		self.tree.bind("<<TreeviewSelect>>", lambda e: self.pick())
		for t in TESTS:
			self.tree.insert("", "end", iid=t.tid, text="%s  %s" % (t.tid, t.title), values=("-", "-"))
		ttk.Label(left, text="Any test, any order. Redo / Skip on every step.\nThe remote's right switch is the stop.",
			foreground="#777").pack(anchor="w", pady=8)
		self.run = ttk.Frame(self)
		self.run.pack(side="left", fill="both", expand=True, padx=(10, 0))
		self.title = tk.StringVar(value="Pick a test")
		ttk.Label(self.run, textvariable=self.title, font=("Segoe UI", 12, "bold")).pack(anchor="w")
		self.chips = tk.StringVar()
		ttk.Label(self.run, textvariable=self.chips, font=("Consolas", 9), foreground="#555").pack(anchor="w")
		self.steps = ttk.Treeview(self.run, columns=("status", "result"), height=8, selectmode="browse")
		self.steps.heading("#0", text="Step")
		self.steps.heading("status", text="Status")
		self.steps.heading("result", text="Result")
		self.steps.column("#0", width=200)
		self.steps.column("status", width=70)
		self.steps.column("result", width=620)
		self.steps.pack(fill="x", pady=4)
		self.steps.bind("<<TreeviewSelect>>", lambda e: self._step_clicked())
		for s, c in COL.items():
			self.steps.tag_configure(s, foreground=c)
			self.tree.tag_configure(s, foreground=c)
		self.do = tk.StringVar()
		ttk.Label(self.run, textvariable=self.do, wraplength=900, font=("Segoe UI", 10)).pack(anchor="w", pady=(4, 0))
		self.warn = tk.StringVar()
		tk.Label(self.run, textvariable=self.warn, fg="#e65100", bg=app.theme["bg"], wraplength=900,
			font=("Segoe UI", 10, "bold")).pack(anchor="w")
		self.prompt = tk.StringVar()
		tk.Label(self.run, textvariable=self.prompt, fg="#1565c0", bg=app.theme["bg"], font=("Segoe UI", 16, "bold")).pack(
			anchor="w")
		self.live = tk.StringVar()
		ttk.Label(self.run, textvariable=self.live, font=("Consolas", 9)).pack(anchor="w")
		self.act = ttk.Frame(self.run)
		self.act.pack(fill="x", pady=4)
		self.out = tk.Text(self.run, height=11, font=("Consolas", 9), wrap="word", bg=app.theme["field"],
			fg=app.theme["fg"])
		self.out.pack(fill="both", expand=True)
		nav = ttk.Frame(self.run)
		nav.pack(fill="x", pady=4)
		ttk.Button(nav, text="< Prev", command=lambda: self.go(self.idx - 1)).pack(side="left")
		ttk.Button(nav, text="Redo", command=self.redo).pack(side="left", padx=4)
		ttk.Button(nav, text="Skip", command=self.skip).pack(side="left")
		ttk.Button(nav, text="Next >", command=lambda: self.go(self.idx + 1)).pack(side="left", padx=4)
		if app.demo:
			ttk.Button(nav, text="Demo: act it out", command=self.demo).pack(side="left", padx=12)
		ttk.Button(nav, text="Finish (save to History)", command=self.finish).pack(side="right")
		self.refresh_list()

	# --- list ---------------------------------------------------------------------
	def refresh_list(self):
		last, _ = history.latest_results(self.app.hist.events())
		for t in TESTS:
			e = last.get(t.tid)
			v = e.get("verdict") if e else "-"
			self.tree.item(t.tid, values=(v, (e.get("time", "")[:16].replace("T", " ") if e else "-")),
				tags=(v,) if e else ())

	def pick(self):
		sel = self.tree.selection()
		if not sel:
			return
		self.test = BY_ID[sel[0]]
		self.ctx = Ctx(self.app.ms, self.app.board_ok(), has_expr=self.app.has_expr)
		self.keys = self.test.keys(self.ctx)
		self.results, self.all_rows = {}, []
		self.title.set("%s  %s" % (self.test.tid, self.test.title))
		self._chips_text()
		self.steps.delete(*self.steps.get_children())
		for s in self.test.steps:
			self.steps.insert("", "end", iid=s.sid, text="%s  %s" % (s.sid, s.title), values=("-", ""))
		self.app.update_exprs()
		self.go(0)

	def _chips_text(self):
		"""The test's macros this build has (build options as on / off; another layout's or an older / newer
		build's names are left out, never shown as "(not defined)")."""
		names = macros.visible(self.app.ms, self.test.chips)
		parts = ["%s %s" % (n, self.app.ms.show(n)) for n in names]
		if "REMOTE_PITCH_SPEED" in names:
			r = stick_rate(self.app.ms.value("REMOTE_PITCH_SPEED"))
			if r is not None:
				parts[names.index("REMOTE_PITCH_SPEED")] += " (%.1f rad/s)" % r
		self.chips.set("Build: " + ("   ".join(parts) or "(no build config chips for this test)") +
			("   [board check: %s]" % {True: "matches", False: "DIFFERENT", None: "not done"}[self.app.board_ok()]))

	def on_build(self):
		"""The build macros were re-read (Flash ELF, or the ELF changed): the open test uses them from now on. Step
		results so far stay (History has the ELF hash of each run)."""
		if not self.test:
			return
		self.ctx = Ctx(self.app.ms, self.app.board_ok(), has_expr=self.app.has_expr)
		self.keys = self.test.keys(self.ctx)
		self._chips_text()
		s = self.step()
		self.do.set("%d/%d  %s" % (self.idx + 1, len(self.test.steps), s.text(self.ctx)))
		self.warn.set(s.warning(self.ctx))

	# --- sampler ------------------------------------------------------------------
	def exprs(self):
		return list(self.keys.values()) if self.test else []

	def on_show(self):
		self.refresh_list()

	def on_samples(self, batch):
		if not self.test:
			return
		for t, vals in batch:
			row = (t, {k: vals.get(e) for k, e in self.keys.items()})
			self.rows.append(row)
			self.all_rows.append(row)
		if len(self.rows) > 20000:
			del self.rows[:5000]
		now = time.time()
		step = self.step()
		if now - self._t_live > 0.2:
			self._t_live = now
			last = self.rows[-1][1] if self.rows else {}
			self.live.set("   ".join("%s %s" % (k, _fmt(last.get(k))) for k in step.watch))
		if self.capture:
			t0, dur = self.capture
			sec = time.time() - t0
			if step.prompt:
				self.prompt.set(step.prompt(sec))
			elif dur:
				self.prompt.set("capturing... %.1f s" % max(0.0, dur - sec))
			else:
				self.prompt.set("capturing %.0f s... click Stop when done" % sec)
			if dur and sec >= dur:
				self.stop_capture()
		elif step.kind == "auto" and step.sid not in self.results and now - self._t_eval > 0.3:
			self._t_eval = now
			r = step.evaluate(self.rows, self.ctx)
			if r:
				self.set_result(r)

	# --- steps --------------------------------------------------------------------
	def step(self):
		return self.test.steps[self.idx]

	def _step_clicked(self):
		sel = self.steps.selection()
		if sel:
			i = [s.sid for s in self.test.steps].index(sel[0])
			if i != self.idx:
				self.go(i)

	def go(self, i):
		if not self.test:
			return
		i = max(0, min(len(self.test.steps) - 1, i))
		self.idx = i
		s = self.step()
		self.steps.selection_set(s.sid)
		self.rows, self.capture = [], None
		self.do.set("%d/%d  %s" % (i + 1, len(self.test.steps), s.text(self.ctx)))
		self.warn.set(s.warning(self.ctx))
		self.prompt.set("")
		for w in self.act.winfo_children():
			w.destroy()
		self.field_vars = {}
		self.ctx.fields = {}
		if s.kind == "auto":
			ttk.Label(self.act, text="Automatic: watching the live values for this step.").pack(side="left")
		elif s.kind == "capture":
			ttk.Button(self.act, text="Capture", command=self.start_capture).pack(side="left")
			if s.capture_s is None:
				ttk.Button(self.act, text="Stop", command=self.stop_capture).pack(side="left", padx=4)
			for f in s.fields:  # read at Stop; Enter after Stop re-evaluates the same samples with the new value
				ttk.Label(self.act, text=f).pack(side="left", padx=(14, 2))
				v = tk.StringVar()
				e = ttk.Entry(self.act, textvariable=v, width=8)
				e.pack(side="left")
				e.bind("<Return>", lambda ev: self._refield())
				self.field_vars[f] = v
		elif s.kind == "buttons":
			for f in s.fields:
				ttk.Label(self.act, text=f).pack(side="left")
				v = tk.StringVar()
				ttk.Entry(self.act, textvariable=v, width=18 if f == "note" else 6).pack(side="left", padx=(2, 8))
				self.field_vars[f] = v
			for label, code, status in s.buttons:
				ttk.Button(self.act, text=label, command=lambda l=label, c=code, st=status: self.answer(l, c, st)).pack(
					side="left", padx=2)
		elif s.kind == "points":
			self.points = {}
			self.point_vars = {}
			for pid, what, label in s.points:
				row = ttk.Frame(self.act)
				row.pack(anchor="w", fill="x")
				ttk.Button(row, text=label, width=22, command=lambda p_=pid: self.capture_point(p_)).pack(side="left")
				ttk.Label(row, text=what).pack(side="left", padx=6)
				v = tk.StringVar(value="")
				ttk.Label(row, textvariable=v, font=("Consolas", 9), foreground="#1565c0").pack(side="left", padx=6)
				self.point_vars[pid] = v
		elif s.kind == "summary":
			ttk.Label(self.act, text="Automatic: across this test's steps (updates when a step finishes).").pack(
				side="left")
			ttk.Button(self.act, text="Refresh", command=self._update_summary).pack(side="left", padx=6)
			self._update_summary()
		elif s.kind == "ticks":
			self.tick_vars = []
			for t in s.ticks:
				v = tk.BooleanVar()
				ttk.Checkbutton(self.act, text=t, variable=v).pack(anchor="w")
				self.tick_vars.append((t, v))
			ttk.Button(self.act, text="Done", command=self.ticks_done).pack(anchor="w", pady=2)
		self._show(self.results.get(s.sid))

	def capture_point(self, pid):
		"""points step: median of the last T6_LIMIT_POINT_S of samples for this point; evaluate once all are in."""
		s = self.step()
		pt = an.point(self.rows)
		self.points[pid] = pt
		self.point_vars[pid].set("  ".join("%s %s" % (k, _fmt(v)) for k, v in pt.items()))
		if all(p_ in self.points for p_, _, _ in s.points):
			self.set_result(s.evaluate(self.points, self.ctx))

	def start_capture(self):
		self.rows = []
		self.capture = (time.time(), self.step().capture_s)

	def stop_capture(self):
		if not self.capture:
			return
		self.capture = None
		self.prompt.set("")
		self.ctx.fields = self._field_values()
		r = self.step().evaluate(self.rows, self.ctx)
		self.set_result(r or R("fail", "no_data", "no samples captured"))

	def _field_values(self):
		return {k: v.get().strip() for k, v in self.field_vars.items()}

	def _refield(self):
		"""A field of a finished capture step changed (T8: the watt meter typed after Stop): same samples, new value."""
		s = self.step()
		if s.kind != "capture" or self.capture or s.sid not in self.results or not self.rows:
			return
		self.ctx.fields = self._field_values()
		r = s.evaluate(self.rows, self.ctx)
		if r:
			self.set_result(r)

	def answer(self, label, code, status):
		s = self.step()
		m = {k: v.get() for k, v in self.field_vars.items() if k != "note" and v.get()}
		note = self.field_vars["note"].get() if "note" in self.field_vars else ""
		if any(k.endswith(".rpm") for k in s.watch) and len(s.watch) >= 4:
			sg = an.wheel_signs(self.rows)
			m["wheel_signs"] = " ".join("%s%s" % kv for kv in sg.items())
			m["drove"] = ",".join(w for w, v in sg.items() if v != "0") or "none"
		r = R(status, code, label + (("  (wheels: %s)" % m["wheel_signs"]) if "wheel_signs" in m else ""), m)
		r["note"] = note
		motion_check(s, self.rows, self.ctx, r)
		self.set_result(r)

	def ticks_done(self):
		missing = [t for t, v in self.tick_vars if not v.get()]
		self.set_result(R("fail" if missing else "pass", "fail" if missing else "pass",
			("not ticked: " + "; ".join(missing)) if missing else "all ticked", {"missing": "; ".join(missing)}))

	def set_result(self, r):
		s = self.step()
		self.results[s.sid] = r
		self.steps.item(s.sid, values=(r["status"], r["text"][:120]), tags=(r["status"],))
		self._show(r)
		if s.kind != "summary":
			self._update_summary()

	def _update_summary(self):
		"""Re-evaluate the test's summary step (T8 d) from the other steps' results."""
		for s in self.test.steps:
			if s.kind != "summary":
				continue
			r = s.evaluate({k: v for k, v in self.results.items() if k != s.sid}, self.ctx)
			if r is None:
				continue
			self.results[s.sid] = r
			self.steps.item(s.sid, values=(r["status"], r["text"][:120]), tags=(r["status"],))
			if self.step() is s:
				self._show(r)

	def _show(self, r):
		self.out.delete("1.0", "end")
		if not r:
			return
		self.out.insert("end", "%s: %s\n" % (r["status"].upper(), r["text"]))
		for line in r.get("table") or []:
			self.out.insert("end", "  " + line + "\n")
		for k, v in (r.get("measured") or {}).items():
			self.out.insert("end", "  measured  %-22s %s\n" % (k, _fmt(v)))
		for k, v in (r.get("thresholds") or {}).items():
			self.out.insert("end", "  threshold %-22s %s\n" % (k, _fmt(v)))
		if r.get("note"):
			self.out.insert("end", "  note: %s\n" % r["note"])

	def redo(self):
		if not self.test:
			return
		s = self.step()
		self.results.pop(s.sid, None)
		self.steps.item(s.sid, values=("-", ""), tags=())
		self.go(self.idx)

	def skip(self):
		if not self.test:
			return
		self.set_result(R("skip", "skip", "skipped"))
		self.go(self.idx + 1)

	def demo(self):
		s = self.step() if self.test else None
		script = s.demo_script(self.ctx) if s else []
		if not script:
			return
		self.app.demo_play([(t, {k: v for k, v in c.items() if k != "_click"}) for t, c in script])
		if s.kind == "points":
			for t, c in script:
				if "_click" in c:
					self.after(int(t * 1000), lambda p_=c["_click"]: self.capture_point(p_))
		elif s.kind == "capture":
			self.after(int(s.demo_lead * 1000), self.start_capture)
			if s.capture_s is None:
				self.after(int((max(t for t, _ in script) + 1.0) * 1000), self.stop_capture)
		elif s.kind == "auto":
			self.redo()

	# --- finish ---------------------------------------------------------------------
	def finish(self):
		if not self.test or not self.results:
			return
		app = self.app
		steps = {}
		for s in self.test.steps:
			r = self.results.get(s.sid)
			if r:
				keep = ("status", "code", "codes", "text", "measured", "thresholds", "table", "note")
				steps[s.sid] = {k: r.get(k) for k in keep if k != "codes" or r.get("codes")}
		v = verdict(steps)
		folder = app.hist.new_folder("test", self.test.tid)
		history.write_recording(folder, list(self.keys), self.all_rows, {"test": self.test.tid, "verdict": v,
			"steps": steps, "exprs": self.keys, "session": app.hist.session})
		live = {}
		if app.board:
			try:
				vals = app.board.read(app.loops["wheels"].exprs("kp") + app.loops["pitch"].exprs("kp"))
				live = {"wheels.kp": vals.get(app.loops["wheels"].exprs("kp")[0]),
					"pitch.kp": vals.get(app.loops["pitch"].exprs("kp")[0])}
			except Exception:
				pass
		ctx = {"macros": app.ms.snapshot(), "board_ok": app.board_ok(), "live": live}
		ev, opened, closed = history.record_test_result(app.hist, self.test.tid, v, steps, app.config(), ctx, folder)
		self.refresh_list()
		app.history.refresh()
		acts = {a["uid"]: a for a in history.open_actions(app.hist.events())}
		self.out.delete("1.0", "end")
		self.out.insert("end", "Saved %s: %s  (%s)\n" % (self.test.tid, v.upper(), folder))
		for u in opened:
			a = acts[u]
			self.out.insert("end", "  opened action: %s\n" % a["text"])
			for line in a.get("lines") or []:
				self.out.insert("end", "      %s\n" % line)
		for u in closed:
			self.out.insert("end", "  closed action: %s\n" % acts[u]["text"])
		self.all_rows = []


def _fmt(v):
	if isinstance(v, float):
		return "%.4g" % v
	return str(v)
