"""Tab 3: History. Where we are, open actions, the timeline; diff sessions; pack for Claude."""
import datetime
import json
import os
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk

from . import fw, history


class HistoryTab(ttk.Frame):
	def __init__(self, nb, app):
		super().__init__(nb, padding=6)
		self.app = app
		self.evs = []
		# 1. where we are
		f1 = ttk.Labelframe(self, text="Where we are", padding=4)
		f1.pack(fill="x")
		self.card = tk.Text(f1, height=8, font=("Consolas", 9), bg=app.theme["field"], fg=app.theme["fg"], wrap="none")
		self.card.pack(fill="x")
		# 2. actions
		f2 = ttk.Labelframe(self, text="Actions (from rules.py)", padding=4)
		f2.pack(fill="x", pady=4)
		bar = ttk.Frame(f2)
		bar.pack(fill="x")
		self.act_filter = tk.StringVar(value="open")
		for v in ("open", "all"):
			ttk.Radiobutton(bar, text=v, value=v, variable=self.act_filter, command=self.refresh).pack(side="left")
		ttk.Button(bar, text="Copy config lines", command=self.copy_lines).pack(side="left", padx=8)
		ttk.Button(bar, text="Close with note...", command=self.close_action).pack(side="left")
		self.acts = ttk.Treeview(f2, columns=("status", "from", "opened", "lines"), height=5, selectmode="browse")
		for c, w, h in (("#0", 520, "Action"), ("status", 60, "Status"), ("from", 160, "From"),
				("opened", 140, "Opened"), ("lines", 360, "Suggested config line(s)")):
			self.acts.heading(c, text=h)
			self.acts.column(c, width=w)
		self.acts.tag_configure("closed", foreground="#888")
		self.acts.pack(fill="x")
		# 3. timeline
		f3 = ttk.Labelframe(self, text="Timeline (newest first)", padding=4)
		f3.pack(fill="both", expand=True)
		fb2 = ttk.Frame(f3)
		fb2.pack(fill="x")
		fb = ttk.Frame(f3)
		fb.pack(fill="x", pady=(2, 2))
		self.f_type, self.f_test, self.f_loop, self.f_sess, self.f_text = (tk.StringVar() for _ in range(5))
		for label, var, vals, w in (("type", self.f_type, [""] + history.TYPES, 16),
				("test", self.f_test, [""] + history.TESTS, 5), ("loop", self.f_loop, [""] + fw.LOOP_ORDER, 9)):
			ttk.Label(fb, text=label).pack(side="left")
			cb = ttk.Combobox(fb, textvariable=var, values=vals, width=w, state="readonly")
			cb.pack(side="left", padx=(2, 8))
			cb.bind("<<ComboboxSelected>>", lambda e: self.refresh())
		ttk.Label(fb, text="session").pack(side="left")
		self.sess_cb = ttk.Combobox(fb, textvariable=self.f_sess, width=22, state="readonly")
		self.sess_cb.pack(side="left", padx=(2, 8))
		self.sess_cb.bind("<<ComboboxSelected>>", lambda e: self.refresh())
		ttk.Label(fb, text="search").pack(side="left")
		e = ttk.Entry(fb, textvariable=self.f_text, width=18)
		e.pack(side="left", padx=2)
		e.bind("<Return>", lambda ev: self.refresh())
		ttk.Button(fb2, text="Open recording in Tune", command=self.open_tune).pack(side="left")
		ttk.Button(fb2, text="Overlay two recordings", command=self.overlay_two).pack(side="left", padx=2)
		ttk.Button(fb2, text="Diff sessions...", command=self.diff).pack(side="left", padx=2)
		ttk.Button(fb2, text="Pack for Claude...", command=self.pack_dialog).pack(side="left", padx=2)
		body = ttk.Frame(f3)
		body.pack(fill="both", expand=True)
		self.tl = ttk.Treeview(body, columns=("type", "what"), height=10, selectmode="extended")
		self.tl.heading("#0", text="Time")
		self.tl.heading("type", text="Type")
		self.tl.heading("what", text="What")
		self.tl.column("#0", width=200, stretch=False)
		self.tl.column("type", width=120, stretch=False)
		self.tl.column("what", width=520)
		self.tl.pack(side="left", fill="both", expand=True)
		self.tl.bind("<<TreeviewSelect>>", lambda e: self.details())
		self.det = tk.Text(body, width=60, font=("Consolas", 9), bg=app.theme["field"], fg=app.theme["fg"])
		self.det.pack(side="left", fill="both", expand=True, padx=(6, 0))
		app.hist.listeners.append(lambda ev: self.after(0, self._maybe_refresh))
		self._dirty = True
		self.refresh()

	# --- sampler interface (History reads nothing from the robot) ---------------
	def exprs(self):
		return []

	def on_show(self):
		self.refresh()

	def on_samples(self, batch):
		pass

	def record_columns(self):
		return "history", {}, {}

	def _maybe_refresh(self):
		if self.app.nb.index("current") == 2:
			self.refresh()

	# --- refresh ------------------------------------------------------------------
	def refresh(self):
		self.evs = self.app.hist.events()
		self._card()
		self._actions()
		self._timeline()

	def _card(self):
		tune = self.app.tune
		live, base = {}, {}
		for f, vs in tune.live.items():
			if vs and vs[0] is not None:
				live["%s.%s" % (tune.loop_key, f)] = vs[0]
				b = self.app.baseline.get("%s.%s" % (tune.loop_key, f))
				base["%s.%s" % (tune.loop_key, f)] = b[0] if b else None
		lines = history.where_we_are(self.evs, live, base, self.app.config())
		self.card.delete("1.0", "end")
		self.card.insert("end", "\n".join(lines))

	def _actions(self):
		self.acts.delete(*self.acts.get_children())
		self.act_list = [a for a in history.open_actions(self.evs) if self.act_filter.get() == "all" or
			a["status"] == "open"]
		for a in self.act_list:
			self.acts.insert("", "end", iid=a["uid"], text=a.get("text", a.get("id")), values=(a["status"],
				"%s %s %s" % (a.get("test"), a.get("step"), a.get("code")), (a.get("opened") or "")[:16].replace("T", " "),
				" | ".join(" ".join(l.split()) for l in a.get("lines") or [])), tags=(a["status"],))

	def _timeline(self):
		sess = history.sessions(self.evs)
		self.sess_cb.configure(values=[""] + [s for s, _, _ in sess])
		evs = history.filter_events(self.evs, self.f_type.get() or None, self.f_test.get() or None,
			self.f_loop.get() or None, self.f_sess.get() or None, self.f_text.get().strip() or None)
		self.tl.delete(*self.tl.get_children())
		self.tl_evs = {}
		for i, e in enumerate(reversed(evs[-2000:])):
			iid = "e%d" % i
			self.tl_evs[iid] = e
			self.tl.insert("", "end", iid=iid, text=e.get("time", "").replace("T", " "), values=(e["type"].replace("_", " "),
				_what(e)))

	# --- actions --------------------------------------------------------------------
	def _sel_action(self):
		sel = self.acts.selection()
		return next((a for a in self.act_list if a["uid"] == sel[0]), None) if sel else None

	def copy_lines(self):
		a = self._sel_action()
		if not a:
			return
		text = "\n".join(a.get("lines") or []) or a.get("text", "")
		self.clipboard_clear()
		self.clipboard_append("%s\n%s" % (a.get("text"), text) if a.get("lines") else text)

	def close_action(self):
		a = self._sel_action()
		if not a or a["status"] != "open":
			return
		note = simpledialog.askstring("Close action", "Note (why it is closed):", parent=self)
		if note:
			self.app.hist.add("action_closed", uid=a["uid"], how="manual", note=note)
			self.refresh()

	# --- timeline -------------------------------------------------------------------
	def _sel_events(self):
		return [self.tl_evs[i] for i in self.tl.selection()]

	def details(self):
		evs = self._sel_events()
		self.det.delete("1.0", "end")
		if not evs:
			return
		e = evs[0]
		t = e["type"]
		if t == "test_result":
			self.det.insert("end", "%s %s  (%s)\n" % (e["test"], e.get("verdict"), e.get("folder")))
			for sid, s in (e.get("steps") or {}).items():
				self.det.insert("end", "\n%s: %s  %s\n" % (sid, s.get("status"), s.get("text")))
				for k, v in (s.get("measured") or {}).items():
					self.det.insert("end", "   measured  %s = %s\n" % (k, v))
				for k, v in (s.get("thresholds") or {}).items():
					self.det.insert("end", "   threshold %s = %s\n" % (k, v))
				for line in s.get("table") or []:
					self.det.insert("end", "   %s\n" % line)
		elif t in ("gain_write", "revert"):
			self.det.insert("end", "%s.%s\nbefore: %s\nafter:  %s\ninstances: %s\n" % (e.get("loop"), e.get("field"),
				e.get("old"), e.get("new"), ", ".join(e.get("instances") or [])))
		elif t in ("session_start", "build_config", "board_check", "connect"):
			s = e.get("session")
			cfg = history.session_config(self.evs, s)
			chk = next((x for x in self.evs if x.get("session") == s and x["type"] == "board_check"), None)
			self.det.insert("end", "session %s\nELF %s  git %s\nboard check: %s\n\nbuild config:\n" % (s, e.get("elf_hash"),
				e.get("git_head"), "-" if not chk else ("match" if chk.get("match") else "DIFFERENT" if chk.get("match")
				is False else chk.get("error"))))
			for k, v in sorted(cfg.items()):
				self.det.insert("end", "  %-24s %s\n" % (k, v))
		else:
			self.det.insert("end", json.dumps(e, indent=1, default=str))

	def _recordings(self):
		return [e for e in self._sel_events() if e["type"] in ("recording_stop", "recording_start") and e.get("folder")
			and os.path.isfile(os.path.join(e["folder"], "data.csv"))]

	def open_tune(self):
		r = self._recordings()
		if r:
			self.app.tune.show_recording(r[0]["folder"])

	def overlay_two(self):
		r = self._recordings()
		if len(r) >= 2:
			self.app.tune.show_recording(r[0]["folder"], overlay=r[1]["folder"])
		else:
			messagebox.showinfo("Overlay two", "Select two recordings (Ctrl-click) of the same loop.")

	def diff(self):
		sess = [s for s, _, _ in history.sessions(self.evs)]
		if len(sess) < 2:
			messagebox.showinfo("Diff sessions", "Need two sessions.")
			return
		w = tk.Toplevel(self)
		w.title("Diff two sessions")
		a, b = tk.StringVar(value=sess[1]), tk.StringVar(value=sess[0])
		top = ttk.Frame(w)
		top.pack(fill="x")
		for v in (a, b):
			ttk.Combobox(top, textvariable=v, values=sess, width=26, state="readonly").pack(side="left", padx=4)
		t = tk.Text(w, width=100, height=30, font=("Consolas", 9))
		t.pack(fill="both", expand=True)

		def go():
			t.delete("1.0", "end")
			t.insert("end", "\n".join(history.diff_sessions(self.app.hist.events(), a.get(), b.get())))
		ttk.Button(top, text="Diff", command=go).pack(side="left")
		go()

	def pack_dialog(self):
		sess = history.sessions(self.evs)
		w = tk.Toplevel(self)
		w.title("Pack for Claude")
		ttk.Label(w, text="Sessions to pack (default: today's):").pack(anchor="w")
		lb = tk.Listbox(w, selectmode="extended", width=60, height=12)
		lb.pack(fill="both", expand=True)
		today = datetime.date.today().isoformat()
		for i, (s, t, n) in enumerate(sess):
			lb.insert("end", "%s  %s  (%d events)" % (s, t, n))
			if t.startswith(today):
				lb.selection_set(i)

		def go():
			sel = {sess[i][0] for i in lb.curselection()}
			if not sel:
				return
			tune = self.app.tune
			live = {"%s.%s" % (tune.loop_key, f): v[0] for f, v in tune.live.items() if v}
			base = {k: (self.app.baseline.get(k) or [None])[0] for k in live}
			p = history.pack(self.app.hist, sel, live_gains=live, baseline=base, config_now=self.app.config())
			w.destroy()
			messagebox.showinfo("Pack for Claude", "Wrote %s" % p)
		ttk.Button(w, text="Make zip", command=go).pack(pady=4)


def _what(e):
	t = e["type"]
	if t == "test_result":
		return "%s %s" % (e.get("test"), e.get("verdict"))
	if t in ("gain_write", "revert"):
		return "%s.%s %s -> %s" % (e.get("loop"), e.get("field"), e.get("old"), e.get("new"))
	if t == "clear_integrator":
		return "%s integral = 0" % e.get("loop")
	if t == "note":
		return e.get("text", "")
	if t in ("recording_start", "recording_stop"):
		return "%s %s %s" % (e.get("tab"), e.get("loop") or "", e.get("folder", ""))
	if t == "board_check":
		return "match" if e.get("match") else ("DIFFERENT build" if e.get("match") is False else e.get("error", ""))
	if t in ("action_opened",):
		return (e.get("action") or {}).get("text", "")
	if t == "action_closed":
		return "%s (%s) %s" % (e.get("uid"), e.get("how"), e.get("note", ""))
	if t == "flash":
		return "ok" if e.get("ok") else "FAILED"
	if t == "baseline":
		return "%s (after %s, board up %s ms)" % (", ".join(e.get("loops") or []), e.get("reason"), e.get("uptime_ms"))
	if t == "reset":
		return "board reset (uwTick %s): baselines re-taken after init" % e.get("uptime_ms")
	if t == "follow_event":
		f = lambda v: "-" if v is None else "%.2f" % v
		return "follow %s: start %.3f rad, to 0.05 %s s, overshoot %.3f rad, kp %s kd %s" % (e.get("side"),
			e.get("start_abs") or 0, f(e.get("t_to_005")), e.get("overshoot") or 0, e.get("kp"), e.get("kd"))
	if t == "write_reverted":
		return "%s.%s: wrote %s, read back %s after %.1f s: the firmware rewrites it (rebuild needed)" % (
			e.get("loop"), e.get("field"), e.get("wrote"), e.get("read"), e.get("after_s") or 0)
	if t == "export":
		return "; ".join(e.get("lines") or [])
	if t == "session_start":
		return "%s%s" % (e.get("elf"), " (demo)" if e.get("demo") else "")
	return ""
