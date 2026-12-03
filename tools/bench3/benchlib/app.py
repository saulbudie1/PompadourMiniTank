"""The window: header strip, three tabs, the sampler pump, recording, notes, flashing, settings.

Nothing is written to the robot on connect. The only writes are the Tune tab's gain fields, Clear
integrator and Revert.
"""
import collections
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from . import board as bd
from . import analysis as an
from . import chassis, fw, history, macros, store
from .baseline import Baseline
from .probe import Probe, hint

import thresholds as th

THEMES = {"light": {"bg": "#f4f4f4", "fg": "#202020", "field": "white", "plot": "white", "grid": "#e6e6e6",
		"muted": "#666"},
	"dark": {"bg": "#24262a", "fg": "#e6e6e6", "field": "#2f3237", "plot": "#1d1f22", "grid": "#33363b",
		"muted": "#9a9a9a"}}
GREEN, RED, YELLOW = "#2e7d32", "#c62828", "#b58900"


class App:
	def __init__(self, root, args):
		self.root, self.args = root, args
		self.settings = store.load_settings()
		self.demo = bool(args.demo)
		self.theme = THEMES.get(self.settings.get("theme"), THEMES["light"])
		self._apply_style()
		self.no_elf = bool(getattr(args, "no_elf", False))
		self.elf = Path(args.elf or self.settings.get("elf") or store.default_elf())
		# a demo run never writes to (or sets) the real output root
		out, self.out_note = store.out_root(self.settings, self.demo, getattr(args, "out", None))
		self.hist = history.History(out)
		self.q = collections.deque()
		self.latest, self.baseline, self.board, self.sampler = {}, {}, None, None
		self.board_check, self.recording, self.closing = None, None, False
		self.status = "waiting"
		self._load_elf()
		self.macros_read = (time.strftime("%H:%M:%S"), "start")
		self.elf_watch = None if self.no_elf else store.ElfWatch(self.elf, self.elf_info.get("sha256", ""),
			th.ELF_SETTLE_S)
		self._elf_poll_t = time.time()
		self._syms_demo = None
		self.loops = fw.loops(self.ms, self.has_expr)  # spin: g_spin_rate_max only if the ELF has it (S1)
		self.base = Baseline(self.loops)
		self.baseline = self.base.values  # settled loops only: Revert never sees a pre-init read
		self.ages = collections.deque()  # (wall t, DBUS frame age ms) over the last second
		self.ref_rows = collections.deque()  # (wall t, {REF key: value}) for the referee strip
		self.reverted = {}  # (loop, field) -> why: writes the firmware undid (write-back check), this build
		self.hist.set_build(self.elf_info.get("sha256", ""), self.elf_info.get("head", ""))
		self.hist.start_session(elf=str(self.elf), demo=self.demo, built=self.elf_info.get("built"),
			dirty=self.elf_info.get("dirty"), branch=self.elf_info.get("branch"))
		self.hist.add("build_config", macros=self.config(), source=self.ms.source, note=self.ms.note, reason="start")
		root.title("Bench GUI v3%s" % ("  [DEMO BOARD, History in %s]" % out if self.demo else ""))
		root.protocol("WM_DELETE_WINDOW", self.quit)
		self._build()
		self.connect()
		self.root.after(40, self.pump)

	# --- ELF / macros -----------------------------------------------------------
	def _load_elf(self):
		self.syms, self.elf_obj = None, None
		if self.no_elf:
			self.elf_problem, self.elf_info = "no ELF (--no-elf): build config from this checkout's source", {}
			self.ms = macros.from_source(Path(__file__).resolve().parents[3], "HEAD")
			return
		self.elf_problem, self.elf_info = store.elf_status(self.elf)
		if self.elf.is_file():
			try:
				from .symbols import Symbols
				self.syms = Symbols(self.elf)
				self.elf_obj = self.syms.elf
			except Exception as e:
				self.elf_problem = "can't read the ELF: %s" % e
		repo = store.repo_of(self.elf) if self.elf.is_file() else Path(__file__).resolve().parents[3]
		self.ms = macros.load(self.elf_obj, repo, "HEAD")

	def config(self):
		return self.ms.snapshot()

	def reload_build(self, reason, reconnect=True):
		"""Re-read the build macros (after Flash ELF, or when the ELF's hash changed): header, chips, loops, the
		Tests tab's build context and a build_config event in History (with the new ELF hash). A changed ELF also
		changes the symbol addresses, so a connected board is reconnected (Flash ELF reconnects by itself)."""
		old_hash, old_cfg, old_loops = self.elf_info.get("sha256", ""), self.config(), self.loops
		recon = reconnect and self.board is not None and not self.demo
		if recon and self.sampler:  # it reads with the old build's addresses
			self.sampler.stop()
			self.sampler = None
		self._load_elf()
		new_hash = self.elf_info.get("sha256", "")
		if self.elf_watch:
			self.elf_watch.mark(new_hash)
		self.macros_read = (time.strftime("%H:%M:%S"), reason)
		cfg = self.config()
		changed = sorted(k for k in set(old_cfg) | set(cfg) if old_cfg.get(k) != cfg.get(k))
		self.loops = fw.loops(self.ms, getattr(self, "has_expr", None))
		self.base.loops = self.loops
		if any((self.loops[k].instances, self.loops[k].fields) != (old_loops[k].instances, old_loops[k].fields)
				for k in self.loops):
			self.base.restart("build changed")
		self.reverted.clear()  # a new build: try every field again
		self.hist.set_build(new_hash, self.elf_info.get("head", ""))
		self.hist.add("build_config", macros=cfg, source=self.ms.source, note=self.ms.note, reason=reason,
			old_elf_hash=old_hash, changed=changed)
		self._build_text()
		self._chips()
		self.tune.on_build()
		self.tests.on_build()
		if recon:
			self._reconnect()
		return changed

	def _watch_elf(self, now):
		if self.elf_watch is None or now - self._elf_poll_t < th.ELF_POLL_S:
			return
		self._elf_poll_t = now
		h = self.elf_watch.poll(now)
		if h:
			self.reload_build("ELF hash changed (%s)" % h[:8])

	# --- style -----------------------------------------------------------------
	def _apply_style(self):
		th = self.theme
		st = ttk.Style(self.root)
		st.theme_use("clam")
		st.configure(".", background=th["bg"], foreground=th["fg"], fieldbackground=th["field"])
		st.configure("Treeview", background=th["field"], fieldbackground=th["field"], foreground=th["fg"])
		st.configure("TNotebook.Tab", padding=(14, 4))
		st.configure("Chip.TButton", padding=(4, 1))
		st.configure("Red.TButton", foreground=RED)
		self.root.configure(bg=th["bg"])
		scale = float(self.settings.get("font_scale") or 1.0)
		for name in ("TkDefaultFont", "TkTextFont", "TkHeadingFont", "TkFixedFont", "TkMenuFont"):
			tkfont.nametofont(name).configure(size=int(round(9 * scale)))
		st.configure("Treeview", rowheight=int(tkfont.nametofont("TkDefaultFont").metrics("linespace") * 1.35))

	# --- layout ------------------------------------------------------------------
	def _build(self):
		from .tune import TuneTab
		from .testsui import TestsTab
		from .historyui import HistoryTab
		hdr = ttk.Frame(self.root, padding=(6, 4))
		hdr.pack(fill="x")
		r1 = ttk.Frame(hdr)
		r1.pack(fill="x")
		self.v_probe = tk.StringVar()
		self.l_probe = tk.Label(r1, textvariable=self.v_probe, bg=self.theme["bg"], fg=self.theme["fg"],
			font=("Segoe UI", 9, "bold"))
		self.l_probe.pack(side="left")
		self.l_check = tk.Label(r1, text="board check: waiting", bg=self.theme["bg"], fg=self.theme["muted"],
			font=("Segoe UI", 9, "bold"))
		self.l_check.pack(side="left", padx=14)
		self.l_check.bind("<Button-1>", lambda e: self.board and self.run_board_check())
		r2 = ttk.Frame(hdr)
		r2.pack(fill="x")
		self.v_build = tk.StringVar()
		ttk.Label(r2, textvariable=self.v_build, foreground=self.theme["muted"]).pack(side="left")
		self.l_stale = tk.Label(r2, text="", bg=self.theme["bg"], fg=YELLOW, font=("Segoe UI", 9, "bold"))
		self.l_stale.pack(side="left", padx=8)
		r3 = ttk.Frame(hdr)
		r3.pack(fill="x", pady=(3, 0))
		self.chips = ttk.Frame(r3)
		self.chips.pack(side="left")
		self._chips()
		self.v_robot = tk.StringVar(value="robot: -")
		ttk.Label(hdr, textvariable=self.v_robot, font=("Consolas", 9)).pack(fill="x", pady=(3, 0))
		self.v_ref = tk.StringVar(value="referee: -")
		self.l_ref = tk.Label(hdr, textvariable=self.v_ref, font=("Consolas", 9), bg=self.theme["bg"], fg=self.theme["fg"],
			anchor="w")
		self.l_ref.pack(fill="x")
		r3 = ttk.Frame(hdr)
		r3.pack(fill="x", pady=(1, 0))
		ttk.Button(r3, text="Settings", command=self.settings_dialog).pack(side="right")
		if self.demo:
			ttk.Button(r3, text="Demo panel", command=self.demo_panel).pack(side="right", padx=2)
		self.note_var = tk.StringVar()
		e = ttk.Entry(r3, textvariable=self.note_var, width=28)
		e.pack(side="right", padx=2)
		e.bind("<Return>", lambda ev: self.add_note())
		ttk.Label(r3, text="Note (Enter):").pack(side="right")
		self.rec_btn = ttk.Button(r3, text="Record", command=self.toggle_record)
		self.rec_btn.pack(side="right", padx=4)
		ttk.Button(r3, text="Flash ELF", command=self.flash).pack(side="right", padx=2)
		self.nb = ttk.Notebook(self.root)
		self.nb.pack(fill="both", expand=True, padx=4, pady=4)
		self.tune = TuneTab(self.nb, self)
		self.tests = TestsTab(self.nb, self)
		self.history = HistoryTab(self.nb, self)
		self.tabs = [self.tune, self.tests, self.history]
		for t, name in zip(self.tabs, ("Tune", "Tests", "History")):
			self.nb.add(t, text=name)
		self.nb.bind("<<NotebookTabChanged>>", lambda e: self.on_tab())
		self._build_text()
		self.l_check.configure(cursor="hand2")

	def _build_text(self):
		"""Header line 2: the ELF, its hash (the one every History event carries) and when the macros were read."""
		info = self.elf_info
		self.v_build.set("Build: %s  built %s  git %s%s  ELF %s  [%s, read %s: %s]%s%s" % (
			"(none)" if self.no_elf else self.elf, info.get("built", "-"), info.get("head", "?"),
			" dirty" if info.get("dirty") else "", (info.get("sha256") or "-")[:8], self.ms.source, self.macros_read[0],
			self.macros_read[1], ("  (" + self.ms.note + ")") if self.ms.note else "",
			("  " + self.out_note) if self.out_note else ""))
		p = self.elf_problem or ""
		self.l_stale.configure(text=p if "older" not in p else "ELF older than the source - rebuild?")

	def _chips(self):
		for w in self.chips.winfo_children():
			w.destroy()
		for n in macros.chips(self.ms):
			txt, red = macros.chip_text(self.ms, n)
			ttk.Button(self.chips, text=txt, style="Red.TButton" if red else "Chip.TButton",
				command=self.macro_list).pack(side="left", padx=1)

	def macro_list(self):
		w = tk.Toplevel(self.root)
		w.title("Build config (%s)" % self.ms.source)
		t = tk.Text(w, width=90, height=40, font=("Consolas", 9))
		t.pack(fill="both", expand=True)
		t.insert("end", "Source: %s  %s\n\n" % (self.ms.source, self.ms.note))
		t.insert("end", "Wheel layout: %s\n" % chassis.LAYOUT_TEXT[chassis.layout(self.ms)])
		for line in macros.mult_table(self.ms):
			t.insert("end", line + "\n")
		t.insert("end", "\n")
		for line in macros.config_lines(self.ms):
			t.insert("end", line + "\n")
		t.configure(state="disabled")

	# --- connection ------------------------------------------------------------
	def connect(self):
		self.status = "waiting"
		threading.Thread(target=self._connect_worker, daemon=True).start()

	def _connect_worker(self):
		while not self.closing:
			try:
				if self.demo:
					from . import demo
					if getattr(self, "demo_probe", None) is None:
						img = bd.elf_flash_image(self.elf_obj) if self.elf_obj is not None else None
						self.demo_probe = demo.DemoProbe(self.ms, img)
					board = bd.Board(self.demo_probe, self.demo_probe.syms)
				else:
					if self.syms is None:
						raise RuntimeError(self.elf_problem or "no ELF")
					board = bd.Board(Probe(), self.syms)
				board.read([fw.HEADER["tick"]])  # one read to prove the link; nothing is written
				self.root.after(0, lambda: self._on_connected(board))
				return
			except Exception as e:
				self.status = hint(e) if not isinstance(e, RuntimeError) else str(e)
				time.sleep(2.0)

	def _on_connected(self, board):
		self.board = board
		self.status = "connected"
		self.hist.add("connect", demo=self.demo, baseline_pending=sorted(self.base.pending))
		self.sampler = bd.Sampler(board, self._on_sample, self._on_sampler_error,
			rate_cap=float(self.settings.get("rate_cap_hz") or 0))
		self.update_exprs()
		self.sampler.start()
		self.tune.on_connected()
		self.run_board_check()

	def _on_sample(self, t, vals):
		self.q.append((t, vals))

	def _on_sampler_error(self, e):
		self.status = "reconnecting: " + hint(e)
		self.root.after(0, self._reconnect)

	def _reconnect(self):
		if self.board:
			self.board.close() if not self.demo else None
		self.board, self.sampler = None, None
		self.connect()

	def update_exprs(self):
		if not self.sampler:
			return
		ex = list(fw.HEADER.values()) + self.base.exprs()
		ex += self.tabs[self.nb.index("current")].exprs()
		self.sampler.set_exprs(ex, slow=list(fw.REF.values()))

	def on_tab(self):
		self.update_exprs()
		self.tabs[self.nb.index("current")].on_show()

	# --- board check -------------------------------------------------------------
	def run_board_check(self):
		self.board_check = None
		self.l_check.configure(text="board check: reading flash...", fg=self.theme["muted"])
		board = self.board

		def work():
			try:
				if self.demo:
					img = self.demo_probe.flash_image
				elif self.elf_obj is not None:
					img = bd.elf_flash_image(self.elf_obj)
				else:
					raise RuntimeError("no ELF")
				r = bd.check_flash(img, board.read_mem)
			except Exception as e:
				r = {"error": str(e), "match": None}
			self.root.after(0, lambda: self._board_checked(r))
		threading.Thread(target=work, daemon=True).start()

	def _board_checked(self, r):
		self.board_check = r
		self.hist.add("board_check", **{k: v for k, v in r.items()})
		self.l_check.configure(text=bd.check_text(r), fg=GREEN if r.get("match") else RED if r.get("match") is False
			else YELLOW)

	def board_ok(self):
		return None if not self.board_check else self.board_check.get("match")

	# --- pump --------------------------------------------------------------------
	def pump(self):
		batch = []
		while self.q:
			batch.append(self.q.popleft())
		if batch:
			self._baseline_feed(batch)
			self.latest = batch[-1][1]
			self.tabs[self.nb.index("current")].on_samples(batch)
			if self.recording:
				cols = self.recording["columns"]
				for t, v in batch:
					self.recording["rows"].append((t, {c: v.get(e) for c, e in cols.items()}))
		now = time.time()
		if now - getattr(self, "_hdr_t", 0) > 0.25:
			self._hdr_t = now
			self._header()
		self._watch_elf(now)
		if not self.closing:
			self.root.after(40, self.pump)

	def has_expr(self, expr):
		"""True if expr is in the flashed build's symbols (or on the demo board)."""
		if self.demo:
			if self._syms_demo is None:
				from .demo import DemoSymbols
				self._syms_demo = DemoSymbols()
			syms = self._syms_demo
		else:
			syms = self.syms
		if syms is None:
			return False
		try:
			syms.leaf(expr)
			return True
		except Exception:
			return False

	def _baseline_feed(self, batch):
		"""Every sample: frame age, referee strip row (every 10th sample carries one), baseline and the uwTick reset
		check. (Until this PR the baseline feed sat inside the referee-row pruning loop below: it ran only when an
		old referee row was dropped, never in the first REF_WINDOW_S, and only on the batch's last sample.)"""
		for t, v in batch:
			self.ages.append((t, fw.frame_age(v)))
			if v.get(fw.REF["rx"]) is not None or v.get(fw.REF["txno"]) is not None:  # read every 10th sample
				self.ref_rows.append((t, {k: v.get(e) for k, e in fw.REF.items()}))
			event, settled = self.base.feed(t, v)
			if event == "reset":
				self.hist.add("reset", uptime_ms=v.get(fw.HEADER["tick"]),
					note="uwTick went back: baselines dropped, re-taken once the gains are stable")
				self.update_exprs()
				self.tune.on_baseline()
			if settled:
				self._baseline_settled(settled, v.get(fw.HEADER["tick"]))
		while self.ref_rows and self.ref_rows[0][0] < batch[-1][0] - th.REF_WINDOW_S:
			self.ref_rows.popleft()
		while self.ages and self.ages[0][0] < batch[-1][0] - 1.0:
			self.ages.popleft()

	def _baseline_settled(self, settled, uptime_ms):
		b = {k: v for k, v in self.baseline.items() if k.split(".")[0] in settled}
		self.hist.add("baseline", reason=self.base.reason, loops=settled, uptime_ms=uptime_ms,
			baseline={k: v[0] for k, v in b.items()}, baseline_all=b)
		if not self.base.pending:
			self.update_exprs()
		self.tune.on_baseline()

	def _header(self):
		rate = self.sampler.rate if self.sampler else 0.0
		st = self.status
		col = GREEN if st == "connected" else (RED if "busy" in st.lower() or "reconnect" in st else YELLOW)
		self.v_probe.set("Probe: %s%s" % ("connected (demo board)" if self.demo and st == "connected" else st,
			"   %.0f samples/s" % rate if st == "connected" else ""))
		self.l_probe.configure(fg=col)
		v = self.latest
		if v:
			mode = fw.MODES.get(v.get(fw.HEADER["mode"]), v.get(fw.HEADER["mode"]))
			lsw, rsw = v.get(fw.HEADER["lsw"]), v.get(fw.HEADER["rsw"])
			_, rtxt = fw.remote_state([a for _, a in self.ages], lsw, rsw, th.REMOTE_MAX_AGE_MS)
			p = self.base.pending
			pend = "" if not p else " | baseline: waiting for init" + (
				"" if p == set(self.loops) else " (%s)" % ", ".join(sorted(p)))
			self.v_robot.set("mode %s | R sw %s | L sw %s | remote %s%s" % (mode, fw.switch_text(rsw),
				fw.switch_text(lsw), rtxt, pend))
			silent, stuck = fw.ref_timeouts(self.ms)
			r = an.ref_link(list(self.ref_rows), silent, stuck)
			self.v_ref.set(an.ref_strip_text(r))
			self.l_ref.configure(fg={"ok": GREEN, "no_bytes": RED, "no_frames": RED, "rate": YELLOW}.get(r["code"],
				self.theme["fg"]))

	# --- record / note -----------------------------------------------------------
	def toggle_record(self):
		if self.recording:
			rec, self.recording = self.recording, None
			self.rec_btn.configure(text="Record")
			n = len(rec["rows"])
			dur = rec["rows"][-1][0] - rec["rows"][0][0] if n > 1 else 0
			meta = {"tab": rec["tab"], "loop": rec.get("loop"), "columns": rec["columns"], "rows": n,
				"seconds": round(dur, 2), "rate_hz": round(n / dur, 1) if dur else None, "session": self.hist.session,
				"elf_hash": self.hist.build["elf_hash"], "git_head": self.hist.build["git_head"], **rec.get("meta", {})}
			history.write_recording(rec["folder"], list(rec["columns"]), rec["rows"], meta)
			self.hist.add("recording_stop", folder=str(rec["folder"]), tab=rec["tab"], loop=rec.get("loop"),
				rows=n, seconds=round(dur, 2))
			return
		tab = self.tabs[self.nb.index("current")]
		name, cols, meta = tab.record_columns()
		if not cols:
			messagebox.showinfo("Record", "Nothing plotted on this tab to record.")
			return
		folder = self.hist.new_folder("rec", name)
		self.recording = {"tab": name, "columns": cols, "rows": [], "folder": folder, "loop": meta.get("loop"),
			"meta": meta}
		self.hist.add("recording_start", folder=str(folder), tab=name, loop=meta.get("loop"), columns=cols)
		self.rec_btn.configure(text="Stop recording")

	def add_note(self):
		t = self.note_var.get().strip()
		if t:
			self.hist.add("note", text=t)
			self.note_var.set("")

	# --- writes (the only ones) --------------------------------------------------
	def write(self, expr, value):
		if not self.board:
			raise RuntimeError("not connected")
		self.board.write(expr, value)

	# --- flash --------------------------------------------------------------------
	def flash(self):
		if self.sampler:
			self.sampler.stop()
		self.status = "flashing..."

		def work():
			if self.board and not self.demo:
				self.board.close()
			if self.demo:
				self.demo_probe.toggles["different_build"] = False
				self.demo_probe.reset()
				ok, log = True, "demo board: pretend-flashed %s" % self.elf
				time.sleep(1.0)
			else:
				ok, log = store.flash(self.elf)
			self.root.after(0, lambda: self._flashed(ok, log))
		threading.Thread(target=work, daemon=True).start()

	def _flashed(self, ok, log):
		self.hist.add("flash", ok=ok, elf=str(self.elf), elf_hash_flashed=store.elf_hash(self.elf), log=log[-1500:])
		if ok:  # the board reset: gains read 0 until init, so no baseline until then
			self.base.restart("flash")
			if not self.no_elf:  # the macros of the build that is on the board now (the ELF may have been rebuilt)
				self.reload_build("Flash ELF", reconnect=False)
				if self.demo and getattr(self, "demo_probe", None):
					self.demo_probe.load_build(self.ms, bd.elf_flash_image(self.elf_obj) if self.elf_obj else None)
					self.demo_probe.reset()  # init again, with the new build's gains
			self.reverted.clear()  # a new build: try every field again
			self.tune.on_baseline()
		if not ok:
			messagebox.showerror("Flash ELF", log[-1500:])
		self.board, self.sampler = None, None
		self.connect()

	# --- settings / demo -----------------------------------------------------------
	def settings_dialog(self):
		w = tk.Toplevel(self.root)
		w.title("Settings")
		f = ttk.Frame(w, padding=10)
		f.pack()
		vs = {k: tk.StringVar(value=str(self.settings.get(k, ""))) for k in ("out_root", "font_scale", "rate_cap_hz",
			"theme", "elf")}
		if self.demo:  # the demo shows where its History goes; the real output root is not touched
			vs["out_root"].set(str(self.hist.root))
		rows = [("Output root (demo: its own, read-only)" if self.demo else "Output root (restart to apply)",
			"out_root"),
			("ELF (empty = this checkout's Debug build)", "elf"),
			("Font scale", "font_scale"), ("Sample-rate cap (Hz, 0 = none)", "rate_cap_hz"),
			("Theme (light / dark, restart)", "theme")]
		for i, (label, k) in enumerate(rows):
			ttk.Label(f, text=label).grid(row=i, column=0, sticky="w")
			ttk.Entry(f, textvariable=vs[k], width=50, state="readonly" if self.demo and k == "out_root" else
				"normal").grid(row=i, column=1, sticky="ew")
		if not self.demo:
			ttk.Button(f, text="Browse...", command=lambda: vs["out_root"].set(filedialog.askdirectory() or
				vs["out_root"].get())).grid(row=0, column=2)

		def save():
			for k, v in vs.items():
				if self.demo and k == "out_root":
					continue
				self.settings[k] = v.get().strip()
			try:
				self.settings["font_scale"] = float(self.settings["font_scale"])
				self.settings["rate_cap_hz"] = float(self.settings["rate_cap_hz"])
			except ValueError:
				pass
			store.save_settings(self.settings, keep=("out_root",) if self.demo else ())
			self._apply_style()
			if self.sampler:
				self.sampler.rate_cap = float(self.settings.get("rate_cap_hz") or 0)
			w.destroy()
		ttk.Button(f, text="Save", command=save).grid(row=len(rows), column=1, sticky="e", pady=6)

	def demo_panel(self):
		from . import demo
		if getattr(self, "demo_probe", None):
			demo.open_panel(self.root, self.demo_probe)

	def demo_play(self, script):
		if self.demo and getattr(self, "demo_probe", None):
			self.demo_probe.play(script)

	def quit(self):
		self.closing = True
		if self.recording:
			self.toggle_record()
		self.hist.add("session_end")
		if self.sampler:
			self.sampler.stop()
		if self.board and not self.demo:
			self.board.close()
		self.root.destroy()
