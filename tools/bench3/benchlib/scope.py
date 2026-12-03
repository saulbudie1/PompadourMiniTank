"""A small Tk Canvas plot: last N seconds, auto-scaled left axis, optional fixed right axis
(outputs, scaled to max_out), Pause, legend with live values, static overlay traces (dashed).

Written for v3 (v2's scope.py needed its PNG module and had more than this needs); nice_ticks and
fmt_tick follow v2's pngplot.
"""
import collections
import math
import tkinter as tk
from tkinter import ttk

LEGEND_PER_ROW = 4
PALETTE = ["#1565c0", "#c62828", "#2e7d32", "#ef6c00", "#6a1b9a", "#00838f", "#5d4037", "#ad1457"]


def nice_ticks(lo, hi, n=5):
	if hi <= lo:
		return [lo]
	raw = (hi - lo) / max(1, n)
	mag = 10 ** math.floor(math.log10(raw))
	step = next(m * mag for m in (1, 2, 5, 10) if m * mag >= raw)
	t = math.ceil(lo / step) * step
	out = []
	while t <= hi + 1e-12:
		out.append(round(t, 12))
		t += step
	return out


def fmt_tick(v):
	return ("%.0f" % v) if abs(v) >= 100 or v == int(v) else ("%.3g" % v)


class Scope(ttk.Frame):
	def __init__(self, master, seconds=10.0, height=280, colors=None):
		super().__init__(master)
		self.seconds = seconds
		self.data = collections.OrderedDict()  # label -> deque[(t, v)]
		self.axis = {}  # label -> "L" | "R"
		self.right_range = None  # (lo, hi) for the right axis
		self.overlay = {}  # label -> [(t, v)] already shifted to live time
		self.paused = False
		self.frozen = None
		self.colors = {}
		self.c = colors or {"bg": "white", "grid": "#e6e6e6", "fg": "#555"}
		bar = ttk.Frame(self)
		bar.pack(fill="x")
		self.pause_btn = ttk.Button(bar, text="Pause", width=8, command=self.toggle_pause)
		self.pause_btn.pack(side="left")
		self.info = tk.StringVar(value="")
		ttk.Label(bar, textvariable=self.info, foreground="#6b6b6b").pack(side="left", padx=8)
		self.legend = ttk.Frame(self)
		self.legend.pack(fill="x", pady=(2, 2))
		self.canvas = tk.Canvas(self, height=height, bg=self.c["bg"], highlightthickness=0)
		self.canvas.pack(fill="both", expand=True)
		self.legend_vars = {}
		self.canvas.bind("<Configure>", lambda e: self.redraw())

	def set_traces(self, labels, axis=None, right_range=None):
		self.data = collections.OrderedDict((l, collections.deque()) for l in labels)
		self.axis = dict(axis or {})
		self.right_range = right_range
		self.overlay = {}
		for w in self.legend.winfo_children():
			w.destroy()
		self.legend_vars, self.colors = {}, {}
		row = None
		for i, l in enumerate(labels):
			if i % LEGEND_PER_ROW == 0:  # wrap the legend: five or more traces don't fit one row
				row = ttk.Frame(self.legend)
				row.pack(fill="x")
			self.colors[l] = PALETTE[i % len(PALETTE)]
			v = tk.StringVar(value="-")
			self.legend_vars[l] = v
			f = ttk.Frame(row)
			f.pack(side="left", padx=(0, 14))
			tk.Label(f, text=("%s%s" % (l, " (right axis)" if self.axis.get(l) == "R" else "")), fg=self.colors[l],
				font=("Consolas", 9, "bold")).pack(side="left")
			ttk.Label(f, textvariable=v, width=9, font=("Consolas", 9)).pack(side="left")

	def push(self, label, t, v):
		d = self.data.get(label)
		if d is None or v is None or self.paused:
			return
		d.append((t, float(v)))
		lim = t - self.seconds * 3
		while d and d[0][0] < lim:
			d.popleft()

	def load_static(self, cols):
		"""Show a recording: cols {label: [(t, v)]} (pauses the live view)."""
		for l, series in cols.items():
			if l in self.data:
				self.data[l] = collections.deque(series)
		ts = [s[-1][0] for s in cols.values() if s]
		t1 = max(ts) if ts else 0.0
		self.paused = True
		self.pause_btn.configure(text="Resume")
		self.frozen = (t1 - self.seconds, t1)
		self.redraw()

	def set_overlay(self, cols, label_suffix=" (ref)"):
		self.overlay = {l + label_suffix: s for l, s in cols.items()}
		self.redraw()

	def toggle_pause(self):
		self.paused = not self.paused
		self.pause_btn.configure(text="Resume" if self.paused else "Pause")
		self.frozen = self.span() if self.paused else None

	def span(self):
		if self.frozen:
			return self.frozen
		ts = [d[-1][0] for d in self.data.values() if d]
		t1 = max(ts) if ts else 0.0
		return (t1 - self.seconds, t1)

	def window(self, label):
		t0, t1 = self.span()
		return [(t, v) for t, v in self.data.get(label, ()) if t0 <= t <= t1]

	def redraw(self):
		c = self.canvas
		c.delete("all")
		W, H = c.winfo_width(), c.winfo_height()
		if W < 80 or H < 50:
			return
		l, r, t, b = 58, 62 if self.right_range else 10, 8, 20
		pw, ph = W - l - r, H - t - b
		t0, t1 = self.span()
		tt = (t1 - t0) or 1.0
		left = [k for k in self.data if self.axis.get(k, "L") == "L"]
		ys = [v for k in left for tv, v in self.data[k] if t0 <= tv <= t1]
		ys += [v for k, s in self.overlay.items() if self.axis.get(k.split(" (")[0], "L") == "L"
			for tv, v in s if t0 <= tv <= t1]
		lo, hi = (min(ys), max(ys)) if ys else (0.0, 1.0)
		if hi - lo < 1e-9:
			lo, hi = lo - 1, hi + 1
		pad = (hi - lo) * 0.06
		lo, hi = lo - pad, hi + pad
		for v in nice_ticks(lo, hi, 5):
			y = t + (hi - v) / (hi - lo) * ph
			c.create_line(l, y, l + pw, y, fill=self.c["grid"])
			c.create_text(l - 4, y, text=fmt_tick(v), anchor="e", fill=self.c["fg"], font=("Consolas", 8))
		if self.right_range:
			rlo, rhi = self.right_range
			for v in nice_ticks(rlo, rhi, 6):
				y = t + (rhi - v) / (rhi - rlo) * ph
				c.create_text(l + pw + 4, y, text=fmt_tick(v), anchor="w", fill=self.c["fg"], font=("Consolas", 8))
		for rel in nice_ticks(-(t1 - t0), 0.0, 8):
			x = l + (rel + tt) / tt * pw
			c.create_line(x, t, x, t + ph, fill=self.c["grid"])
			c.create_text(x, t + ph + 10, text=fmt_tick(rel) + "s", fill=self.c["fg"], font=("Consolas", 8))
		c.create_rectangle(l, t, l + pw, t + ph, outline="#999")

		def draw(series, color, right, dash=None):
			ylo, yhi = (self.right_range if right else (lo, hi))
			if yhi - ylo < 1e-12:
				yhi = ylo + 1
			step = max(1, len(series) // max(1, pw))
			pts = []
			for i, (tv, v) in enumerate(series):
				if i % step or not (t0 <= tv <= t1):
					continue
				vv = min(max(v, ylo), yhi)
				pts += [l + (tv - t0) / tt * pw, t + (yhi - vv) / (yhi - ylo) * ph]
			if len(pts) >= 4:
				c.create_line(*pts, fill=color, width=1.4, dash=dash)
		for k, s in self.overlay.items():
			base = k.split(" (")[0]
			draw(s, self.colors.get(base, "#888"), self.axis.get(base) == "R", dash=(4, 3))
		for k, d in self.data.items():
			draw(list(d), self.colors[k], self.axis.get(k) == "R")
			if d:
				v = d[-1][1]
				self.legend_vars[k].set("%.4g" % v)
