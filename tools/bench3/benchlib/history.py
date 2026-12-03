"""History: one append-only history.jsonl plus a folder per recording / test run.

Every event: {"type", "time" (ISO), "ts" (epoch s), "session", "elf_hash", "git_head", ...}.
Lines are never rewritten or deleted; a correction is a new event.
"""
import csv
import datetime
import json
import os
import threading
import time
import uuid
import zipfile
from pathlib import Path

import rules

TYPES = ["session_start", "session_end", "connect", "baseline", "reset", "board_check", "flash", "build_config", "gain_write",
	"revert", "clear_integrator", "recording_start", "recording_stop", "test_result", "note", "export",
	"action_opened", "action_closed", "follow_event", "write_reverted"]
TESTS = ["T1", "T2", "T3", "T4", "T5", "T6", "T7", "T8"]


class History:
	def __init__(self, root):
		self.root = Path(root)
		self.root.mkdir(parents=True, exist_ok=True)
		self.path = self.root / "history.jsonl"
		self.lock = threading.Lock()
		self.session = None
		self.build = {"elf_hash": "", "git_head": ""}
		self.listeners = []

	# --- writing ---------------------------------------------------------
	def start_session(self, **info):
		self.session = datetime.datetime.now().strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:4]
		return self.add("session_start", **info)

	def set_build(self, elf_hash, git_head):
		self.build = {"elf_hash": elf_hash or "", "git_head": git_head or ""}

	def add(self, type_, **fields):
		now = time.time()
		ev = {"type": type_, "time": datetime.datetime.fromtimestamp(now).isoformat(timespec="seconds"),
			"ts": round(now, 3), "session": self.session or "", **self.build}
		ev.update(fields)
		line = json.dumps(ev, default=str)
		with self.lock:
			with open(self.path, "a", encoding="utf-8") as f:
				f.write(line + "\n")
		for cb in list(self.listeners):
			try:
				cb(ev)
			except Exception:
				pass
		return ev

	def new_folder(self, kind, label):
		stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
		d = self.root / ("%s_%s_%s" % (stamp, kind, "".join(c if c.isalnum() else "-" for c in label)[:30]))
		d.mkdir(parents=True, exist_ok=True)
		return d

	# --- reading ---------------------------------------------------------
	def events(self):
		out = []
		if not self.path.is_file():
			return out
		with self.lock:
			with open(self.path, encoding="utf-8") as f:
				for line in f:
					line = line.strip()
					if line:
						try:
							out.append(json.loads(line))
						except ValueError:
							pass
		return out


def filter_events(evs, type_=None, test=None, loop=None, session=None, text=None):
	out = []
	for e in evs:
		if type_ and e.get("type") != type_:
			continue
		if test and e.get("test") != test:
			continue
		if loop and e.get("loop") != loop:
			continue
		if session and e.get("session") != session:
			continue
		if text and text.lower() not in json.dumps(e, default=str).lower():
			continue
		out.append(e)
	return out


def sessions(evs):
	"""[(session id, first time, n events)] newest first."""
	seen = {}
	for e in evs:
		s = e.get("session") or ""
		if s not in seen:
			seen[s] = [e.get("time", ""), 0]
		seen[s][1] += 1
	return sorted(((s, t, n) for s, (t, n) in seen.items()), key=lambda r: r[1], reverse=True)


def latest_results(evs):
	"""{test: last test_result event} and {test: last passing test_result event}."""
	last, last_pass = {}, {}
	for e in evs:
		if e.get("type") == "test_result":
			last[e["test"]] = e
			if e.get("verdict") == "pass":
				last_pass[e["test"]] = e
	return last, last_pass


def open_actions(evs):
	"""Replay action_opened / action_closed -> [action dict with 'status' open|closed], newest first."""
	acts = {}
	for e in evs:
		if e.get("type") == "action_opened":
			a = dict(e.get("action") or {})
			a.update({"uid": e["uid"], "status": "open", "opened": e.get("time"), "result": e.get("result_ts"),
				"config": e.get("config") or {}, "session": e.get("session")})
			acts[e["uid"]] = a
		elif e.get("type") == "action_closed" and e.get("uid") in acts:
			acts[e["uid"]].update({"status": "closed", "closed": e.get("time"), "close_note": e.get("note", ""),
				"close_how": e.get("how", "")})
	return sorted(acts.values(), key=lambda a: a.get("opened") or "", reverse=True)


def record_test_result(hist, test, verdict, steps, config, ctx, folder=None, measured=None):
	"""Append a test_result, close actions it fixes, open the ones it raises. -> (event, opened, closed)."""
	ev = hist.add("test_result", test=test, verdict=verdict, steps=steps, config=config,
		folder=str(folder) if folder else "", measured=measured or {})
	evs = hist.events()
	closed = []
	for a in open_actions(evs):
		if a["status"] != "open":
			continue
		for sid, s in steps.items():
			if rules.should_close(a, test, sid, s.get("status"), config):
				why = ("on a build where %s changed" % ", ".join(a["macros"])) if a.get("macros") and not \
					a.get("live") else "again"
				hist.add("action_closed", uid=a["uid"], how="auto", note="%s %s passed %s" % (test, sid, why),
					result_ts=ev["ts"])
				closed.append(a["uid"])
				break
	opened = []
	still_open = {a["id"] for a in open_actions(hist.events()) if a["status"] == "open"}
	for act in rules.actions_for(test, steps, ctx):
		if act["id"] in still_open:
			continue
		uid = "%s@%s" % (act["id"], ev["ts"])
		hist.add("action_opened", uid=uid, action=act, result_ts=ev["ts"], config=config, test=test)
		opened.append(uid)
		still_open.add(act["id"])
	return ev, opened, closed


# --- gains, configs, diff --------------------------------------------------
def session_gains(evs, session):
	"""{loop.field: value} at the end of a session: baselines (once the firmware had initialised; older
	files kept them on connect), then gain writes."""
	g = {}
	for e in evs:
		if e.get("session") != session:
			continue
		if e.get("type") in ("connect", "baseline"):
			g.update(e.get("baseline") or {})
		elif e.get("type") in ("gain_write", "revert"):
			g["%s.%s" % (e["loop"], e["field"])] = e.get("new")
	return g


def session_config(evs, session):
	for e in evs:
		if e.get("session") == session and e.get("type") == "build_config":
			return e.get("macros") or {}
	return {}


def diff_sessions(evs, a, b):
	"""Lines: config and gain differences between two sessions."""
	out = ["Build config: %s vs %s" % (a, b)]
	ca, cb = session_config(evs, a), session_config(evs, b)
	n = 0
	for k in sorted(set(ca) | set(cb)):
		if ca.get(k) != cb.get(k):
			out.append("  %-24s %-26s %s" % (k, ca.get(k, "-"), cb.get(k, "-")))
			n += 1
	if not n:
		out.append("  (same)")
	out.append("Gains at the end of each session:")
	ga, gb = session_gains(evs, a), session_gains(evs, b)
	n = 0
	for k in sorted(set(ga) | set(gb)):
		if ga.get(k) != gb.get(k):
			out.append("  %-24s %-26s %s" % (k, _g(ga.get(k)), _g(gb.get(k))))
			n += 1
	if not n:
		out.append("  (same)")
	return out


def _g(v):
	return "-" if v is None else ("%.6g" % v if isinstance(v, float) else str(v))


# --- recordings -------------------------------------------------------------
def write_recording(folder, columns, rows, meta):
	folder = Path(folder)
	folder.mkdir(parents=True, exist_ok=True)
	with open(folder / "data.csv", "w", newline="") as f:
		w = csv.writer(f)
		w.writerow(["t"] + columns)
		for t, vals in rows:
			w.writerow([round(t, 4)] + [vals.get(c, "") for c in columns])
	(folder / "meta.json").write_text(json.dumps(meta, indent=2, default=str))


def read_recording(folder):
	"""-> (meta, {column: [(t, value)]})"""
	folder = Path(folder)
	meta = json.loads((folder / "meta.json").read_text()) if (folder / "meta.json").is_file() else {}
	cols = {}
	with open(folder / "data.csv", newline="") as f:
		r = csv.reader(f)
		hdr = next(r)
		for c in hdr[1:]:
			cols[c] = []
		for row in r:
			t = float(row[0])
			for c, v in zip(hdr[1:], row[1:]):
				if v != "":
					cols[c].append((t, float(v)))
	return meta, cols


# --- where we are / pack ------------------------------------------------------
def where_we_are(evs, live_gains=None, baseline=None, config_now=None):
	"""Lines for the 'Where we are' card."""
	last, last_pass = latest_results(evs)
	out = []
	for t in TESTS:
		e = last.get(t)
		if e is None:
			out.append("%s  not run" % t)
			continue
		line = "%s  %-5s %s  build %s %s" % (t, e.get("verdict", "?"), e.get("time", "")[:16].replace("T", " "),
			e.get("git_head", "?"), (e.get("elf_hash") or "")[:8])
		p = last_pass.get(t)
		if p and config_now:
			changed = [k for k in sorted(set(p.get("config") or {}) | set(config_now))
				if (p.get("config") or {}).get(k) != config_now.get(k)]
			if changed:
				line += "   changed since it last passed: " + ", ".join(changed[:6]) + (" ..." if len(changed) > 6 else "")
		out.append(line)
	if live_gains and baseline:
		diffs = ["%s %s -> %s" % (k, _g(baseline.get(k)), _g(v)) for k, v in sorted(live_gains.items())
			if baseline.get(k) is not None and v is not None and abs(v - baseline[k]) > 1e-9 * max(1, abs(v))]
		out.append("Live gains vs baseline: " + ("; ".join(diffs) if diffs else "all at baseline"))
	return out


def summary_md(evs, sel_sessions, live_gains=None, baseline=None, config_now=None):
	sel = [e for e in evs if e.get("session") in sel_sessions]
	L = ["# Bench GUI v3 summary", "", "Sessions: " + ", ".join(sorted(sel_sessions)), "",
		"## Where we are", ""]
	L += ["    " + l for l in where_we_are(evs, live_gains, baseline, config_now)]
	L += ["", "## Open actions", ""]
	acts = [a for a in open_actions(evs) if a["status"] == "open"]
	for a in acts:
		L.append("- **%s** %s (from %s %s, opened %s)" % (a["id"], a["text"], a.get("test"), a.get("step"),
			a.get("opened")))
		for l in a.get("lines") or []:
			L.append("      %s" % l)
	if not acts:
		L.append("(none)")
	L += ["", "## Test results", ""]
	for e in sel:
		if e.get("type") == "test_result":
			L.append("### %s %s (%s, build %s)" % (e["test"], e.get("verdict"), e.get("time"), e.get("git_head")))
			for sid, s in (e.get("steps") or {}).items():
				m = s.get("measured") or {}
				th = s.get("thresholds") or {}
				L.append("- %s: %s %s%s%s" % (sid, s.get("status"), s.get("code", ""),
					("  measured " + ", ".join("%s=%s" % (k, _g(v)) for k, v in m.items())) if m else "",
					("  thresholds " + ", ".join("%s=%s" % (k, _g(v)) for k, v in th.items())) if th else ""))
				if s.get("note"):
					L.append("  note: %s" % s["note"])
	L += ["", "## Gain changes", ""]
	for e in sel:
		if e.get("type") in ("gain_write", "revert", "clear_integrator"):
			L.append("- %s %s %s.%s %s -> %s" % (e.get("time"), e["type"], e.get("loop"), e.get("field", ""),
				_g(e.get("old")), _g(e.get("new"))))
	L += ["", "## Build config", ""]
	for s in sorted(sel_sessions):
		c = session_config(evs, s)
		if c:
			L.append("%s: " % s + ", ".join("%s=%s" % kv for kv in sorted(c.items())))
	L += ["", "## Notes", ""]
	for e in sel:
		if e.get("type") == "note":
			L.append("- %s %s" % (e.get("time"), e.get("text")))
	return "\n".join(L) + "\n"


def pack(hist, sel_sessions, dest=None, **card):
	evs = hist.events()
	sel = [e for e in evs if e.get("session") in sel_sessions]
	dest = Path(dest or hist.root / ("pack_%s.zip" % datetime.datetime.now().strftime("%Y%m%d-%H%M")))
	with zipfile.ZipFile(dest, "w", zipfile.ZIP_DEFLATED) as z:
		z.writestr("summary.md", summary_md(evs, sel_sessions, **card))
		z.writestr("history_selected.jsonl", "".join(json.dumps(e, default=str) + "\n" for e in sel))
		folders = {e.get("folder") for e in sel if e.get("folder")}
		for f in sorted(folders):
			p = Path(f)
			if p.is_dir():
				for q in p.rglob("*"):
					if q.is_file():
						z.write(q, os.path.join(p.name, q.relative_to(p)))
	return dest
