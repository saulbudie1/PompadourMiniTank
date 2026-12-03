"""The robot over SWD: grouped reads, writes, the sampler thread, and "is the board running this ELF".

Board wraps a probe (Probe, or demo.DemoProbe) and a symbol source (Symbols, or
demo.DemoSymbols); both give Leaf objects with absolute addresses. All probe
access goes through one lock, so the sampler, writes and the board check interleave.
"""
import struct
import threading
import time
import zlib

from .symbols import SymbolError

GAP = 64  # read two leaves in one block when they are this close


class Board:
	def __init__(self, probe, syms):
		self.probe, self.syms = probe, syms
		self.lock = threading.RLock()
		self._leaf = {}

	def leaf(self, expr):
		if expr not in self._leaf:
			self._leaf[expr] = self.syms.leaf(expr)
		return self._leaf[expr]

	def plan(self, exprs):
		"""exprs -> (known exprs, missing {expr: reason}, blocks [(addr, size, [(expr, leaf)])])."""
		ok, missing = [], {}
		for e in dict.fromkeys(exprs):
			try:
				ok.append((e, self.leaf(e)))
			except SymbolError as err:
				missing[e] = str(err)
		ok.sort(key=lambda p: p[1].off)
		blocks = []
		for e, l in ok:
			if blocks and l.off <= blocks[-1][0] + blocks[-1][1] + GAP:
				a, n, items = blocks[-1]
				blocks[-1] = (a, max(n, l.off + l.size - a), items + [(e, l)])
			else:
				blocks.append((l.off, l.size, [(e, l)]))
		return [e for e, _ in ok], missing, blocks

	def read_blocks(self, blocks):
		out = {}
		with self.lock:
			for a, n, items in blocks:
				buf = self.probe.read(a, n)
				for e, l in items:
					out[e] = l.decode(buf, a)
		return out

	def read(self, exprs):
		return self.read_blocks(self.plan(exprs)[2])

	def write(self, expr, value):
		l = self.leaf(expr)
		if l.kind == "f":
			data = struct.pack("<f" if l.size == 4 else "<d", float(value))
		else:
			data = int(round(value)).to_bytes(l.size, "little", signed=(l.kind == "i"))
		with self.lock:
			if l.size == 4 and l.off % 4 == 0:
				# one 32-bit SWD write: the firmware never sees half of a new float
				self.probe.write32(l.off, int.from_bytes(data, "little"))
			else:
				self.probe.write(l.off, data)

	def read_mem(self, addr, n):
		with self.lock:
			return bytes(self.probe.read(addr, n))

	def close(self):
		try:
			self.probe.close()
		except Exception:
			pass


class Sampler(threading.Thread):
	"""Reads a set of expressions as fast as allowed. on_sample(t, {expr: value}) from this thread."""

	def __init__(self, board, on_sample, on_error, rate_cap=500):
		super().__init__(daemon=True)
		self.board, self.on_sample, self.on_error = board, on_sample, on_error
		self.rate_cap = rate_cap
		self._want, self._slow = [], []
		self._plan = self._slow_plan = None
		self.slow_every = 10  # slow expressions (the referee strip) are read every 10th sample only
		self._i = 0
		self.missing = {}
		self.stop_ev = threading.Event()
		self.rate = 0.0
		self._n, self._t0 = 0, time.perf_counter()

	def set_exprs(self, exprs, slow=()):
		"""exprs: read every sample. slow: read every slow_every-th sample (absent from the others), so a
		strip of rates doesn't cost the fast loops their sample rate."""
		self._want = list(dict.fromkeys(exprs))
		self._slow = [e for e in dict.fromkeys(slow) if e not in self._want]
		self._plan = self._slow_plan = None

	def run(self):
		while not self.stop_ev.is_set():
			t_start = time.perf_counter()
			try:
				if self._plan is None:
					want = self._want
					_, self.missing, blocks = self.board.plan(want)
					_, miss2, self._slow_plan = self.board.plan(self._slow)
					self.missing.update(miss2)
					self._plan = blocks
				vals = self.board.read_blocks(self._plan)
				self._i += 1
				if self._slow_plan and self._i % self.slow_every == 0:
					vals.update(self.board.read_blocks(self._slow_plan))
			except Exception as e:  # probe gone: the app reconnects
				if not self.stop_ev.is_set():
					self.on_error(e)
				return
			t = time.time()
			self.on_sample(t, vals)
			self._n += 1
			now = time.perf_counter()
			if now - self._t0 >= 1.0:
				self.rate, self._n, self._t0 = self._n / (now - self._t0), 0, now
			if self.rate_cap:
				dt = 1.0 / self.rate_cap - (time.perf_counter() - t_start)
				if dt > 0:
					time.sleep(dt)

	def stop(self):
		self.stop_ev.set()


# ---------------------------------------------------------------------------
# board check: does flash hold this ELF?
# ---------------------------------------------------------------------------
FLASH_LO, FLASH_HI = 0x08000000, 0x08100000
BLOCK = 4096


def elf_flash_image(elf):
	"""[(address, bytes)] of the ELF's loadable segments that land in flash (code, rodata and the
	initial values of .data at their load address)."""
	out = []
	for seg in elf.iter_segments():
		if seg["p_type"] != "PT_LOAD" or not seg["p_filesz"]:
			continue
		a = seg["p_paddr"]
		if FLASH_LO <= a < FLASH_HI:
			out.append((a, seg.data()[:seg["p_filesz"]]))
	return sorted(out)


def check_flash(image, read, budget_s=20.0, sample_every=8, clock=time.perf_counter):
	"""Compare image [(addr, bytes)] with read(addr, n) -> bytes.

	Reads everything, in 4 KB blocks, unless that takes longer than budget_s; then it switches to the
	vector table plus every sample_every-th block. -> {"match": bool, "mode": "full"|"sampled",
	"bytes": n compared, "total": n in image, "crc_elf", "crc_board" (full only), "first_diff": addr or None,
	"seconds"}."""
	t0 = clock()
	total = sum(len(d) for _, d in image)
	mode, compared, first_diff = "full", 0, None
	crc_e = crc_b = 0
	for a, data in image:
		for off in range(0, len(data), BLOCK):
			chunk = data[off:off + BLOCK]
			addr = a + off
			if mode == "full" and clock() - t0 > budget_s:
				mode = "sampled"
			if mode == "sampled" and addr > FLASH_LO + 0x200 and (off // BLOCK) % sample_every:
				continue
			got = bytes(read(addr, len(chunk)))
			compared += len(chunk)
			crc_e = zlib.crc32(chunk, crc_e)
			crc_b = zlib.crc32(got, crc_b)
			if got != chunk and first_diff is None:
				first_diff = addr + next(i for i in range(len(chunk)) if got[i] != chunk[i])
	return {"match": first_diff is None, "mode": mode, "bytes": compared, "total": total,
		"crc_elf": "%08x" % crc_e, "crc_board": "%08x" % crc_b, "first_diff": first_diff,
		"seconds": round(clock() - t0, 1)}


def check_text(r):
	if r is None:
		return "board check: not run"
	if r.get("error"):
		return "board check failed: %s" % r["error"]
	how = ("all %d KB" % (r["total"] // 1024)) if r["mode"] == "full" else (
		"vector table + every 8th 4 KB block, %d of %d KB" % (r["bytes"] // 1024, r["total"] // 1024))
	if r["match"]:
		return "flash matches ELF (%s)" % how
	return "board is running a DIFFERENT build (differs at 0x%08x; %s)" % (r["first_diff"], how)
