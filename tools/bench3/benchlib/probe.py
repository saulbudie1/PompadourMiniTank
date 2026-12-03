"""ST-Link access (pyOCD, attach without halting) and the offline FakeProbe.

Copied from bench GUI v2 (bench/gui-v2-free, benchlib/probe.py). Unchanged
except: hint() says "ST-Link busy: close the CubeIDE debug session", and
FakeProbe can also serve a given list of (address, bytes) blocks.
"""


class ProbeError(Exception):
	pass


NO_PROBE = ("No ST-Link found. Is it plugged in, and is CubeIDE's debug session "
	"TERMINATED (red square)? Only one program can use the ST-Link.")


class Probe:
	def __init__(self, frequency=1800000):
		try:
			from pyocd.core.helpers import ConnectHelper
		except ImportError:
			raise ProbeError("pyocd is not installed: py -m pip install pyocd pyelftools")
		self.session = ConnectHelper.session_with_chosen_probe(
			blocking=False, return_first=True, target_override="cortex_m",
			connect_mode="attach", frequency=frequency, resume_on_disconnect=True)
		if self.session is None:
			raise ProbeError(NO_PROBE)
		try:
			self.session.open()
		except Exception as e:
			raise ProbeError("Could not attach to the board: %s\n"
				"Check: board powered (Offline Mode), SWD cable, CubeIDE debug session "
				"terminated. If the ST-Link firmware is old, let CubeIDE upgrade it." % e)
		self.target = self.session.board.target

	def read(self, addr, n):
		return self.target.read_memory_block8(addr, n)

	def write(self, addr, data):
		self.target.write_memory_block8(addr, list(data))

	def write32(self, addr, value):
		self.target.write32(addr, value & 0xFFFFFFFF)

	def reset(self):
		self.target.reset()

	def close(self):
		try:
			self.session.close()
		except Exception:
			pass


class FakeProbe:
	"""Offline stand-in: serves the ELF's initial RAM/flash image (for testing)."""

	def __init__(self, elf=None, blocks=None):
		self.mem = [(a, bytearray(b)) for a, b in (blocks or [])]
		for s in (elf.iter_sections() if elf is not None else ()):
			if not s["sh_flags"] & 0x2 or not s["sh_addr"]:  # SHF_ALLOC
				continue
			data = bytes(s["sh_size"]) if s["sh_type"] == "SHT_NOBITS" else s.data()
			self.mem.append((s["sh_addr"], bytearray(data)))
		self.writes = []

	def read(self, addr, n):
		for base, data in self.mem:
			if base <= addr and addr + n <= base + len(data):
				return list(data[addr - base:addr - base + n])
		return [0] * n

	def write(self, addr, data):
		self.writes.append((addr, list(data)))
		for base, buf in self.mem:
			if base <= addr and addr + len(data) <= base + len(buf):
				buf[addr - base:addr - base + len(data)] = bytes(data)

	def write32(self, addr, value):
		self.write(addr, (value & 0xFFFFFFFF).to_bytes(4, "little"))

	def reset(self):
		self.writes.append(("reset",))

	def close(self):
		pass


def hint(err):
	"""Plain-language hint for a probe error message (the window shows it)."""
	t = str(err).lower()
	if "no st-link" in t or "no probe" in t or "no available" in t:
		return "No ST-Link: plugged in? Another program using it?"
	if "busy" in t or "in use" in t or "access denied" in t or "libusb" in t or "could not open" in t \
			or "resource" in t:
		return "ST-Link busy: close the CubeIDE debug session"
	if "attach" in t or "no ack" in t or "fault" in t or "timeout" in t or "transfer" in t:
		return "No answer from the board: powered? SWD cable seated? Try a lower SWD clock (--khz 480)."
	if "pyocd is not installed" in t:
		return "py -m pip install pyocd pyelftools"
	return "Probe error: %s" % err
