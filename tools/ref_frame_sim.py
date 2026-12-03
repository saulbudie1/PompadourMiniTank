#!/usr/bin/env python3
"""Referee frame simulator for bench-testing the USART6 referee path.

Plays valid referee frames from a PC USB-UART adapter into the Dev Board C
referee UART, so the PR #15 read-index fix (bsp_usart.c) can be checked on
hardware without a referee. Tools only: no firmware change.

Run
	python tools/ref_frame_sim.py --selftest
	python tools/ref_frame_sim.py --dry-run --mode stream --duration 3
	python tools/ref_frame_sim.py --port COM5 --mode stream --duration 60
	python tools/ref_frame_sim.py --port COM5 --mode burst --duration 60
	python tools/ref_frame_sim.py --port COM5 --mode stream --pause-at 20 --pause-for 5

Only sending needs pyserial (pip install pyserial); --selftest and --dry-run
use the standard library. --dry-run runs on a virtual clock, so it finishes
at once and prints every frame as hex.

Wiring
	The firmware reads the referee on USART6 (REFEREE_UART = huart6 in
	board_settings.h), 115200 8N1 (usart.c), RX on PG9 and TX on PG14
	(darkstd.ioc). On the Dev Board C that is one of the 4-pin UART
	connectors; check the board's pinout for which label carries USART6.
	- 3.3 V logic only. Do not connect the connector's 5 V pin to the adapter.
	- Common ground: adapter GND to board GND.
	- Adapter TX to board RX (PG9). Adapter RX to board TX (PG14) is
	  optional: the board sends HUD frames back once it has a robot_id, and
	  this script never reads them.

Frame format (taken from bsp_referee.c ref_process_data() and crc8_crc16.c)
	SOF 0xA5 | data_length u16 LE | seq u8 | CRC8 | cmd_id u16 LE | data | CRC16 LE
	CRC8 covers the 4 bytes before it (init 0xFF, table CRC8_table).
	CRC16 covers everything before it (init 0xFFFF, table wCRC_table).
	--selftest checks both tables, the frame layout and the payload struct
	field lists against the firmware sources.

Stream mode (sequence number increments on every frame)
	0x0202 power/heat, 10 Hz, 16 bytes (ref_robot_power_data_t):
		reserved_1..3 = 0, buffer_energy = 60 J (above BUFFER_FULL, so the
		power limiter never limits), shooter_17mm_1_barrel_heat counts
		0..39 by frame so the value visibly changes, the other heats 0.
	0x0201 robot status, 10 Hz, 13 bytes (ref_game_robot_data_t):
		robot_id 3 (red standard), level 1, HP 200/200, cooling 40/s,
		heat limit 200, chassis power limit 60 W, all three power
		management outputs on. With heat <= 39 check_overheat() still
		allows (200 - 39 - 20) / 10 = 14 shots. A non-zero robot_id also
		starts the HUD task.
	0x0003 robot HP, 3 Hz, 32 bytes (ref_game_robot_HP_t), red and blue
		blocks differ so a swap shows up:
		red  hero 101, engineer 102, standard_3 103, standard_4 104,
		     reserved 0, sentry 107, outpost 1500, base 5000
		blue hero 201, engineer 202, standard_3 203, standard_4 204,
		     reserved 0, sentry 207, outpost 2500, base 4000
	0x0207 shoot data, at random times (mean 0.5 s, --seed), 7 bytes
		(ref_shoot_data_t): bullet_type 1 (17 mm), launching_mechanism_id
		1, bullet_freq 10 Hz, bullet_speed 23.5 +/- 0.3 m/s.
	The values are picked for the bench, not taken from the rules manual.

Burst mode
	Every second, 10 back-to-back 0x0202 frames (250 bytes, more than the
	128-byte REF_RX_NOTIFY_BYTES) in one write() call, then idle.
	A USB-UART adapter can leave gaps longer than one character time inside
	a burst. The receiver then sees IDLE mid-burst, so a pass does not prove
	the no-IDLE (128-byte notify) path ran. A CP2102-class adapter keeps
	bursts tighter than a CH340; switch if the gaps are a problem.

Expected bench result (PR #15 build, Live Expressions)
	Compare with the per-command counts this script prints every 10 s and at
	the end (frames skipped during a pause are not counted):
	- ref_power_data_txno rises by exactly the 0x0202 count; over a 60 s
	  stream that is 600 +/- 3, i.e. 10 +/- 0.05 per second, not faster.
	- ref_robot_data_txno, ref_robot_hp_txno, ref_shoot_data_txno match
	  the 0x0201, 0x0003 and 0x0207 counts.
	- g_ref_rx_bytes rises by the bytes count.
	- Burst mode: ref_power_data_txno rises by exactly 10 per burst, no
	  loss, no duplicates.
	- While frames flow, s_ref_consecutive_insufficient (static in
	  referee_processing_task.c) never reaches 2, so no full UART reset.
	- ref_robot_hp.red and ref_robot_hp.blue hold the values above.
	- --pause-for 5: with no bytes the task's 1 s notify timeout fires twice
	  and it resets the UART (expected, see the reset counter follow-up);
	  once frames resume the counters rise again within a few seconds.
"""

import argparse
import os
import random
import re
import struct
import sys
import time

SOF = 0xA5
HEADER_SIZE = 5			# SOF + data_length + seq + CRC8
HEADER_CMDID_LEN = 7	# header + cmd_id
CRC8_INIT = 0xFF
CRC16_INIT = 0xFFFF
BAUD = 115200

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


# --- CRC (table driven, used to build frames) ------------------------------

def make_crc8_table():
	# x^8 + x^5 + x^4 + 1, reflected (0x31 -> 0x8C), as crc8_crc16.c
	table = []
	for i in range(256):
		c = i
		for _ in range(8):
			c = (c >> 1) ^ 0x8C if c & 1 else c >> 1
		table.append(c)
	return table


def make_crc16_table():
	# CCITT x^16 + x^12 + x^5 + 1, reflected (0x1021 -> 0x8408)
	table = []
	for i in range(256):
		c = i
		for _ in range(8):
			c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
		table.append(c)
	return table


CRC8_TABLE = make_crc8_table()
CRC16_TABLE = make_crc16_table()


def crc8(data, crc=CRC8_INIT):
	for b in data:
		crc = CRC8_TABLE[crc ^ b]
	return crc


def crc16(data, crc=CRC16_INIT):
	for b in data:
		crc = (crc >> 8) ^ CRC16_TABLE[(crc ^ b) & 0xFF]
	return crc


# --- Payloads ---------------------------------------------------------------
# Field lists mirror the structs in referee_msgs.h, in order. A run of C
# bitfields that shares one byte is one field here, named "a+b+c".
# --selftest checks names and sizes against the header.

TEAM_HP_FIELDS = ["hero_HP", "engineer_HP", "standard_3_HP", "standard_4_HP",
		"reserved", "sentry_HP", "outpost_HP", "base_HP"]

PAYLOADS = {
	0x0201: {
		"struct": "ref_game_robot_data_t",
		"txno": "ref_robot_data_txno",
		"fields": [
			("robot_id", "B"),
			("robot_level", "B"),
			("current_HP", "H"),
			("maximum_HP", "H"),
			("shooter_barrel_cooling_value", "H"),
			("shooter_barrel_heat_limit", "H"),
			("chassis_power_limit", "H"),
			("power_management_gimbal_output+power_management_chassis_output"
					"+power_management_shooter_output", "B"),
		],
	},
	0x0202: {
		"struct": "ref_robot_power_data_t",
		"txno": "ref_power_data_txno",
		"fields": [
			("reserved_1", "H"),
			("reserved_2", "H"),
			("reserved_3", "f"),
			("buffer_energy", "H"),
			("shooter_17mm_1_barrel_heat", "H"),
			("shooter_17mm_2_barrel_heat", "H"),
			("shooter_42mm_barrel_heat", "H"),
		],
	},
	0x0003: {
		"struct": "ref_game_robot_HP_t",
		"txno": "ref_robot_hp_txno",
		"fields": [("red." + f, "H") for f in TEAM_HP_FIELDS]
				+ [("blue." + f, "H") for f in TEAM_HP_FIELDS],
	},
	0x0207: {
		"struct": "ref_shoot_data_t",
		"txno": "ref_shoot_data_txno",
		"fields": [
			("bullet_type", "B"),
			("launching_mechanism_id", "B"),
			("bullet_freq", "B"),
			("bullet_speed", "f"),
		],
	},
}

# #define names in referee_msgs.h, checked by --selftest
CMD_DEFINES = {
	0x0201: "REF_ROBOT_DATA_CMD_ID",
	0x0202: "REF_ROBOT_POWER_DATA_CMD_ID",
	0x0003: "REF_ROBOT_HP_CMD_ID",
	0x0207: "REF_ROBOT_SHOOT_DATA_CMD_ID",
}

HP_VALUES = {
	"red": [101, 102, 103, 104, 0, 107, 1500, 5000],
	"blue": [201, 202, 203, 204, 0, 207, 2500, 4000],
}


def payload_fmt(cmd):
	return "<" + "".join(f for _, f in PAYLOADS[cmd]["fields"])


def f32(x):
	return struct.unpack("<f", struct.pack("<f", x))[0]


def payload_values(cmd, n, rng):
	"""Field values for the n-th frame of a command (n counts from 0)."""
	if cmd == 0x0201:
		return [3, 1, 200, 200, 40, 200, 60, 0b111]
	if cmd == 0x0202:
		return [0, 0, 0.0, 60, n % 40, 0, 0]
	if cmd == 0x0003:
		return HP_VALUES["red"] + HP_VALUES["blue"]
	if cmd == 0x0207:
		return [1, 1, 10, f32(23.5 + rng.uniform(-0.3, 0.3))]
	raise ValueError(cmd)


def build_frame(cmd, seq, values):
	data = struct.pack(payload_fmt(cmd), *values)
	head = struct.pack("<BHB", SOF, len(data), seq & 0xFF)
	head += bytes([crc8(head)])
	body = head + struct.pack("<H", cmd) + data
	return body + struct.pack("<H", crc16(body))


# --- Independent decoder (bitwise CRCs, used only by --selftest) -------------

def crc8_bitwise(data, crc=CRC8_INIT):
	for b in data:
		crc ^= b
		for _ in range(8):
			crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
	return crc


def crc16_bitwise(data, crc=CRC16_INIT):
	for b in data:
		crc ^= b
		for _ in range(8):
			crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
	return crc


def decode_stream(buf):
	"""Find every valid frame in a byte stream, skipping junk and bad frames.
	Returns a list of dicts. Written separately from build_frame()."""
	frames = []
	i = 0
	while i < len(buf):
		if buf[i] != SOF or i + HEADER_SIZE > len(buf):
			i += 1
			continue
		head = buf[i:i + HEADER_SIZE]
		if crc8_bitwise(head[:4]) != head[4]:
			i += 1
			continue
		length = head[1] | (head[2] << 8)
		end = i + HEADER_CMDID_LEN + length + 2
		if end > len(buf):
			i += 1
			continue
		frame = buf[i:end]
		got = frame[-2] | (frame[-1] << 8)
		if crc16_bitwise(frame[:-2]) != got:
			i += 1
			continue
		frames.append({
			"sof": frame[0],
			"length": length,
			"seq": head[3],
			"crc8": head[4],
			"cmd": frame[5] | (frame[6] << 8),
			"data": bytes(frame[HEADER_CMDID_LEN:-2]),
			"crc16": got,
		})
		i = end
	return frames


# --- Firmware source parsing (for --selftest) -------------------------------

def read_src(rel):
	path = os.path.join(REPO, "darkstd", "Core", *rel.split("/"))
	with open(path, "r", encoding="latin-1") as fh:
		return fh.read()


def strip_comments(src):
	src = re.sub(r"/\*.*?\*/", " ", src, flags=re.S)
	return re.sub(r"//[^\n]*", " ", src)


def parse_c_table(src, name):
	m = re.search(name + r"\s*\[\s*256\s*\]\s*=\s*\{(.*?)\}", src, re.S)
	if not m:
		raise AssertionError("table %s not found" % name)
	return [int(x, 16) for x in re.findall(r"0x[0-9a-fA-F]+", m.group(1))]


C_SIZES = {"uint8_t": 1, "int8_t": 1, "uint16_t": 2, "int16_t": 2,
		"uint32_t": 4, "int32_t": 4, "float": 4, "uint64_t": 8}


def parse_c_structs(src):
	"""typedef struct __packed { ... } name; -> {name: [(type, field, bits)]}"""
	structs = {}
	pat = r"typedef\s+struct\s+__packed\s*\{(.*?)\}\s*(\w+)\s*;"
	for body, name in re.findall(pat, strip_comments(src), re.S):
		fields = []
		for decl in body.split(";"):
			decl = " ".join(decl.split())
			if not decl:
				continue
			ctype, rest = decl.split(" ", 1)
			for part in rest.split(","):
				bits = None
				if ":" in part:
					part, b = part.split(":")
					bits = int(b)
				fields.append((ctype, part.strip(), bits))
		structs[name] = fields
	return structs


def flatten_struct(structs, name, prefix=""):
	"""[(field, bytes)] with nested structs expanded and bitfield runs that
	fit one storage unit merged into one "a+b" field."""
	out = []
	run = None	# [names, type, bits used]
	for ctype, fname, bits in structs[name]:
		if bits is not None:
			if run and run[1] == ctype and run[2] + bits <= 8 * C_SIZES[ctype]:
				run[0].append(prefix + fname)
				run[2] += bits
				continue
			if run:
				out.append(("+".join(run[0]), C_SIZES[run[1]]))
			run = [[prefix + fname], ctype, bits]
			continue
		if run:
			out.append(("+".join(run[0]), C_SIZES[run[1]]))
			run = None
		if ctype in structs:
			out += flatten_struct(structs, ctype, prefix + fname + ".")
		else:
			out.append((prefix + fname, C_SIZES[ctype]))
	if run:
		out.append(("+".join(run[0]), C_SIZES[run[1]]))
	return out


# --- Self-test --------------------------------------------------------------

def selftest():
	checks = 0

	def check(cond, what):
		nonlocal checks
		if not cond:
			raise AssertionError("SELFTEST FAILED: " + what)
		checks += 1

	# 1. CRC tables and init values against the firmware's own source
	crc_src = read_src("BSP/Src/crc8_crc16.c")
	fw8 = parse_c_table(crc_src, "CRC8_table")
	fw16 = parse_c_table(crc_src, "wCRC_table")
	check(len(fw8) == 256 and fw8 == CRC8_TABLE, "CRC8_table differs from crc8_crc16.c")
	check(len(fw16) == 256 and fw16 == CRC16_TABLE, "wCRC_table differs from crc8_crc16.c")
	m = re.search(r"CRC8_INIT\s*=\s*(0x[0-9a-fA-F]+)", crc_src)
	check(m and int(m.group(1), 16) == CRC8_INIT, "CRC8_INIT")
	m = re.search(r"CRC16_INIT\s*=\s*(0x[0-9a-fA-F]+)", crc_src)
	check(m and int(m.group(1), 16) == CRC16_INIT, "CRC16_INIT")
	# catalogue check values: CRC-8/MAXIM-DOW (init 0) and CRC-16/MCRF4XX
	check(crc8(b"123456789", 0x00) == 0xA1, "CRC-8/MAXIM check value")
	check(crc16(b"123456789") == 0x6F91, "CRC-16/MCRF4XX check value")
	print("CRC8/CRC16 tables match crc8_crc16.c (256 + 256 entries), init 0x%02X / 0x%04X"
			% (CRC8_INIT, CRC16_INIT))

	# 2. frame layout constants against the parser
	ref_c = read_src("BSP/Src/bsp_referee.c")
	ref_h = read_src("BSP/Inc/bsp_referee.h")
	check(re.search(r"sof\s*=\s*0xA5", ref_c), "SOF 0xA5 in bsp_referee.c")
	m = re.search(r"REF_PROTOCOL_HEADER_SIZE\s+(\d+)", ref_h)
	check(m and int(m.group(1)) == HEADER_SIZE, "REF_PROTOCOL_HEADER_SIZE")
	m = re.search(r"REF_HEADER_CRC_CMDID_LEN\s+(\d+)", ref_h)
	check(m and int(m.group(1)) == HEADER_CMDID_LEN, "REF_HEADER_CRC_CMDID_LEN")
	m = re.search(r"REF_PROTOCOL_FRAME_MAX_SIZE\s+(\d+)", ref_h)
	max_data = int(m.group(1)) - HEADER_CMDID_LEN

	# 3. payload structs against referee_msgs.h
	msgs = read_src("BSP/Inc/referee_msgs.h")
	structs = parse_c_structs(msgs)
	asserts = {n: int(s) for n, s in re.findall(
			r"_Static_assert\s*\(\s*sizeof\s*\(\s*(\w+)\s*\)\s*==\s*(\d+)", msgs)}
	for cmd, p in sorted(PAYLOADS.items()):
		m = re.search(r"#define\s+%s\s+(0x[0-9a-fA-F]+)" % CMD_DEFINES[cmd], msgs)
		check(m and int(m.group(1), 16) == cmd, "%s = 0x%04X" % (CMD_DEFINES[cmd], cmd))
		c_fields = flatten_struct(structs, p["struct"])
		py_fields = [(n, struct.calcsize("<" + f)) for n, f in p["fields"]]
		check(c_fields == py_fields, "0x%04X fields differ from %s:\n  C:  %s\n  py: %s"
				% (cmd, p["struct"], c_fields, py_fields))
		size = struct.calcsize(payload_fmt(cmd))
		if p["struct"] in asserts:
			check(size == asserts[p["struct"]], "0x%04X size vs _Static_assert" % cmd)
		check(size < max_data, "0x%04X fits REF_PROTOCOL_FRAME_MAX_SIZE" % cmd)
		print("0x%04X %-24s %2d bytes, %2d fields match referee_msgs.h%s" % (cmd,
				p["struct"], size, len(c_fields),
				" (and its _Static_assert)" if p["struct"] in asserts else ""))

	# 4. build every frame type, decode it independently, compare
	rng = random.Random(1)
	stream = bytearray()
	sent = []
	for seq, cmd in enumerate([0x0201, 0x0202, 0x0003, 0x0207, 0x0202]):
		values = payload_values(cmd, seq, rng)
		frame = build_frame(cmd, 250 + seq, values)	# seq wraps past 255
		dec = decode_stream(frame)
		check(len(dec) == 1, "0x%04X decodes to one frame" % cmd)
		d = dec[0]
		size = struct.calcsize(payload_fmt(cmd))
		check(d["sof"] == SOF, "SOF")
		check(d["length"] == size and len(frame) == HEADER_CMDID_LEN + size + 2, "length")
		check(d["seq"] == (250 + seq) & 0xFF, "seq")
		check(d["crc8"] == crc8(frame[:4]), "CRC8")
		check(d["crc16"] == crc16(frame[:-2]), "CRC16")
		check(d["cmd"] == cmd, "cmd_id")
		check(list(struct.unpack(payload_fmt(cmd), d["data"])) == values, "payload round-trip")
		stream += bytes([0x00, SOF, 0x13]) + frame	# junk, incl. a stray SOF
		sent.append((cmd, (250 + seq) & 0xFF))
	got = [(d["cmd"], d["seq"]) for d in decode_stream(bytes(stream))]
	check(got == sent, "stream with junk decodes in order")
	bad = bytearray(build_frame(0x0202, 1, payload_values(0x0202, 0, rng)))
	bad[10] ^= 0x01
	check(decode_stream(bytes(bad)) == [], "corrupt payload is rejected (CRC16)")
	bad = bytearray(build_frame(0x0202, 1, payload_values(0x0202, 0, rng)))
	bad[1] ^= 0x01
	check(decode_stream(bytes(bad)) == [], "corrupt length is rejected (CRC8)")
	hp = struct.unpack(payload_fmt(0x0003), build_frame(0x0003, 0,
			payload_values(0x0003, 0, rng))[HEADER_CMDID_LEN:-2])
	check(list(hp[:8]) == HP_VALUES["red"] and list(hp[8:]) == HP_VALUES["blue"],
			"0x0003 red block first, then blue")
	burst = make_burst(0, rng)[0]
	check(len(burst) > 128 and len(decode_stream(burst)) == 10, "burst is 10 frames, > 128 bytes")
	print("built and decoded 0x0201, 0x0202, 0x0003, 0x0207; junk, corrupt frames, burst OK")

	print("SELFTEST OK (%d checks)" % checks)


# --- Sending ----------------------------------------------------------------

class RealClock:
	def __init__(self):
		self.t0 = time.monotonic()

	def now(self):
		return time.monotonic() - self.t0

	def sleep_until(self, t):
		dt = t - self.now()
		if dt > 0:
			time.sleep(dt)


class VirtualClock:
	"""For --dry-run: time jumps instead of waiting."""
	def __init__(self):
		self.t = 0.0

	def now(self):
		return self.t

	def sleep_until(self, t):
		self.t = max(self.t, t)


class SerialSink:
	def __init__(self, port, baud):
		try:
			import serial
		except ImportError:
			sys.exit("pyserial is needed to send (pip install pyserial); "
					"--selftest and --dry-run work without it")
		self.ser = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1,
				timeout=0, write_timeout=2)

	def write(self, t, buf, label):
		self.ser.write(buf)

	def close(self):
		self.ser.flush()
		self.ser.close()


class HexSink:
	def write(self, t, buf, label):
		print("t=%8.3f %-22s %3d B  %s" % (t, label, len(buf), buf.hex(" ").upper()))

	def close(self):
		pass


class Sender:
	def __init__(self, sink, rng):
		self.sink = sink
		self.rng = rng
		self.seq = 0
		self.counts = {cmd: 0 for cmd in PAYLOADS}
		self.bytes = 0

	def frame(self, cmd):
		values = payload_values(cmd, self.counts[cmd], self.rng)
		f = build_frame(cmd, self.seq, values)
		self.seq = (self.seq + 1) & 0xFF
		self.counts[cmd] += 1
		return f

	def send(self, t, buf, label):
		self.sink.write(t, buf, label)
		self.bytes += len(buf)

	def report(self, t):
		parts = ["0x%04X %s %d" % (cmd, PAYLOADS[cmd]["txno"], self.counts[cmd])
				for cmd in (0x0202, 0x0201, 0x0003, 0x0207)]
		print("[%6.1f s] sent: %s | %d bytes (g_ref_rx_bytes)"
				% (t, ", ".join(parts), self.bytes), flush=True)


def make_burst(n0, rng, count=10):
	"""count back-to-back 0x0202 frames as one buffer (for the selftest)."""
	frames = [build_frame(0x0202, n0 + i, payload_values(0x0202, n0 + i, rng))
			for i in range(count)]
	return b"".join(frames), count


def run(args):
	rng = random.Random(args.seed)
	if args.dry_run:
		clock, sink = VirtualClock(), HexSink()
	else:
		clock, sink = RealClock(), SerialSink(args.port, args.baud)
	s = Sender(sink, rng)

	def paused(t):
		return (args.pause_at is not None
				and args.pause_at <= t < args.pause_at + args.pause_for)

	# periodic event k is due at start + k * period (no float drift over a
	# long run); offsets keep the 10 Hz streams apart
	if args.mode == "stream":
		periods = {0x0202: 0.1, 0x0201: 0.1, 0x0003: 1.0 / 3}
		start = {0x0202: 0.0, 0x0201: 0.05, 0x0003: 0.02}
	else:
		periods = {"burst": 1.0}
		start = {"burst": 0.0}
	k = {key: 0 for key in periods}
	due = dict(start)
	if args.mode == "stream":
		due[0x0207] = rng.expovariate(2.0)
	next_report = 10.0
	was_paused = False
	end = args.duration

	try:
		while True:
			key = min(due, key=due.get)
			t = min(due[key], next_report)
			if t >= args.duration:
				break
			clock.sleep_until(t)
			if t == next_report:
				s.report(t)
				next_report += 10.0
				continue
			if paused(t) != was_paused:
				was_paused = paused(t)
				print("[%6.1f s] %s" % (t, "pause: sending nothing" if was_paused
						else "resume"), flush=True)
			if key == "burst":
				if not was_paused:
					frames = [s.frame(0x0202) for _ in range(10)]
					s.send(t, b"".join(frames), "burst 10 x 0x0202")
			elif not was_paused:
				s.send(t, s.frame(key), "0x%04X seq %3d" % (key, (s.seq - 1) & 0xFF))
			if key == 0x0207:
				due[key] += max(0.05, rng.expovariate(2.0))
			else:
				k[key] += 1
				due[key] = start[key] + k[key] * periods[key]
		clock.sleep_until(end)
	except KeyboardInterrupt:
		print("stopped")
		end = clock.now()
	s.report(end)
	sink.close()


def main():
	ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
	ap.add_argument("--selftest", action="store_true", help="check frames and CRCs against the firmware, send nothing")
	ap.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyUSB0")
	ap.add_argument("--baud", type=int, default=BAUD, help="default %(default)s (8N1)")
	ap.add_argument("--mode", choices=["stream", "burst"], default="stream")
	ap.add_argument("--duration", type=float, default=60.0, help="seconds, default %(default)s")
	ap.add_argument("--pause-at", type=float, help="stop sending at this time (s)")
	ap.add_argument("--pause-for", type=float, default=5.0, help="pause length (s), default %(default)s")
	ap.add_argument("--dry-run", action="store_true", help="print frames as hex, send nothing")
	ap.add_argument("--seed", type=int, default=1, help="random seed for 0x0207 timing and speed")
	args = ap.parse_args()

	if args.selftest:
		selftest()
		return
	if not args.dry_run and not args.port:
		ap.error("--port is needed unless --dry-run or --selftest")
	run(args)


if __name__ == "__main__":
	main()
