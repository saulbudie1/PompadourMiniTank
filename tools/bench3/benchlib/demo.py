"""--demo: a fake board. FakeProbe extended with a RAM image laid out by DemoSymbols and a 500 Hz
simulation of the firmware's loops (first-order plants) that reads the gains from that RAM, so
gain writes from the Tune tab change the response. A Tk panel stands in for the remote.

The chassis mixes with the build's *_MULT table (chassis.mults_or_default: the ELF's, else omni), exactly
as chassis_motion_control() does, and the robot moves the way its physical wheels say:

Toggles: wrong hand (45 deg mecanum: the robot's wheels are the other hand), wheel on the wrong corner (the
FR and FL wheels are plugged into each other's CAN slot), column reversed (the robot drives backwards for a
forward command: its VY column is the other way), feeder inverted (the feeder physically turns away from the
flywheels), feeder FSM bug (PR #44: after a jam the feeder keeps cycling with fire released), slow:
current-limited (weak wheel plant), different build flashed (flash reads differ from the ELF), keys in
datasheet order, stick drift (right stick rests at +4 counts), IMU pitch inverted (only what the window
reads), referee unplugged (no bytes) / wrong baud (bytes, no frames), feeder stalled (the feeder motor doesn't
turn: full current, rpm ~0, FIRING -> JAM -> FIRING as on the 14 Nov bench), feeder chatter (the feeder's D
unfiltered, as the firmware: the output flips sign every cycle and the motor shakes instead of turning), YAW_REL_SIGN
wrong (spin_dbg.omega_c_filt has the wrong sign).

Spin (T8, Tune spin loop): spin_command() as the firmware runs it (keyboard: Q latches, E stops; remote: the side dial
with the left switch DOWN, once it has been seen centred), capped by g_spin_rate_max (writable, starts at
SPIN_RATE_MAX) and ramped like spin_ramp() (SPIN_ACCELERATION up, CHASSIS_YAW_BRAKE down). The wheels carry a load that
grows with speed (SPIN_LOAD x rpm^2 on top of the plant's linear one), so with the P part alone the droop is
I_hold / KP and grows with the spin rate. The chassis turns at the rate its wheels give it, 0.1 s behind; the gimbal's
heading error is 960 x omega_c / YAWRPM_KP (the yaw PID's P part holding the gimbal against the chassis). The referee
buffer drains while the demo's "watt meter" reads above the 0x0201 chassis power limit (45 W).
"""
import math
import random
import struct
import threading
import time

import thresholds as th

from . import chassis, spin
from .macros import gravity_ff
from .probe import FakeProbe
from .symbols import Leaf, SymbolError

RAM = 0x20000000
_PID = [("kp", "f"), ("ki", "f"), ("kd", "f"), ("error[0]", "f"), ("error[1]", "f"), ("integral", "f"),
	("int_max", "f"), ("max_out", "f"), ("output", "f")]


def _motor(prefix):
	out = [(prefix + ".rpm_pid." + f, k) for f, k in _PID]
	out += [(prefix + ".raw_data.rpm", "h"), (prefix + ".raw_data.angle[0]", "i32"), (prefix + ".raw_data.torque", "h"),
		(prefix + ".raw_data.temp", "B"), (prefix + ".angle_data.adj_ang", "f"), (prefix + ".output", "f")]
	return out


def _layout():
	v = []
	for i in range(4):
		v += _motor("chassis_wheel[%d]" % i)
	for i in range(8):
		v += _motor("flywheel_motor[%d]" % i)
	for m in ("yaw_motor", "pitch_motor", "feeder_motor"):
		v += _motor(m)
	v += [("yaw_pid_data." + f, k) for f, k in _PID]
	v += [("imu_heading.pit", "f"), ("imu_heading.yaw", "f"), ("gimbal_ctrl_data.pitch", "f"),
		("gimbal_ctrl_data.delta_yaw", "f"), ("control_mode", "B"), ("feeder_state", "B"), ("uwTick", "I"),
		("ref_robot_data.robot_id", "B"), ("ref_power_data_txno", "I"), ("act_yaw", "f"), ("follow_face", "f"),
		("launcher_ctrl_data.firing", "B"), ("g_ref_rx_bytes", "I"), ("g_ref_link_resets", "I"),
		("ref_robot_data_txno", "I"), ("ref_power_data.buffer_energy", "H"), ("pitch_gyro_kd", "f"),
		("yaw_gyro_kd", "f"), ("pitch_gyro_lpf_tau", "f"), ("yaw_gyro_lpf_tau", "f"),
		("pitch_vel_ff", "f"), ("pitch_friction_ff", "f"), ("yaw_vel_ff", "f"), (spin.SPIN_VAR, "f"),
		("ref_robot_data.chassis_power_limit", "H")]
	v += [("spin_dbg." + f, "B" if f in ("spin_active", "interlock_bits") else "f") for f in spin.DBG]
	v += [("g_remote_cmd." + k, "h") for k in ("right_x", "right_y", "left_x", "left_y", "side_dial", "mouse_x",
		"mouse_y")]
	v += [("g_remote_cmd.left_switch", "b"), ("g_remote_cmd.right_switch", "b"), ("g_remote_cmd.mouse_left", "B"),
		("g_remote_cmd.keyboard_keys", "H"), ("g_remote_cmd.last_time", "I")]
	return v


_KINDS = {"f": (4, "f"), "h": (2, "i"), "H": (2, "u"), "i32": (4, "i"), "I": (4, "u"), "b": (1, "i"), "B": (1, "u")}


class DemoSymbols:
	"""Leaf lookup for the variables the demo board simulates (same names as the firmware)."""

	def __init__(self):
		self.table, a = {}, RAM
		for name, k in _layout():
			size, kind = _KINDS[k]
			a = (a + size - 1) // size * size
			self.table[name] = Leaf(name, a, size, kind)
			a += size
		self.end = a

	def leaf(self, expr):
		e = expr.replace(" ", "")
		if e not in self.table:
			raise SymbolError("no variable '%s' on the demo board" % expr)
		return self.table[e]


DEFAULTS = {"MAX_SPEED": 0.34, "CHASSIS_SPEED_BOOST": 0.15, "MAX_ACCEL": 0.8, "CHASSIS_MAX_RPM": 8353,
	"CHASSIS_MAX_CURRENT": 4000, "CHASSIS_KP": 6.0, "CHASSIS_KI": 0, "CHASSIS_KD": 0.2, "CHASSIS_INT_MAX": 5000,
	"YAWRPM_KP": 6000, "YAWRPM_KI": 0, "YAWRPM_KD": 0, "YAWRPM_INT_MAX": 1000, "YAW_MAX_CURRENT": 20000,
	"PITCHRPM_KP": 20000, "PITCHRPM_KI": 0, "PITCHRPM_KD": 0, "PITCHRPM_INT_MAX": 4000, "PITCH_MAX_CURRENT": 20000,
	"PITCH_GRAVITY_FF_COS": 9850, "PITCH_GRAVITY_FF_SIN": -8260,
	"PITCH_MIN_ANG": -0.5, "PITCH_MAX_ANG": 0.5, "CHASSIS_YAW_KP": 0.7, "CHASSIS_YAW_KI": 0.05,
	"CHASSIS_YAW_KD": 3, "CHASSIS_YAW_INT_MAX": 0.1, "CHASSIS_YAW_MAX_RPM": 0.55, "FRICTION_KP": 5, "FRICTION_KI": 0,
	"FRICTION_KD": 0, "FRICTION_MAX_INT": 10000, "FRICTION_MAX_CURRENT": 16384, "FEEDER_KP": 5, "FEEDER_KI": 0.02,
	"FEEDER_KD": 3, "FEEDER_MAX_INT": 200, "FEEDER_MAX_CURRENT": 10000, "FEEDER_INVERT": 1, "FRICTION_INVERT": -1,
	"FEEDER_JAM_TORQUE": 9800, "FEEDER_JAM_RPM": 100, "FEEDER_UNJAM_TIME": 50,
	"PROJECTILE_SPEED": 20.5, "PROJECTILE_SPEED_RATIO": 310, "LAUNCHER_MARGIN": 300, "YAW_CENTER": 2690,
	"MECANUM_45_HAND": 1, "FR_MOTOR_ID": 3, "FL_MOTOR_ID": 0, "BL_MOTOR_ID": 1, "BR_MOTOR_ID": 2,
	"LFRICTION_MOTOR_ID": 3, "RFRICTION_MOTOR_ID": 1, "OMNI_R": 21.8, "CHASSIS_GEARBOX": 3591 / 187,
	"PITCH_GYRO_KD": 0.0, "YAW_GYRO_KD": 0.0, "PITCH_GYRO_LPF_TAU": 0.0, "YAW_GYRO_LPF_TAU": 0.0,
	"PITCH_VEL_FF": 0.0, "PITCH_FRICTION_FF": 0.0, "YAW_VEL_FF": 0.0,
	"SPIN_RATE_MAX": 0.20, "SPIN_DIRECTION": 1, "SPIN_DIAL_INVERT": 1, "SPIN_DIAL_DEADBAND": 150,
	"SPIN_ACCELERATION": 1.2, "CHASSIS_YAW_BRAKE": 2.4, "YAW_FF_TAU": 0.015}
# The spin plant (T8). SPIN_LOAD: the wheels' extra load current, counts per rpm^2 (on top of the plant's rpm / 4), so
# the current to hold a speed grows faster than the speed. YAW_HOLD: yaw output per rad/s of chassis rate that holds the
# gimbal still (the brief's 960). The demo's "watt meter" reads the estimate's wheel terms x METER_GAIN plus METER_P0
# per wheel: what a real meter would add on top of the estimate.
SPIN_LOAD = 3.9e-5
YAW_HOLD = 960.0
HEADING_RIPPLE = 0.0036  # rad per (rad/s)^2: the heading wobbles 4x per chassis turn, more the faster it spins
CHASSIS_LAG_S = 0.1
METER_GAIN, METER_P0 = 1.03, 2.6
REF_P_LIMIT, REF_BUFFER_J = 45, 60.0
KEY_Q, KEY_E = 1 << 6, 1 << 7  # SPIN_KEY_Q / SPIN_KEY_E (spin_logic.h): the firmware's bits, whatever the receiver
# The demo barrel's gravity, as output counts that hold it: A cos(pit) + B sin(pit) with the 14 Nov fit
# (darknus_2026_config.h, 40 rest holds): its centre of mass is off the line the IMU calls level, so cos alone
# can't hold it. A build's PITCH_GRAVITY_FF_COS / _SIN (or the old PITCH_GRAVITY_FF as the cos term) is what the
# demo firmware adds; with main's values the two cancel.
PITCH_PLANT_GRAVITY = (9850.0, -8260.0)
PITCH_STOPS = (-0.42, 0.55)  # the demo barrel: on the armour / at the top stop (imu_heading.pit, rad)
PITCH_ENC = (-1.0, 1.10)     # pitch_motor.angle_data.adj_ang = PITCH_ENC[0] * pit + PITCH_ENC[1]
T = 1.41421356
HANDS = {1: {"FR": (0, T), "FL": (-T, 0), "BL": (0, -T), "BR": (T, 0)},  # (VX, VY) per wheel, hand A
	2: {"FR": (-T, 0), "FL": (0, -T), "BL": (T, 0), "BR": (0, T)}}
YAW_K = 25.33 / 47.75
REPO_BITS = ["W", "S", "A", "D", "Shift", "Ctrl", "Q", "E"]
SHEET_BITS = ["W", "S", "A", "D", "Q", "E", "Shift", "Ctrl"]


class _Pid:
	"""speed_pid() with the firmware's conditional-integration anti-windup, gains read from RAM."""

	def __init__(self, board, prefix, tau=0.0):
		self.b, self.p, self.tau = board, prefix + ".", tau

	def step(self, setpoint, meas, dt):
		g = lambda f: self.b.get(self.p + f)
		e = setpoint - meas
		e0 = g("error[0]")
		kp, ki, kd, imax, mo = g("kp"), g("ki"), g("kd"), g("int_max"), g("max_out")
		d_raw = (e - e0) / dt
		df = self.b.dfilt.get(self.p, 0.0)
		df = df + (dt / (self.tau + dt)) * (d_raw - df) if self.tau > 0 else d_raw
		self.b.dfilt[self.p] = df
		i_new = max(-imax, min(imax, g("integral") + ki * e * dt))
		u = kp * e + i_new + kd * df
		if not ((u > mo or u < -mo) and u * e > 0):
			self.b.set(self.p + "integral", i_new)
		out = max(-mo, min(mo, kp * e + g("integral") + kd * df))
		self.b.set(self.p + "error[1]", e0)
		self.b.set(self.p + "error[0]", e)
		self.b.set(self.p + "output", out)
		return out

	def reset(self):
		for f in ("error[0]", "error[1]", "integral", "output"):
			self.b.set(self.p + f, 0.0)
		self.b.dfilt[self.p] = 0.0


STATE0 = {"t": 0.0, "fwd": 0.0, "hor": 0.0, "yaw": 0.0, "omega_g": 0.0, "pit_rate": 0.0, "pit": 0.0, "adj": 0.0,
	"jam_until": 0.0, "feeder": 0, "txno": 0.0, "robot_txno": 0.0, "rx": 0.0, "resets": 0, "last_rx": 1.0,
	"last_ok": 1.0, "next_wake": 1.0, "hand_pit": None, "spin_kb": 0, "spin_armed": 0, "spinning": 0, "omega_c": 0.0,
	"omega_c_filt": 0.0, "chassis_ang": 0.0, "p_est": 0.0, "p_meter": 0.0, "buffer": REF_BUFFER_J}
DEMO_INERTIA = 1.0  # 1 = the demo chassis turns as fast as the wheel kinematics say
INIT_S = 0.4  # the board's tasks set their PID gains this long after a reset


class DemoProbe(FakeProbe):
	def __init__(self, macros=None, flash_image=None):
		self.syms = DemoSymbols()
		blocks = [(RAM, bytes(self.syms.end - RAM + 64))]
		if not flash_image:
			rnd = random.Random(7)
			flash_image = [(0x08000000, bytes(rnd.getrandbits(8) for _ in range(48 * 1024)))]
		self.flash_image = flash_image
		super().__init__(None, blocks + [(a, bytes(d)) for a, d in flash_image])
		self.ram = self.mem[0][1]
		self.dfilt = {}
		self._fmt, self._rng = {}, {}
		for name, l in self.syms.table.items():
			c = {("f", 4): "f", ("i", 1): "b", ("u", 1): "B", ("i", 2): "h", ("u", 2): "H", ("i", 4): "i",
				("u", 4): "I"}[(l.kind, l.size)]
			self._fmt[name] = (struct.Struct("<" + c), l.off - RAM)
			bits = 8 * l.size
			self._rng[name] = (-(1 << (bits - 1)), (1 << (bits - 1)) - 1) if l.kind == "i" else (0, (1 << bits) - 1)
		self._use_build(macros)
		self.toggles = {"wrong_hand": False, "wrong_corner": False, "column_reversed": False, "feeder_inverted": False,
			"feeder_fsm_bug": False, "current_limited": False, "different_build": False, "datasheet_keys": False,
			"remote_online": True, "stick_drift": False, "imu_pitch_inverted": False, "ref_unplugged": False,
			"ref_wrong_baud": False, "feeder_stalled": False, "feeder_chatter": False, "yaw_rel_sign_wrong": False}
		self.rc = {"left_x": 0, "left_y": 0, "right_x": 0, "right_y": 0, "side_dial": 0, "lsw": 2, "rsw": 1,
			"keys": set(), "mouse_left": 0, "mode": 2}
		self.motion = "still"
		self.feed_dir = "-"
		self.script = []
		self.state = dict(STATE0)
		self._inited, self._reset_req = False, False  # gains stay 0 until INIT_S, like the real board
		self._stop = threading.Event()
		self.thread = threading.Thread(target=self._run, daemon=True)
		self.thread.start()

	def _use_build(self, macros):
		self.k = dict(DEFAULTS)
		if macros is not None:
			for name in DEFAULTS:
				v = macros.value(name)
				if v is not None:
					self.k[name] = v
		if macros is not None:  # the build's gravity feedforward, old single term as the cos term; none = 0
			g = gravity_ff(macros)
			self.k["PITCH_GRAVITY_FF_COS"], self.k["PITCH_GRAVITY_FF_SIN"] = g["cos"], g["sin"]
		self.ms = macros
		self.layout = chassis.layout(macros) if macros is not None else "omni"
		self.mults = chassis.mults_or_default(macros)
		self.yaw_factor = chassis.yaw_factor(macros)[0] if macros is not None else None
		if not self.yaw_factor:  # omni defaults: K u_max / R
			u = chassis.rim_speed(self.k["CHASSIS_MAX_RPM"], self.k["CHASSIS_GEARBOX"], 0.4838)
			self.yaw_factor = 0.451 * u / 0.218

	def load_build(self, macros, flash_image=None):
		"""Flash ELF on the demo board: the new build's #defines and flash image. The window resets it after."""
		self._use_build(macros)
		if flash_image:
			self.flash_image = flash_image
			self.mem[1:] = [(a, bytearray(d)) for a, d in flash_image]

	# --- RAM access by name -------------------------------------------------
	def get(self, name):
		st, off = self._fmt[name]
		return st.unpack_from(self.ram, off)[0]

	def set(self, name, v):
		st, off = self._fmt[name]
		if st.format[-1] not in "fd":
			lo, hi = self._rng[name]
			v = max(lo, min(hi, int(v)))
		st.pack_into(self.ram, off, v)

	def write32(self, addr, value):
		self.write(addr, (value & 0xFFFFFFFF).to_bytes(4, "little"))

	def write(self, addr, data):  # writes from the window don't need logging here
		for base, buf in self.mem:
			if base <= addr and addr + len(data) <= base + len(buf):
				buf[addr - base:addr - base + len(data)] = bytes(data)

	def read(self, addr, n):
		out = FakeProbe.read(self, addr, n)
		if self.toggles["different_build"] and 0x08000000 <= addr < 0x08100000:
			out = list(out)
			out[min(len(out) - 1, 5)] ^= 0x5A
		return out

	def reset(self):
		"""Like a reset after Flash ELF: RAM to zero, uwTick from 0, gains back after INIT_S."""
		self._reset_req = True

	def _do_reset(self):
		self.ram[:] = bytes(len(self.ram))
		self.state, self.script, self.dfilt = dict(STATE0), [], {}
		self._inited, self._reset_req = False, False

	def wheel_idx(self):
		return {w: int(self.k[w + "_MOTOR_ID"]) for w in ("FR", "FL", "BL", "BR")}

	def fly_idx(self):
		return int(self.k["LFRICTION_MOTOR_ID"]) - 1, int(self.k["RFRICTION_MOTOR_ID"]) - 1

	def _init_ram(self):
		k = self.k
		for i in range(4):
			self._gains("chassis_wheel[%d]" % i, "CHASSIS_KP", "CHASSIS_KI", "CHASSIS_KD", "CHASSIS_INT_MAX",
				"CHASSIS_MAX_CURRENT")
		self._gains("yaw_motor", "YAWRPM_KP", "YAWRPM_KI", "YAWRPM_KD", "YAWRPM_INT_MAX", "YAW_MAX_CURRENT")
		self._gains("pitch_motor", "PITCHRPM_KP", "PITCHRPM_KI", "PITCHRPM_KD", "PITCHRPM_INT_MAX", "PITCH_MAX_CURRENT")
		for i in self.fly_idx():
			self._gains("flywheel_motor[%d]" % i, "FRICTION_KP", "FRICTION_KI", "FRICTION_KD", "FRICTION_MAX_INT",
				"FRICTION_MAX_CURRENT")
		self._gains("feeder_motor", "FEEDER_KP", "FEEDER_KI", "FEEDER_KD", "FEEDER_MAX_INT", "FEEDER_MAX_CURRENT")
		self.set("yaw_pid_data.int_max", k["CHASSIS_YAW_INT_MAX"])
		self.set("yaw_pid_data.max_out", k["CHASSIS_YAW_MAX_RPM"])
		self.set("control_mode", 2)
		self.set("yaw_motor.raw_data.angle[0]", int(k["YAW_CENTER"]))
		self.set("pitch_gyro_kd", k["PITCH_GYRO_KD"])
		self.set("yaw_gyro_kd", k["YAW_GYRO_KD"])
		self.set("pitch_gyro_lpf_tau", k["PITCH_GYRO_LPF_TAU"])
		self.set("yaw_gyro_lpf_tau", k["YAW_GYRO_LPF_TAU"])
		self.set("pitch_vel_ff", k["PITCH_VEL_FF"])
		self.set("pitch_friction_ff", k["PITCH_FRICTION_FF"])
		self.set("yaw_vel_ff", k["YAW_VEL_FF"])
		self.set(spin.SPIN_VAR, k["SPIN_RATE_MAX"])

	def _gains(self, m, kp, ki, kd, imax, mo):
		for f, n in (("kp", kp), ("ki", ki), ("kd", kd), ("int_max", imax), ("max_out", mo)):
			self.set(m + ".rpm_pid." + f, self.k[n])

	# --- scripted remote (the "Demo: act it out" button) -----------------------
	def play(self, script):
		"""script: [(seconds from now, {rc field: value}), ...]"""
		now = self.state["t"]
		self.script = sorted([(now + dt, ch) for dt, ch in script], key=lambda p: p[0])

	def turn_barrel(self, rad=0.52):
		self.state["adj"] += rad

	# --- simulation ---------------------------------------------------------
	def _run(self):
		dt = 0.002
		nxt = time.perf_counter()
		while not self._stop.is_set():
			try:
				self.step(dt)
			except Exception:
				pass
			nxt += dt
			d = nxt - time.perf_counter()
			if d > 0:
				time.sleep(d)
			else:
				nxt = time.perf_counter()

	def step(self, dt):
		if self._reset_req:
			self._do_reset()
		s, rc, tg = self.state, self.rc, self.toggles
		s["t"] += dt
		t = s["t"]
		if not self._inited and t >= INIT_S:
			self._init_ram()
			self._inited = True
		while self.script and self.script[0][0] <= t:
			_, ch = self.script.pop(0)
			for f, v in ch.items():
				if f == "_barrel":
					s["adj"] += v
				elif f == "_hand_pit":
					s["hand_pit"] = v
				elif f == "_spin_cap":  # the operator types the cap in Tune > Spin
					self.set(spin.SPIN_VAR, v)
				elif f == "_adj":  # the barrel turned back over the chassis front by hand (T8: chassis follow stops)
					s["adj"] = v
				elif f.startswith("_"):
					continue
				else:
					rc[f] = set(v) if f == "keys" else v
		self.set("uwTick", int(t * 1000))
		order = SHEET_BITS if tg["datasheet_keys"] else REPO_BITS
		keys = sum(1 << order.index(n) for n in rc["keys"] if n in order)
		if tg["remote_online"] and int(t * 1000) % 14 < 2:
			for f in ("left_x", "left_y", "right_x", "right_y", "side_dial"):
				self.set("g_remote_cmd." + f, rc[f] + (4 if tg["stick_drift"] and f == "right_y" else 0))
			self.set("g_remote_cmd.left_switch", rc["lsw"])
			self.set("g_remote_cmd.right_switch", rc["rsw"])
			self.set("g_remote_cmd.keyboard_keys", keys)
			self.set("g_remote_cmd.mouse_left", rc["mouse_left"])
			self.set("g_remote_cmd.last_time", int(t * 1000))
		elif not tg["remote_online"] and int(t * 1000) - self.get("g_remote_cmd.last_time") > 200:
			# control_input_task.c:145-148: no frame for 200 ms -> restart the UART, stamp last_time anyway
			self.set("g_remote_cmd.last_time", int(t * 1000))
		self._referee(dt, t)
		self.set("control_mode", rc["mode"])
		rsw = self.get("g_remote_cmd.right_switch")
		lsw = self.get("g_remote_cmd.left_switch")
		kb = rc["mode"] == 1
		fkeys = self.get("g_remote_cmd.keyboard_keys")
		self._chassis(dt, rsw == 2, kb, fkeys)
		self._gimbal(dt, rsw != 1)
		self._launcher(dt, rsw != 1, lsw, kb)

	def _referee(self, dt, t):
		"""The referee UART as ref_link.c sees it: bytes (g_ref_rx_bytes), frames (*_txno), and the link resets
		(REF_SILENT_MS 2000 with no bytes, REF_STUCK_MS 500 with bytes but no frame; the task wakes at least
		every 1000 ms)."""
		s, tg = self.state, self.toggles
		if t < 1.0:
			return
		bytes_on = not tg["ref_unplugged"]
		frames_on = bytes_on and not tg["ref_wrong_baud"]
		if bytes_on:
			s["rx"] += 1100 * dt
			s["last_rx"] = t
		if frames_on:
			s["txno"] += 9.74 * dt
			s["robot_txno"] += 10.0 * dt
			s["last_ok"] = t
			self.set("ref_robot_data.robot_id", 3)
			self.set("ref_robot_data.chassis_power_limit", REF_P_LIMIT)
			# the buffer drains while the chassis draws more than the limit, and refills below it
			s["buffer"] = max(0.0, min(REF_BUFFER_J, s["buffer"] - (s["p_meter"] - REF_P_LIMIT) * dt))
			self.set("ref_power_data.buffer_energy", int(s["buffer"]))
		self.set("g_ref_rx_bytes", int(s["rx"]))
		self.set("ref_power_data_txno", int(s["txno"]))
		self.set("ref_robot_data_txno", int(s["robot_txno"]))
		if t >= s["next_wake"]:  # the referee task: woken by bytes, or after 1000 ms
			s["next_wake"] = t + (0.014 if bytes_on else 1.0)
			rx_age, ok_age = t - s["last_rx"], t - s["last_ok"]
			if rx_age >= 2.0 or (rx_age < 0.5 and ok_age >= 0.5):
				s["resets"] += 1
				s["last_rx"] = s["last_ok"] = t
				self.set("g_ref_link_resets", s["resets"])

	def _phys_table(self):
		"""The robot's real wheels: (VX, VY, YAW) per CAN slot, after the toggles."""
		k = self.k
		if self.layout == "mecanum45":
			h = 1 if int(k.get("MECANUM_45_HAND") or 1) != 2 else 2
			if self.toggles["wrong_hand"]:
				h = 3 - h
			base = {w: (v[0], v[1]) for w, v in HANDS[h].items()}
		else:
			base = {w: (v[0], v[1]) for w, v in chassis.OMNI.items()}
		yk = abs(self.mults["FR"]["YAW"] or 0.451)
		tab = {w: [base[w][0], base[w][1], yk] for w in base}
		if self.toggles["column_reversed"]:
			for w in tab:
				tab[w][1] = -tab[w][1]
		if self.toggles["wrong_corner"]:  # FR's motor sits at FL and the other way round
			tab["FR"], tab["FL"] = tab["FL"], tab["FR"]
		return tab

	def _chassis(self, dt, on, kb, keys):
		s, k = self.state, self.k
		wi = self.wheel_idx()
		pids = {w: _Pid(self, "chassis_wheel[%d].rpm_pid" % wi[w], 0.02) for w in wi}  # CHASSIS_D_LPF_TAU
		follow = _Pid(self, "yaw_pid_data")
		# chassis_centering_config(): the follow kp/ki/kd are rewritten every frame
		for f, n in (("kp", "CHASSIS_YAW_KP"), ("ki", "CHASSIS_YAW_KI"), ("kd", "CHASSIS_YAW_KD")):
			self.set("yaw_pid_data." + f, k[n])
		gain = 0.4 if self.toggles["current_limited"] else 4.0
		if not on:
			for w, p in pids.items():
				p.reset()
				self.set("chassis_wheel[%d].output" % wi[w], 0)
			follow.reset()
			s["fwd"] = s["hor"] = s["yaw"] = 0.0
			s["spin_kb"] = s["spin_armed"] = s["spinning"] = 0  # spin_command(): chassis off forgets both latches
			self.set("spin_dbg.cmd_yaw", 0.0)
		else:
			if kb:
				fwd = (1 if keys & 1 else 0) - (1 if keys & 2 else 0)
				hor = (1 if keys & 8 else 0) - (1 if keys & 4 else 0)
			else:
				fwd, hor = self.get("g_remote_cmd.left_y") / 660, self.get("g_remote_cmd.left_x") / 660
			lim = k["MAX_SPEED"] + k["CHASSIS_SPEED_BOOST"]
			rate = self._spin_cmd(kb, keys)
			if rate is None and s["spinning"]:
				follow.reset()  # control_input_task: pid_reset(&yaw_pid_data) on the spin's exit edge
			s["spinning"] = int(rate is not None)
			if rate is None:
				e = (s["adj"] + math.pi) % (2 * math.pi) - math.pi  # spin_wrap_pi(adj_ang - follow_face)
				yaw_cmd = follow.step(0, -e, dt)
				if abs(yaw_cmd) < 0.02:
					yaw_cmd = 0.0
				yaw_cmd = max(-0.55, min(0.55, yaw_cmd))
			for key, cmd, a in (("fwd", fwd, k["MAX_ACCEL"]), ("hor", hor, k["MAX_ACCEL"])) + (
					(("yaw", yaw_cmd, 3.0),) if rate is None else ()):
				cmd = max(-lim, min(lim, cmd)) if key != "yaw" else cmd
				s[key] += max(-a * dt, min(a * dt, cmd - s[key]))
			if rate is not None:  # spin_ramp(): up at SPIN_ACCELERATION, brake at CHASSIS_YAW_BRAKE, never a jump
				cap = abs(self.get(spin.SPIN_VAR))
				tgt, cur = max(-cap, min(cap, rate)), s["yaw"]
				a = k["SPIN_ACCELERATION"] if abs(tgt) > abs(cur) and tgt * cur >= 0 else k["CHASSIS_YAW_BRAKE"]
				s["yaw"] += max(-a * dt, min(a * dt, tgt - cur))
				self.set("spin_dbg.cmd_yaw", tgt)
			m = self.mults
			# chassis_motion_control(): rel_horizontal = -act_horizontal at zero gimbal angle
			tgt = {w: s["fwd"] * m[w]["VY"] + (-s["hor"]) * m[w]["VX"] + s["yaw"] * m[w]["YAW"] for w in m}
			big = max(1.0, max(abs(v) for v in tgt.values()))
			for w, p in pids.items():
				self.set("chassis_wheel[%d].rpm_pid.max_out" % wi[w], k["CHASSIS_MAX_CURRENT"])  # rewritten per cycle
				out = p.step(tgt[w] * k["CHASSIS_MAX_RPM"] / big, self.get("chassis_wheel[%d].raw_data.rpm" % wi[w]), dt)
				self.set("chassis_wheel[%d].output" % wi[w], out)
		self.set("act_yaw", s["yaw"])
		rpm = {}
		for w in wi:
			r = self.get("chassis_wheel[%d].raw_data.rpm" % wi[w])
			out = self.get("chassis_wheel[%d].output" % wi[w])
			# the load current to hold a speed: r / gain, plus SPIN_LOAD x r^2 that grows faster than the speed
			r += (gain * (out - SPIN_LOAD * r * abs(r)) - r) * dt / 0.15 + random.gauss(0, 3)
			self.set("chassis_wheel[%d].raw_data.rpm" % wi[w], r)
			rpm[w] = r
		# what the robot does, through its physical wheels: least squares on each (orthogonal) column
		ph = self._phys_table()
		proj = lambda c: sum(rpm[w] * ph[w][c] for w in ph) / (sum(ph[w][c] ** 2 for w in ph) or 1.0)
		left, fwd_v, yaw_u = proj(0), proj(1), proj(2)
		s["adj"] -= yaw_u / k["CHASSIS_MAX_RPM"] * self.yaw_factor * dt * DEMO_INERTIA
		parts = []
		if fwd_v > 300:
			parts.append("forward")
		elif fwd_v < -300:
			parts.append("backward")
		if left > 300:
			parts.append("left")
		elif left < -300:
			parts.append("right")
		if yaw_u > 300:
			parts.append("spins CCW")
		elif yaw_u < -300:
			parts.append("spins CW")
		resid = sum((rpm[w] - (left * ph[w][0] + fwd_v * ph[w][1] + yaw_u * ph[w][2])) ** 2 for w in ph) ** 0.5
		if resid > 600:
			parts.append("wobbling / skidding (the wheels fight)")
		self.motion = " + ".join(parts) or "still"
		self.set("yaw_motor.angle_data.adj_ang", s["adj"])
		self.set("yaw_motor.raw_data.angle[0]", int(k["YAW_CENTER"] + s["adj"] / (2 * math.pi) * 8192) % 8192)
		self._spin_plant(dt, yaw_u / k["CHASSIS_MAX_RPM"] * self.yaw_factor, wi, rpm)

	def _spin_cmd(self, kb, keys):
		"""spin_command() (spin_logic.c) with the chassis on, as far as the demo needs it. Keyboard: Q latches the spin
		on, E off; rate SPIN_KB_RATE (= the cap) x SPIN_DIRECTION. Remote: the side dial with the left switch DOWN
		(STANDBY), once it has been seen inside the deadband; spin_dial_map() x SPIN_DIAL_INVERT x SPIN_DIRECTION.
		The cap is g_spin_rate_max. -> the signed rate, or None (not spinning: chassis follow)."""
		s, k = self.state, self.k
		cap = abs(self.get(spin.SPIN_VAR))
		sd = 1 if k["SPIN_DIRECTION"] >= 0 else -1
		if kb:
			if keys & KEY_Q:
				s["spin_kb"] = 1
			elif keys & KEY_E:
				s["spin_kb"] = 0
			return cap * sd if s["spin_kb"] else None
		if self.get("g_remote_cmd.left_switch") != 2:
			s["spin_armed"] = 0
			return None
		dial, db = self.get("g_remote_cmd.side_dial"), k["SPIN_DIAL_DEADBAND"]
		mag = min(abs(dial), 660)
		r = 0.0 if mag <= db else (mag - db) / (660.0 - db) * cap * (1 if dial > 0 else -1)
		if not s["spin_armed"]:
			s["spin_armed"] = int(r == 0.0)
			return None
		return r * (1 if k["SPIN_DIAL_INVERT"] >= 0 else -1) * sd if r else None

	def _spin_plant(self, dt, w_wheels, wi, rpm):
		"""The chassis turns at the rate its wheels give it (w_wheels, rad/s CCW), CHASSIS_LAG_S behind. spin_dbg as the
		firmware fills it (omega_c from the gimbal gyro minus the yaw encoder rate: the "YAW_REL_SIGN wrong" toggle
		flips it), the gimbal's heading error YAW_HOLD x omega_c / YAWRPM_KP (+ a ripple at the wheel rate), the power
		estimate, the demo's watt meter and the wheel temperatures."""
		s, k = self.state, self.k
		s["omega_c"] += (w_wheels - s["omega_c"]) * dt / CHASSIS_LAG_S
		s["chassis_ang"] += s["omega_c"] * dt
		sign = -1 if self.toggles["yaw_rel_sign_wrong"] else 1
		raw = sign * s["omega_c"] + random.gauss(0, 0.03)
		tau = k["YAW_FF_TAU"]
		s["omega_c_filt"] += (raw - s["omega_c_filt"]) * (dt / (tau + dt))
		kp = self.get("yaw_motor.rpm_pid.kp")
		if kp > 0:
			head = YAW_HOLD * s["omega_c"] / kp
		else:  # no yaw P (before init, or kp 0 written in Tune): the gimbal turns with the chassis
			head = 0.0 if abs(s["omega_c"]) < 1e-3 else math.copysign(math.pi, s["omega_c"])
		head += HEADING_RIPPLE * s["omega_c"] ** 2 * math.sin(4 * s["chassis_ang"]) + random.gauss(0, 0.002)
		for f, v in (("act_yaw", s["yaw"]), ("theta", s["adj"]), ("omega_rel", -raw), ("omega_c_raw", raw),
				("omega_c_filt", s["omega_c_filt"]), ("ff_out", 0.0), ("heading_err", head), ("lead", 0.0),
				("spin_active", s["spinning"]), ("interlock_bits", 0)):
			self.set("spin_dbg." + f, v)
		outs = [self.get("chassis_wheel[%d].output" % wi[w]) for w in chassis.WHEELS]
		rpms = [rpm[w] for w in chassis.WHEELS]
		s["p_est"] = spin.p_est(outs, rpms)
		s["p_meter"] = METER_GAIN * (s["p_est"] - 4 * th.P0) + 4 * METER_P0
		for w, o in zip(chassis.WHEELS, outs):  # 30 C at rest, warmer with the current (minutes)
			n = "chassis_wheel[%d].raw_data.temp" % wi[w]
			tmp = s.setdefault("temp_" + w, 30.0)
			s["temp_" + w] = tmp + (30.0 + 4.0 * spin.amps(o) ** 2 - tmp) * dt / 120.0
			self.set(n, round(s["temp_" + w]))

	def _gimbal(self, dt, on):
		s, k = self.state, self.k
		yaw, pit = _Pid(self, "yaw_motor.rpm_pid"), _Pid(self, "pitch_motor.rpm_pid")
		if on:
			d = self.get("gimbal_ctrl_data.delta_yaw") - self.get("g_remote_cmd.right_x") / 660 * 0.6 * dt
			d -= s["omega_g"] * dt
			self.set("gimbal_ctrl_data.delta_yaw", d)
			tp = self.get("gimbal_ctrl_data.pitch") + self.get("g_remote_cmd.right_y") / 660 * 0.5 * dt
			tp = max(k["PITCH_MIN_ANG"], min(k["PITCH_MAX_ANG"], tp))
			self.set("gimbal_ctrl_data.pitch", tp)
			yo = yaw.step(d, 0, dt)
			po = pit.step(tp, s["pit"], dt) + k["PITCH_GRAVITY_FF_COS"] * math.cos(s["pit"]) + \
				k["PITCH_GRAVITY_FF_SIN"] * math.sin(s["pit"])
			po = max(-20000, min(20000, po))
		else:
			yaw.reset()
			pit.reset()
			self.set("gimbal_ctrl_data.delta_yaw", 0)
			self.set("gimbal_ctrl_data.pitch", 0)
			yo = po = 0.0
		self.set("yaw_motor.output", yo)
		self.set("pitch_motor.output", po)
		s["omega_g"] += (yo * 0.0033 - s["omega_g"]) * dt / 0.03
		self.set("imu_heading.yaw", (self.get("imu_heading.yaw") + s["omega_g"] * dt))
		ga, gb = PITCH_PLANT_GRAVITY
		acc = 0.002 * (po - ga * math.cos(s["pit"]) - gb * math.sin(s["pit"])) - 8 * s["pit_rate"]
		if not on and s.get("hand_pit") is not None:  # held by hand: follows the hand
			acc = 40.0 * (s["hand_pit"] - s["pit"]) - 12 * s["pit_rate"]
		s["pit_rate"] += acc * dt
		s["pit"] = max(PITCH_STOPS[0], min(PITCH_STOPS[1], s["pit"] + s["pit_rate"] * dt))
		if s["pit"] in PITCH_STOPS:
			s["pit_rate"] = 0.0
		inv = -1 if self.toggles["imu_pitch_inverted"] else 1
		self.set("imu_heading.pit", inv * s["pit"] + random.gauss(0, 0.0005))
		self.set("pitch_motor.angle_data.adj_ang", PITCH_ENC[0] * s["pit"] + PITCH_ENC[1] + random.gauss(0, 0.0003))

	def _launcher(self, dt, on, lsw, kb):
		s, k = self.state, self.k
		li, ri = self.fly_idx()
		fire = on and (lsw == 1 and (not kb or self.rc["mouse_left"]))
		spin = on and lsw in (1, 3)
		speed = int(k["PROJECTILE_SPEED"] * k["PROJECTILE_SPEED_RATIO"])
		for i, sign in ((li, 1), (ri, -1)):
			p = _Pid(self, "flywheel_motor[%d].rpm_pid" % i)
			r = self.get("flywheel_motor[%d].raw_data.rpm" % i)
			out = p.step(sign * speed * k["FRICTION_INVERT"], r, dt) if spin else 0.0
			if not spin:
				p.reset()
			self.set("flywheel_motor[%d].output" % i, out)
			self.set("flywheel_motor[%d].raw_data.rpm" % i, r + (1.0 * out - 0.1 * r) * dt + random.gauss(0, 4))
		l, r = self.get("flywheel_motor[%d].raw_data.rpm" % li), self.get("flywheel_motor[%d].raw_data.rpm" % ri)
		at_speed = abs(abs(l) - speed) < k["LAUNCHER_MARGIN"] and abs(abs(r) - speed) < k["LAUNCHER_MARGIN"]
		self.set("launcher_ctrl_data.firing", 1 if fire else 0)
		st = s["feeder"]
		torque = self.get("feeder_motor.raw_data.torque")
		jammed = abs(torque) > k["FEEDER_JAM_TORQUE"] and \
			abs(self.get("feeder_motor.raw_data.rpm")) < k["FEEDER_JAM_RPM"]
		if not fire and self.toggles["feeder_fsm_bug"] and spin and st in (1, 3, 5):
			# PR #44's bug: JAM -> SPINUP -> FIRING -> JAM with fire released, the feeder still reads jammed
			if st == 3:
				st = 1 if s["t"] > s["jam_until"] else 3
			elif st == 1:
				st = 5 if at_speed else 1
			else:
				st, s["jam_until"] = 3, s["t"] + 0.05
		elif not fire:
			st = 0
		elif st == 3:
			st = 1 if s["t"] > s["jam_until"] else 3
		elif not at_speed:
			st = 1
		elif st == 5 and jammed:  # launcher_control(): |torque| > FEEDER_JAM_TORQUE with |rpm| < FEEDER_JAM_RPM
			st, s["jam_until"] = 3, s["t"] + k["FEEDER_UNJAM_TIME"] / 1000.0
		else:
			st = 5
			if random.random() < 0.15 * dt:
				st, s["jam_until"] = 3, s["t"] + 0.05
		s["feeder"] = st
		self.set("feeder_state", st)
		# The demo feeder's D is filtered (tau 0.5 s) so it tracks; the firmware's is not (no d_lpf_tau on the feeder):
		# with FEEDER_KD 3 that flips the output every cycle. "feeder chatter" runs it the firmware's way.
		fp = _Pid(self, "feeder_motor.rpm_pid", 0.0 if self.toggles["feeder_chatter"] else 0.5)
		inv = k["FEEDER_INVERT"]
		target = {5: 1200 / 8 * 36 * inv, 3: -500 * 36 * inv}.get(st, 0)
		fr = self.get("feeder_motor.raw_data.rpm")
		out = fp.step(target, fr, dt) if on else 0.0
		self.set("feeder_motor.output", out)
		# the C610's current reading lags the command (~20 ms)
		self.set("feeder_motor.raw_data.torque", torque + (out - torque) * dt / 0.02)
		if self.toggles["feeder_stalled"]:  # the motor doesn't turn, whatever the current (C610 / cable / motor)
			self.set("feeder_motor.raw_data.rpm", random.gauss(0, 30))
		else:
			self.set("feeder_motor.raw_data.rpm", fr + (3.0 * out - fr) * dt / 0.05)
		phys = (1 if fr * inv > 0 else -1) * (-1 if self.toggles["feeder_inverted"] else 1)
		self.feed_dir = "-" if abs(fr) < 200 else ("towards the flywheels" if phys > 0 else "AWAY from the flywheels")

	def close(self):
		self._stop.set()


# ---------------------------------------------------------------------------
# the remote / switch panel
# ---------------------------------------------------------------------------
def open_panel(root, probe):
	import tkinter as tk
	from tkinter import ttk
	w = tk.Toplevel(root)
	w.title("Demo board: remote and toggles")
	rc = probe.rc
	f = ttk.Frame(w, padding=8)
	f.pack(fill="both", expand=True)
	row = 0
	for name in ("left_x", "left_y", "right_x", "right_y", "side_dial"):
		ttk.Label(f, text=name).grid(row=row, column=0, sticky="w")
		var = tk.IntVar(value=rc[name])

		def on(v, n=name, var=var):
			rc[n] = int(float(v))
		s = tk.Scale(f, from_=-660, to=660, orient="horizontal", length=260, command=on, showvalue=True)
		s.grid(row=row, column=1, columnspan=3, sticky="ew")
		ttk.Button(f, text="0", width=3, command=lambda s=s, n=name: (s.set(0), rc.__setitem__(n, 0))).grid(
			row=row, column=4)
		row += 1
	for label, key in (("left switch", "lsw"), ("right switch", "rsw")):
		ttk.Label(f, text=label).grid(row=row, column=0, sticky="w")
		var = tk.IntVar(value=rc[key])
		for c, (txt, val) in enumerate((("UP", 1), ("MID", 3), ("DOWN", 2))):
			ttk.Radiobutton(f, text=txt, value=val, variable=var,
				command=lambda k=key, v=var: rc.__setitem__(k, v.get())).grid(row=row, column=1 + c, sticky="w")
		row += 1
	ttk.Label(f, text="mode").grid(row=row, column=0, sticky="w")
	mv = tk.IntVar(value=rc["mode"])
	ttk.Radiobutton(f, text="remote", value=2, variable=mv, command=lambda: rc.__setitem__("mode", 2)).grid(
		row=row, column=1, sticky="w")
	ttk.Radiobutton(f, text="keyboard", value=1, variable=mv, command=lambda: rc.__setitem__("mode", 1)).grid(
		row=row, column=2, sticky="w")
	row += 1
	kf = ttk.Frame(f)
	kf.grid(row=row, column=0, columnspan=5, sticky="w")
	for key in REPO_BITS + ["mouse L"]:
		var = tk.BooleanVar()

		def tog(k=key, v=var):
			if k == "mouse L":
				rc["mouse_left"] = int(v.get())
			elif v.get():
				rc["keys"].add(k)
			else:
				rc["keys"].discard(k)
		ttk.Checkbutton(kf, text=key, variable=var, command=tog).pack(side="left")
	row += 1
	ttk.Button(f, text="Turn barrel 30 deg by hand", command=lambda: probe.turn_barrel()).grid(row=row, column=0,
		columnspan=2, sticky="w", pady=4)
	row += 1
	ttk.Separator(f).grid(row=row, column=0, columnspan=5, sticky="ew", pady=4)
	row += 1
	ttk.Label(f, text="Wheel layout of the demo robot: %s" % chassis.LAYOUT_TEXT[probe.layout]).grid(
		row=row, column=0, columnspan=5, sticky="w")
	row += 1
	for key, txt in (("wrong_hand", "wrong hand (45 deg mecanum: the robot has the other hand)"),
			("wrong_corner", "wheel on the wrong corner (FR and FL swapped)"),
			("column_reversed", "column reversed (drives backwards on forward)"),
			("feeder_inverted", "feeder inverted (turns away from the flywheels)"),
			("feeder_fsm_bug", "feeder FSM bug (PR #44: jam loop after fire is released)"),
			("feeder_stalled", "feeder stalled (motor doesn't turn: C610 / cable / motor)"),
			("feeder_chatter", "feeder chatter (unfiltered per-second D, as the firmware: try kd 0 in Tune)"),
			("current_limited", "slow: current-limited wheels"), ("different_build", "different build flashed"),
			("datasheet_keys", "receiver sends keys in datasheet order"), ("stick_drift", "stick drift (right_y +4)"),
			("imu_pitch_inverted", "IMU pitch inverted (what the window reads)"),
			("ref_unplugged", "referee: unplugged (no bytes)"), ("ref_wrong_baud", "referee: wrong baud (bytes, no frames)"),
			("yaw_rel_sign_wrong", "YAW_REL_SIGN wrong (spin_dbg.omega_c_filt has the wrong sign)"),
			("remote_online", "remote online")):
		var = tk.BooleanVar(value=probe.toggles[key])
		ttk.Checkbutton(f, text=txt, variable=var, command=lambda k=key, v=var: probe.toggles.__setitem__(
			k, v.get())).grid(row=row, column=0, columnspan=5, sticky="w")
		row += 1
	mot = tk.StringVar()
	ttk.Label(f, textvariable=mot, foreground="#1565c0").grid(row=row, column=0, columnspan=5, sticky="w", pady=6)

	def tick():
		if not w.winfo_exists():
			return
		mot.set("What you would see:  robot %s;  feeder pushes %s;  barrel %.0f deg from centre;  watt meter on the "
			"chassis supply %.0f W" % (probe.motion, probe.feed_dir, math.degrees(probe.state["adj"]),
			probe.state["p_meter"]))
		w.after(200, tick)
	tick()
	return w
