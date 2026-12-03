"""What the window reads and writes in the firmware (main, b610e94). The step-0 report in one place.

Every name here was checked against the source; file:line refs are for main at b610e94. The follow-up names
(act_yaw, follow_face, launcher_ctrl_data.firing, g_ref_rx_bytes, g_ref_link_resets, ref_robot_data_txno,
ref_power_data.buffer_energy, pitch_motor.angle_data.adj_ang) were checked in the ELF of main 30bbdb8.
"""

# pid_data_t (utils/Inc/typedefs.h:47-62): kp ki kd error[2] integral int_max max_out output ...
# speed_pid() (utils/Src/motor_control.c:211): error = setpoint - measurement, stored in error[0]
# after the update, so for a speed loop target = error[0] + measurement.
GAIN_FIELDS = ["kp", "ki", "kd", "int_max", "max_out"]

# Chassis wheel positions -> array index comes from *_MOTOR_ID (darknus_2026_config.h:480-483:
# FL=0, BL=1, BR=2, FR=3), so chassis_wheel[] is NOT in FR, FL, BL, BR order.
WHEELS = ["FR", "FL", "BL", "BR"]
WHEEL_ID_DEFAULT = {"FR": 3, "FL": 0, "BL": 1, "BR": 2}

# max_out of the wheel speed loops is reassigned every cycle in chassis_motion_control()
# (movement_control_task.c:314-317, CHASSIS_CURRENT_LIMIT * wheel_buffer_limit). The chassis-follow
# kp/ki/kd are reassigned every frame by chassis_centering_config() (control_input_task.c:351-353 via :219,
# #else branch: yaw_pid_data.kp = CHASSIS_YAW_KP ...), called from chassis_center_yaw().
READONLY = {
	("wheels", "max_out"): "rewritten every cycle in chassis_motion_control() (movement_control_task.c)",
	("follow", "kp"): "rewritten every frame in chassis_centering_config() (control_input_task.c)",
	("follow", "ki"): "rewritten every frame in chassis_centering_config() (control_input_task.c)",
	("follow", "kd"): "rewritten every frame in chassis_centering_config() (control_input_task.c)",
}
# PR #45 sets the follow gains once and adds CHASSIS_YAW_D_LPF_TAU: with it the follow kp/ki/kd are live.
# Anything else the firmware rewrites is caught at run time by the write-back check (Tune tab).
FOLLOW_LIVE_MACRO = "CHASSIS_YAW_D_LPF_TAU"


def readonly_for(ms):
	"""READONLY for this build: the follow gains are live on a build with PR #45."""
	ro = dict(READONLY)
	if ms is not None and ms.defined(FOLLOW_LIVE_MACRO):
		for f in ("kp", "ki", "kd"):
			ro.pop(("follow", f), None)
	return ro


class Loop:
	def __init__(self, key, title, instances, macros, signals, target=None, actual=None, output=None,
			error=None, labels=None, extras=(), ro=None, params=None):
		self.key, self.title = key, title
		self.extras = list(extras)  # [(row name, expr)]: extra writable rows, shown only when the ELF has them
		self.ro = READONLY if ro is None else ro
		self.instances = instances  # [pid_data_t expression]
		self.labels = labels or [""] * len(instances)
		self.macros = macros  # field -> #define name
		self.signals = signals  # name -> expression (read for the plot)
		self.target, self.actual, self.output, self.error = target, actual, output, error
		# A loop that is not a PID (spin): {row: variable}. Its rows have a baseline, live value and Revert like the
		# gain rows. fields = the rows a loop writes, baselines and reverts.
		self.params = dict(params or {})
		self.fields = list(self.params) if params is not None else list(GAIN_FIELDS)

	def readonly(self, field):
		return self.ro.get((self.key, field))

	def exprs(self, field):
		if field in self.params:
			return [self.params[field]]
		return ["%s.%s" % (i, field) for i in self.instances]

	def present_extras(self, has_expr):
		"""The extras rows whose variable is in this ELF (has_expr(expr) -> bool)."""
		return [(n, e) for n, e in self.extras if has_expr(e)]


def wheel_index(ms):
	"""{"FR": index, ...} from the build's *_MOTOR_ID (defaults if unknown)."""
	out = {}
	for w in WHEELS:
		v = ms.value("%s_MOTOR_ID" % w) if ms is not None else None
		out[w] = int(v) if v is not None else WHEEL_ID_DEFAULT[w]
	return out


def flywheel_index(ms):
	l = ms.value("LFRICTION_MOTOR_ID") if ms is not None else None
	r = ms.value("RFRICTION_MOTOR_ID") if ms is not None else None
	return int(l if l is not None else 3) - 1, int(r if r is not None else 1) - 1


def flywheel_dirs(ms):
	"""(LFRICTION_DIR, RFRICTION_DIR, note). PR #42 adds them; an older build has neither: 1 / 1."""
	l = ms.value("LFRICTION_DIR") if ms is not None else None
	r = ms.value("RFRICTION_DIR") if ms is not None else None
	if l is None and r is None:
		return 1, 1, "old build: no per-wheel DIR (assumed 1 / 1)"
	return int(l if l is not None else 1), int(r if r is not None else 1), "LFRICTION_DIR %s, RFRICTION_DIR %s" % (
		ms.text("LFRICTION_DIR"), ms.text("RFRICTION_DIR"))


# chassis_center_yaw(): follow_ang = spin_wrap_pi(adj_ang - follow_face); follow_face is file-static in
# control_input_task.c (0 unless SPIN_EXIT_NEAREST_FACE moved it). act_yaw is movement_control_task.c's
# ramped yaw command (normalised; chassis.yaw_factor turns it into rad/s).
FOLLOW = {"yaw_ang": "yaw_motor.angle_data.adj_ang", "face": "follow_face", "act_yaw": "act_yaw",
	"out": "yaw_pid_data.output", "max_out": "yaw_pid_data.max_out", "kp": "yaw_pid_data.kp",
	"ki": "yaw_pid_data.ki", "kd": "yaw_pid_data.kd"}


SPIN_VAR = "g_spin_rate_max"  # S1 (feat/spin-rate-runtime): the spin cap as a variable, SPIN_RATE_MAX before it


def spin_loop(ms, has_var=True):
	"""Tune tab's spin loop: one writable row, g_spin_rate_max (S1), the spin cap in normalised units. A build without
	it gets no writable row (params {}): the Tune tab shows SPIN_RATE_MAX read-only, "rebuild (needs S1)"."""
	from . import spin
	return Loop("spin", "Spin (g_spin_rate_max)", [], {SPIN_VAR: "SPIN_RATE_MAX"}, spin.keys(ms),
		params={SPIN_VAR: SPIN_VAR} if has_var else {})


def loops(ms, has_expr=None):
	"""The Tune loops for this build. has_expr(expr) -> bool says what the ELF has (None: assume g_spin_rate_max)."""
	wi = wheel_index(ms)
	li, ri = flywheel_index(ms)
	cw = lambda w: "chassis_wheel[%d]" % wi[w]
	wheel_sig = {}
	for w in WHEELS:
		wheel_sig.update({"%s.rpm" % w: cw(w) + ".raw_data.rpm", "%s.err" % w: cw(w) + ".rpm_pid.error[0]",
			"%s.out" % w: cw(w) + ".rpm_pid.output"})
	fl = "flywheel_motor[%d]" % li
	fr = "flywheel_motor[%d]" % ri
	ro = readonly_for(ms)
	return {
		"wheels": Loop("wheels", "Chassis wheels (all 4)", [cw(w) + ".rpm_pid" for w in WHEELS],
			{"kp": "CHASSIS_KP", "ki": "CHASSIS_KI", "kd": "CHASSIS_KD", "int_max": "CHASSIS_INT_MAX",
				"max_out": "CHASSIS_MAX_CURRENT"}, wheel_sig, labels=WHEELS, ro=ro),
		# YAW_SINGLE_PID_LOOP: speed_pid(gimbal_ctrl_data.delta_yaw, 0, &yaw_motor.rpm_pid)
		# (gimbal_control_task.c:476), so error[0] is the heading error, rad.
		"yaw": Loop("yaw", "Yaw", ["yaw_motor.rpm_pid"],
			{"kp": "YAWRPM_KP", "ki": "YAWRPM_KI", "kd": "YAWRPM_KD", "int_max": "YAWRPM_INT_MAX",
				"max_out": "YAW_MAX_CURRENT"},
			# target heading = imu_heading.yaw + delta_yaw (delta_yaw is what is left to turn)
			{"err": "yaw_motor.rpm_pid.error[0]", "out": "yaw_motor.rpm_pid.output", "yaw": "imu_heading.yaw",
				"dyaw": "gimbal_ctrl_data.delta_yaw"},
			error="err", output="out",
			# yaw gyro brake and target-velocity FF (yaw_control()): rows appear only on a build
			# that has these variables
			extras=[("yaw_gyro_kd", "yaw_gyro_kd"), ("yaw_gyro_lpf_tau", "yaw_gyro_lpf_tau"),
				("yaw_vel_ff", "yaw_vel_ff")]),
		# PITCH_SINGLE_PID_LOOP: speed_pid(gimbal_ctrl_data.pitch, imu_heading.pit, &pitch_motor.rpm_pid)
		# (gimbal_control_task.c:409); the target is gimbal_ctrl_data.pitch, rad.
		"pitch": Loop("pitch", "Pitch", ["pitch_motor.rpm_pid"],
			{"kp": "PITCHRPM_KP", "ki": "PITCHRPM_KI", "kd": "PITCHRPM_KD", "int_max": "PITCHRPM_INT_MAX",
				"max_out": "PITCH_MAX_CURRENT"},
			{"pit": "imu_heading.pit", "target": "gimbal_ctrl_data.pitch", "out": "pitch_motor.rpm_pid.output"},
			target="target", actual="pit", output="out", extras=[("pitch_gyro_kd", "pitch_gyro_kd"),
				("pitch_gyro_lpf_tau", "pitch_gyro_lpf_tau"), ("pitch_vel_ff", "pitch_vel_ff"),
				("pitch_friction_ff", "pitch_friction_ff")]),
		# chassis_center_yaw(): speed_pid(0, -follow_ang, &yaw_pid_data), follow_ang = adj_ang - follow_face
		"follow": Loop("follow", "Chassis follow (yaw_pid_data)", ["yaw_pid_data"],
			{"kp": "CHASSIS_YAW_KP", "ki": "CHASSIS_YAW_KI", "kd": "CHASSIS_YAW_KD",
				"int_max": "CHASSIS_YAW_INT_MAX", "max_out": "CHASSIS_YAW_MAX_RPM"},
			dict(FOLLOW), error="yaw_ang", output="out", ro=ro),
		# flywheel_motor[] is indexed by CAN id - 1 (launcher_control_task.c:24)
		"flywheels": Loop("flywheels", "Flywheels (both)", [fl + ".rpm_pid", fr + ".rpm_pid"],
			{"kp": "FRICTION_KP", "ki": "FRICTION_KI", "kd": "FRICTION_KD", "int_max": "FRICTION_MAX_INT",
				"max_out": "FRICTION_MAX_CURRENT"},
			{"L.rpm": fl + ".raw_data.rpm", "L.err": fl + ".rpm_pid.error[0]", "L.out": fl + ".rpm_pid.output",
				"R.rpm": fr + ".raw_data.rpm", "R.err": fr + ".rpm_pid.error[0]", "R.out": fr + ".rpm_pid.output"},
			labels=["L", "R"]),
		"feeder": Loop("feeder", "Feeder", ["feeder_motor.rpm_pid"],
			{"kp": "FEEDER_KP", "ki": "FEEDER_KI", "kd": "FEEDER_KD", "int_max": "FEEDER_MAX_INT",
				"max_out": "FEEDER_MAX_CURRENT"},
			{"rpm": "feeder_motor.raw_data.rpm", "err": "feeder_motor.rpm_pid.error[0]",
				"out": "feeder_motor.rpm_pid.output", "state": "feeder_state"},
			output="out"),
		"spin": spin_loop(ms, has_expr is None or has_expr(SPIN_VAR)),
	}


LOOP_ORDER = ["wheels", "yaw", "pitch", "follow", "spin", "flywheels", "feeder"]

# Always read (header strip). uwTick is HAL's 1 ms tick; g_remote_cmd.last_time is HAL_GetTick() at
# the last DBUS frame (bsp_dbus_input.c:43). There is no rx counter. last_time is NOT only stamped by
# frames: when no frame arrives for 200 ms, control_input_task.c:145-148 restarts the UART and stamps
# last_time = HAL_GetTick() too. So with the remote off, uwTick - last_time saws 0..~200+ ms; a single
# reading below 100 ms proves nothing. remote_state() looks at the worst age over the last second.
HEADER = {"mode": "control_mode", "rsw": "g_remote_cmd.right_switch", "lsw": "g_remote_cmd.left_switch",
	"rc_time": "g_remote_cmd.last_time", "tick": "uwTick"}
MODES = {1: "keyboard", 2: "remote", 3: "SBC"}
# typedefs.h enum left_switch / right_switch, DR16 raw values: 1 = up, 3 = mid, 2 = down.
# Right: 1 = ge_RSW_SHUTDOWN, 3 = ge_RSW_GIMBAL, 2 = ge_RSW_ALL_ON. Left: 1 = UNSAFE, 3 = CONFIG, 2 = STANDBY.
# bsp_dbus_input.c:29-30 decodes them from byte 5 bits 4-7. g_remote_cmd is zero at boot
# (bsp_dbus_input.c:15), so 0 = no DBUS frame received since the last reset.
SWITCH = {1: "UP", 3: "MID", 2: "DOWN"}


def switch_text(v):
	if v is None:
		return "not read"
	if v == 0:
		return "none"
	return SWITCH.get(v, "raw %d" % v)


def frame_age(vals):
	t, l = vals.get(HEADER["tick"]), vals.get(HEADER["rc_time"])
	return None if t is None or l is None else (t - l) & 0xFFFFFFFF


def remote_state(ages, lsw, rsw, max_age_ms):
	"""ages: uwTick - last_time over the last ~1 s (ms). -> (online, text)."""
	if lsw == 0 and rsw == 0:
		return False, "OFFLINE (no frame since reset)"
	ages = [a for a in ages if a is not None]
	if not ages:
		return False, "frame age not read"
	worst = max(ages)
	if worst <= max_age_ms:
		return True, "online (age <= %d ms)" % worst
	return False, "OFFLINE (age up to %d ms > %d)" % (worst, max_age_ms)

# Outputs zeroed when the right switch goes UP. control_input_task.c: right switch == ge_RSW_SHUTDOWN
# -> control_reset() every frame: chassis_ctrl_data.enabled = 0, gimbal_ctrl_data.enabled = 0,
# launcher_ctrl_data.enabled = 0. Then each task zeroes its own outputs on its next cycle:
# movement_control_task.c (chassis_wheel[i].output = 0, 5 ms), gimbal_control_task.c (yaw/pitch
# output = 0, 2 ms), launcher_control_task.c (flywheels + feeder output = 0, 5 ms). The chassis CAN
# frame is also forced to 0 in send_chassis_current_to_motor() as soon as the switch reads UP.
def shutdown_outputs(ms):
	wi = wheel_index(ms)
	li, ri = flywheel_index(ms)
	out = {"%s wheel" % w: "chassis_wheel[%d].output" % wi[w] for w in WHEELS}
	out.update({"yaw": "yaw_motor.output", "pitch": "pitch_motor.output",
		"L flywheel": "flywheel_motor[%d].output" % li, "R flywheel": "flywheel_motor[%d].output" % ri,
		"feeder": "feeder_motor.output"})
	return out


def remote_vars():
	return {k: "g_remote_cmd." + k for k in ("left_x", "left_y", "right_x", "right_y", "side_dial",
		"keyboard_keys", "mouse_x", "mouse_y", "mouse_left")}


FEEDER_STATES = {0: "STANDBY", 1: "SPINUP", 2: "STEP", 3: "JAM", 4: "OVERHEAT", 5: "FIRING", 6: "FREE",
	7: "LOADED", 8: "FIRING_2", 9: "FIRING_3"}  # typedefs.h enum feeder_state_e
FEEDER_JAM, FEEDER_FIRING = 3, 5


# Referee strip (header and T4 b). g_ref_rx_bytes: bsp_usart.c:49, bytes queued from the referee UART since
# boot. g_ref_link_resets: referee_processing_task.c:66, full UART + parser resets by ref_link_step()
# (utils/ref_link.c: REF_SILENT_MS 2000 with no bytes, REF_STUCK_MS 500 with bytes but no frame).
# *_txno count decoded frames (referee_processing_task.c). g_ref_power_limit_applied is PR #29's.
REF = {"rx": "g_ref_rx_bytes", "resets": "g_ref_link_resets", "txno": "ref_power_data_txno",
	"robot_txno": "ref_robot_data_txno", "robot_id": "ref_robot_data.robot_id", "buffer": "ref_power_data.buffer_energy",
	"limit": "g_ref_power_limit_applied"}


def ref_timeouts(ms):
	"""(REF_SILENT_MS, REF_STUCK_MS) from the build, else ref_link.h's defaults."""
	s_ = ms.value("REF_SILENT_MS") if ms is not None else None
	t_ = ms.value("REF_STUCK_MS") if ms is not None else None
	return int(s_ or 2000), int(t_ or 500)
