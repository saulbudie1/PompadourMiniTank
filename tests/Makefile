# Host tests for the pure spinspin logic (darkstd/Core/utils/Src/spin_logic.c),
# the todo 6 launcher switch logic (launcher_logic.c) and the todo 8 chassis
# motor helpers (chassis_motor_logic.c) and wheel tables
# (darknus_2026_wheels.h), and the referee power-buffer gate
# (power_limit_logic.c), the DR16 stick deadband (remote_logic.c) and the
# pitch output with gyro damping, encoder target clamp and gravity
# feedforward (pitch_logic.c), and the gimbal gyro brake, gyro low-pass,
# target-rate estimate and target feedforward (gimbal_logic.c).
# Uses the PC's gcc, not the ARM toolchain.
#
#   make test     build and run every test
#   make clean
#
# Each test binary is built together with spin_logic.c, so a test that needs
# different config values can get its own -D flags (see TEST_FLAGS_<name>).

HOST_CC ?= gcc
CFLAGS  = -std=c99 -Wall -Wextra -Wdouble-promotion -Werror -O1 -g
LDLIBS  = -lm

ROOT    = ..
INCS    = -I$(ROOT)/darkstd/Core/utils/Inc -I$(ROOT)/darkstd/Core/robot_config -I.
SRC     = $(ROOT)/darkstd/Core/utils/Src/spin_logic.c \
          $(ROOT)/darkstd/Core/utils/Src/launcher_logic.c \
          $(ROOT)/darkstd/Core/utils/Src/chassis_motor_logic.c \
          $(ROOT)/darkstd/Core/utils/Src/ring_span.c \
          $(ROOT)/darkstd/Core/utils/Src/ref_link.c \
          $(ROOT)/darkstd/Core/utils/Src/gyro_cal.c \
          $(ROOT)/darkstd/Core/utils/Src/power_limit_logic.c \
          $(ROOT)/darkstd/Core/utils/Src/remote_logic.c \
          $(ROOT)/darkstd/Core/utils/Src/pitch_logic.c \
          $(ROOT)/darkstd/Core/utils/Src/gimbal_logic.c
DEPS    = $(SRC) $(ROOT)/darkstd/Core/utils/Inc/spin_logic.h \
          $(ROOT)/darkstd/Core/utils/Inc/launcher_logic.h \
          $(ROOT)/darkstd/Core/utils/Inc/chassis_motor_logic.h \
          $(ROOT)/darkstd/Core/utils/Inc/ring_span.h \
          $(ROOT)/darkstd/Core/utils/Inc/ref_link.h \
          $(ROOT)/darkstd/Core/utils/Inc/gyro_cal.h \
          $(ROOT)/darkstd/Core/utils/Inc/power_limit_logic.h \
          $(ROOT)/darkstd/Core/utils/Inc/remote_logic.h \
          $(ROOT)/darkstd/Core/utils/Inc/pitch_logic.h \
          $(ROOT)/darkstd/Core/utils/Inc/gimbal_logic.h \
          $(ROOT)/darkstd/Core/robot_config/darknus_2026_spin.h \
          $(ROOT)/darkstd/Core/robot_config/darknus_2026_wheels.h test.h spin_test_util.h

BUILD   = build
TESTS   = test_spin_logic test_spin_invert test_spin_phase2 sim_gimbal sim_drift
TESTS  += test_spin_phase3_off test_spin_kbmap test_spin_any_switch test_spin_desat test_spin_variable test_spin_power test_spin_hit test_spin_face
TESTS  += test_launcher_switch test_launcher_keyboard test_launcher_heat test_ring_span test_ref_link
TESTS  += test_chassis_motor
TESTS  += test_gyro_cal
TESTS  += test_power_limit
TESTS  += test_remote_deadband
TESTS  += test_pitch_damping
TESTS  += test_pitch_enc_clamp
TESTS  += test_pitch_gravity
TESTS  += test_gyro_brake
TESTS  += test_target_ff
# test_wheel_mix.c is built once per MECANUM_45_HAND (rule below)
TESTS  += test_wheel_mix_a test_wheel_mix_b
TESTS  += test_wheel_omni

TEST_FLAGS_test_spin_invert = -DSPIN_DIAL_INVERT=-1
TEST_FLAGS_test_spin_kbmap = -DSPIN_KB_MAP -DSPIN_KB_FRAC=0.5f
TEST_FLAGS_test_spin_any_switch = -DSPIN_DIAL_ANY_SWITCH
TEST_FLAGS_test_spin_variable = -DSPIN_VARIABLE_ENABLE
TEST_FLAGS_test_spin_power = -DSPIN_POWER_AWARE
TEST_FLAGS_test_spin_hit = -DSPIN_AUTO_ON_HIT -DSPIN_KB_FRAC=0.5f
TEST_FLAGS_test_wheel_mix_a = -DWHEELS_MECANUM_45 -DMECANUM_45_HAND=MECANUM_45_HAND_A
TEST_FLAGS_test_wheel_mix_b = -DWHEELS_MECANUM_45 -DMECANUM_45_HAND=MECANUM_45_HAND_B
TEST_FLAGS_test_wheel_omni = -DWHEELS_OMNI

# The referee frame parser (bsp_referee.c) on the host: stubs/referee has a
# board_lib.h without the HAL, and the test defines the queue and CRC
# functions the parser calls. Built without $(SRC) (rule below).
TESTS  += test_referee_frame
REF_SRC  = $(ROOT)/darkstd/Core/BSP/Src/bsp_referee.c
REF_DEPS = $(REF_SRC) $(ROOT)/darkstd/Core/BSP/Inc/bsp_referee.h \
           $(ROOT)/darkstd/Core/BSP/Inc/referee_msgs.h \
           stubs/referee/board_lib.h stubs/referee/master_task.h test.h

BINS    = $(addprefix $(BUILD)/,$(TESTS))

.PHONY: test clean

test: $(BINS)
	@set -e; for t in $(BINS); do echo "== $$t"; ./$$t; done

$(BUILD)/test_wheel_mix_%: test_wheel_mix.c $(DEPS) | $(BUILD)
	$(HOST_CC) $(CFLAGS) $(TEST_FLAGS_test_wheel_mix_$*) $(INCS) -o $@ $< $(SRC) $(LDLIBS)

# -Wno-unused-parameter: ref_get_msg_from_buffer() takes len and doesn't use it
$(BUILD)/test_referee_frame: test_referee_frame.c $(REF_DEPS) | $(BUILD)
	$(HOST_CC) $(CFLAGS) -Wno-unused-parameter -Istubs/referee -I$(ROOT)/darkstd/Core/BSP/Inc -I. -o $@ $< $(REF_SRC) $(LDLIBS)

$(BUILD)/%: %.c $(DEPS) | $(BUILD)
	$(HOST_CC) $(CFLAGS) $(TEST_FLAGS_$*) $(INCS) -o $@ $< $(SRC) $(LDLIBS)

$(BUILD):
	mkdir -p $(BUILD)

clean:
	rm -rf $(BUILD)
