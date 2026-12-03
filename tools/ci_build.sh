#!/usr/bin/env bash
# Cross-build the darkstd firmware without STM32CubeIDE.
#
# Mirrors the Debug configuration in darkstd/.cproject: same CPU/FPU flags,
# defines, include paths (the project-relative ones) and linker script, so it
# should give the same errors and warnings as a CubeIDE build.
#
# Usage:  tools/ci_build.sh            (from anywhere in the repo)
#         EXTRA_DEFS="-DCHASSIS_MOTOR_TYPE=TYPE_M3508" tools/ci_build.sh
#         builds another config: EXTRA_DEFS is appended to the defines.
# Needs:  arm-none-eabi-gcc on PATH. Works in Linux and in Git Bash on Windows.
# Output: darkstd/build/ci/darkstd.elf (+ .map, compile.log), objects alongside.
# Exit:   non-zero if any file fails to compile or the link fails.

set -u

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PROJ="$ROOT/darkstd"
# Relative to $PROJ, so a repo path with spaces (Windows user folders) is fine.
OUT="build/ci"
CC="${CC_ARM:-arm-none-eabi-gcc}"

if ! command -v "$CC" >/dev/null 2>&1; then
	echo "error: $CC not found on PATH" >&2
	exit 1
fi

MCU_FLAGS="-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard"
DEFS="-DUSE_HAL_DRIVER -DSTM32F407xx -DUSE_FULL_LL_DRIVER -DDEBUG ${EXTRA_DEFS:-}"

# C compiler include paths from .cproject (Debug), relative entries only.
# Core/utils/Inc is listed there as ${workspace_loc:/${ProjName}/Core/utils/Inc},
# which is the same project-relative folder.
INCS="
Core/Inc
Core/robot_config
lib
Core/Tasks/Inc
Core/BSP/Inc
Drivers/STM32F4xx_HAL_Driver/Inc
Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
Middlewares/Third_Party/FreeRTOS/Source/include
Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
Drivers/CMSIS/Device/ST/STM32F4xx/Include
Drivers/CMSIS/Include
USB_DEVICE/App
USB_DEVICE/Target
Middlewares/ST/STM32_USB_Device_Library/Core/Inc
Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2
Core/utils/Inc
"
INC_FLAGS=""
for d in $INCS; do
	INC_FLAGS="$INC_FLAGS -I$d"
done

# CubeIDE defaults for the Debug build: -O0 -g3, -Wall, gnu11, separate sections.
CFLAGS="$MCU_FLAGS -std=gnu11 -g3 -O0 -Wall -ffunction-sections -fdata-sections $DEFS $INC_FLAGS"
ASFLAGS="$MCU_FLAGS -g3 -DDEBUG -x assembler-with-cpp"
LDFLAGS="$MCU_FLAGS -T STM32F407IGHX_FLASH.ld --specs=nosys.specs \
-Wl,-Map=$OUT/darkstd.map -Wl,--gc-sections -static \
-u _printf_float -u _scanf_float -Wl,--start-group -lc -lm -Wl,--end-group"

cd "$PROJ" || exit 1
mkdir -p "$OUT"

# New spinspin, todo 6 and todo 8 code must also be clean under these
# (docs/SPINSPIN_SPEC.md, ground rule 4). They are added on top of the CubeIDE
# flags for these files only, so the rest of the build still matches CubeIDE.
STRICT_FILES="Core/utils/Src/spin_logic.c Core/utils/Src/launcher_logic.c Core/utils/Src/chassis_motor_logic.c Core/utils/Src/ring_span.c Core/utils/Src/ref_link.c Core/utils/Src/gyro_cal.c Core/utils/Src/power_limit_logic.c Core/utils/Src/remote_logic.c Core/utils/Src/pitch_logic.c Core/utils/Src/gimbal_logic.c"
STRICT_FLAGS="-Wextra -Wdouble-promotion -Werror"

# Source folders from .cproject <sourceEntries>.
SRCS="$(find Core Drivers Middlewares USB_DEVICE -name '*.c' -o -name '*.s' | sort)"

LOG="$OUT/compile.log"
: > "$LOG"
fail=0
nfiles=0
objs=""
for src in $SRCS; do
	obj="$OUT/${src%.*}.o"
	mkdir -p "$(dirname "$obj")"
	case "$src" in
		*.s) "$CC" $ASFLAGS -c "$src" -o "$obj" 2>"$OUT/last.log" || fail=1 ;;
		*)
			extra=""
			for f in $STRICT_FILES; do
				[ "$src" = "$f" ] && extra="$STRICT_FLAGS"
			done
			"$CC" $CFLAGS $extra -c "$src" -o "$obj" 2>"$OUT/last.log" || fail=1 ;;
	esac
	cat "$OUT/last.log" >&2
	cat "$OUT/last.log" >> "$LOG"
	objs="$objs $obj"
	nfiles=$((nfiles + 1))
done
rm -f "$OUT/last.log"

if [ "$fail" -ne 0 ]; then
	echo "BUILD FAILED: compile errors (see above)" >&2
	exit 1
fi

if ! "$CC" -o "$OUT/darkstd.elf" $objs $LDFLAGS; then
	echo "BUILD FAILED: link error" >&2
	exit 1
fi

nwarn=$(grep -c 'warning:' "$LOG" || true)
echo "Built $nfiles files, $nwarn compiler warnings."
if command -v arm-none-eabi-size >/dev/null 2>&1; then
	arm-none-eabi-size "$OUT/darkstd.elf"
fi
