/*
 * remote_logic.c
 *
 * See remote_logic.h. Host-tested in tests/test_remote_deadband.c.
 */

#include "remote_logic.h"

/* int32_t maths on the magnitude, so the result is odd (f(-v) = -f(v)) and
 * INT16_MIN can't overflow: |v| <= 32768, times full <= 32767 fits. */
int16_t remote_deadband(int16_t v, int16_t deadband, int16_t full) {
	int32_t mag = (v < 0) ? -(int32_t) v : (int32_t) v;
	int32_t out;

	if (full <= 0) {
		return 0;
	}
	if (deadband <= 0) {
		out = mag;
	} else if (full <= deadband || mag <= deadband) {
		return 0;
	} else {
		int32_t span = (int32_t) full - deadband;
		// round to nearest: (num + den / 2) / den, num and den > 0
		out = ((mag - deadband) * full + span / 2) / span;
	}
	if (out > full) {
		out = full;
	}
	return (int16_t) ((v < 0) ? -out : out);
}
