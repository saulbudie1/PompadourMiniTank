/*
 * remote_logic.h
 *
 * DR16 stick helpers for control_remote.c. Pure function only (no HAL, no
 * FreeRTOS, no globals), same pattern as spin_logic.h, so the host test in
 * tests/test_remote_deadband.c can compile it with the PC's gcc.
 */

#ifndef UTILS_INC_REMOTE_LOGIC_H_
#define UTILS_INC_REMOTE_LOGIC_H_

#include <stdint.h>

/* Stick deadband, in DR16 counts. full is the stick's full scale (RC_LIMITS,
 * 660), deadband the band around centre:
 *   |v| <= deadband  ->  0
 *   otherwise        ->  (v - sign(v) * deadband) * full / (full - deadband)
 * rounded to nearest and clamped to +/-full. So the output starts from 0 at
 * the edge of the band with no jump, and full stick still gives +/-full.
 * deadband <= 0: v clamped to +/-full. full <= deadband (no range left): 0. */
int16_t remote_deadband(int16_t v, int16_t deadband, int16_t full);

#endif /* UTILS_INC_REMOTE_LOGIC_H_ */
