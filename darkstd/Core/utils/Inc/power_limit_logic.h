/*
 * power_limit_logic.h
 *
 * When to trust the referee's power buffer for the chassis current limit
 * (update_power_limiter() in referee_processing_task.c, REF_POWER_LIM). Pure
 * functions only (no HAL, no FreeRTOS, no globals), same pattern as
 * spin_logic.h, so the host test in tests/test_power_limit.c can compile
 * power_limit_logic.c with the PC's gcc.
 *
 * With the MC02 offline (no server) the 0x0202 frames still come at 10 Hz,
 * but buffer_energy reads 0 (bench 29 Oct, runs/10), so the limiter held the
 * chassis at BUFFER_MIN (25 %) of CHASSIS_MAX_CURRENT for the whole run. So
 * the buffer is ignored (limit 1) until a non-zero buffer_energy has come in
 * a fresh 0x0202 frame (ref_power_data_txno changed) since boot. After that
 * the buffer curve applies as before, so a buffer that really empties later
 * still drops the limit to the floor.
 */

#ifndef UTILS_INC_POWER_LIMIT_LOGIC_H_
#define UTILS_INC_POWER_LIMIT_LOGIC_H_

#include <stdint.h>

typedef struct {
	uint32_t last_txno;	// ref_power_data_txno at the last call
	uint8_t seen;		// a non-zero buffer_energy came in a fresh frame
} power_buffer_gate_t;

/* txno: ref_power_data_txno now (0 at boot: no frame yet). A zeroed struct
 * is the same as init with txno 0. */
void power_buffer_gate_init(power_buffer_gate_t *g, uint32_t txno);

/* Call with the frame counter and buffer_energy of the latest 0x0202 data.
 * A value counts only if txno changed since the last call, so a frozen
 * counter (no new frames) never unlocks the gate. Returns 1 once the buffer
 * can be trusted, for good; 0 before that (use a limit of 1). */
uint8_t power_buffer_gate_step(power_buffer_gate_t *g, uint32_t txno,
		uint16_t buffer_energy);

#endif /* UTILS_INC_POWER_LIMIT_LOGIC_H_ */
