/*
 * power_limit_logic.c
 *
 * Gate for the referee power-buffer limit. See power_limit_logic.h.
 */

#include "power_limit_logic.h"

void power_buffer_gate_init(power_buffer_gate_t *g, uint32_t txno) {
	g->last_txno = txno;
	g->seen = 0;
}

uint8_t power_buffer_gate_step(power_buffer_gate_t *g, uint32_t txno,
		uint16_t buffer_energy) {
	if (txno != g->last_txno) {
		g->last_txno = txno;
		if (buffer_energy != 0) {
			g->seen = 1;
		}
	}
	return g->seen;
}
