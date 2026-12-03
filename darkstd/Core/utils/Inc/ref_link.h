/*
 * ref_link.h
 *
 * When to reset the referee UART link (parser + DMA). Pure functions only (no
 * HAL, no FreeRTOS, no globals), same pattern as spin_logic.h, so the host
 * test in tests/test_ref_link.c can compile ref_link.c with the PC's gcc.
 *
 * Time based, called once per wake of referee_processing_task:
 * - bytes are arriving (no gap of REF_STUCK_MS or more) but no frame has
 *   decoded for REF_STUCK_MS: the parser is out of sync, reset;
 * - no bytes at all for REF_SILENT_MS: the DMA may have stopped after a UART
 *   error (there is no HAL_UART_ErrorCallback), reset. This repeats every
 *   REF_SILENT_MS while the line stays silent, which is harmless.
 * A wake that just ends mid-frame never causes a reset by itself.
 */

#ifndef UTILS_INC_REF_LINK_H_
#define UTILS_INC_REF_LINK_H_

#include <stdint.h>

#ifndef REF_STUCK_MS
#define REF_STUCK_MS	500		// 5 missed 0x0202 frames at 10 Hz
#endif
#ifndef REF_SILENT_MS
#define REF_SILENT_MS	2000
#endif

/* State kept between calls. Zero it to start; the first call only seeds. */
typedef struct {
	uint32_t last_rx_bytes;	// rx_bytes at the last call
	uint32_t last_rx_ms;	// when rx_bytes last changed
	uint32_t last_ok_ms;	// when a frame last decoded, or bytes restarted after a quiet spell
	uint8_t init;			// 0 not seeded, 1 seeded, 2 silent reset and no byte since
} ref_link_t;

typedef enum {
	REF_LINK_NONE,
	REF_LINK_RESET		// reset the parser and the UART now
} ref_link_action_t;

/* Call once per wake, after the decode loop. rx_bytes = g_ref_rx_bytes
 * (cumulative bytes queued by the UART callback), frame_ok = at least one
 * PROCESS_SUCCESS this wake. After a RESET both timers restart from now_ms.
 * Times are wrap-safe (uint32_t differences of values only this caller
 * writes). */
ref_link_action_t ref_link_step(ref_link_t *s, uint32_t now_ms,
		uint32_t rx_bytes, uint8_t frame_ok);

#endif /* UTILS_INC_REF_LINK_H_ */
