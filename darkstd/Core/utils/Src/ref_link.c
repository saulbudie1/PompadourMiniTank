/*
 * ref_link.c
 *
 * Referee link reset policy. See ref_link.h.
 */

#include "ref_link.h"

ref_link_action_t ref_link_step(ref_link_t *s, uint32_t now_ms,
		uint32_t rx_bytes, uint8_t frame_ok) {
	if (!s->init) {
		s->last_rx_bytes = rx_bytes;
		s->last_rx_ms = now_ms;
		s->last_ok_ms = now_ms;
		s->init = 1;
		return REF_LINK_NONE;
	}

	if (rx_bytes != s->last_rx_bytes || frame_ok) {
		/* Bytes again after a quiet spell (a replug, or the line restarting
		 * after a silent reset, however soon): give the parser a full
		 * REF_STUCK_MS from now, so a first wake that ends mid-frame is not
		 * taken as stuck. */
		if (s->init == 2 || (uint32_t) (now_ms - s->last_rx_ms) >= REF_STUCK_MS) {
			s->last_ok_ms = now_ms;
		}
		s->init = 1;
		s->last_rx_bytes = rx_bytes;
		s->last_rx_ms = now_ms;
	}
	if (frame_ok) {
		s->last_ok_ms = now_ms;
	}

	uint32_t rx_age = now_ms - s->last_rx_ms;
	uint32_t ok_age = now_ms - s->last_ok_ms;
	/* Silent: nothing on the line. Stuck: bytes in the last REF_STUCK_MS
	 * (so still arriving), but no frame for REF_STUCK_MS. A line that just
	 * went quiet mid-frame is neither until REF_SILENT_MS. */
	if (rx_age >= REF_SILENT_MS
			|| (rx_age < REF_STUCK_MS && ok_age >= REF_STUCK_MS)) {
		/* last_rx_ms is now the reset time, not a byte time: after a silent
		 * reset, init = 2 makes the next bytes start a fresh window */
		s->init = rx_age >= REF_SILENT_MS ? 2 : 1;
		s->last_rx_ms = now_ms;
		s->last_ok_ms = now_ms;
		return REF_LINK_RESET;
	}
	return REF_LINK_NONE;
}
