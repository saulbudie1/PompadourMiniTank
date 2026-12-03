/*
 * test_referee_frame.c - referee frame parser length limit
 * (darkstd/Core/BSP/Src/bsp_referee.c, ref_process_data).
 *
 * protocol_packet is 128 B and a frame is 7 (header + cmd_id) + data + 2
 * (CRC16) bytes, so data_length 119 is the largest that fits. 120 used to be
 * accepted, and its second CRC16 byte went to protocol_packet[128].
 *
 * Built with stubs/referee/board_lib.h (no HAL) and the stand-ins below for
 * the byte queue and the CRCs. CRC8 always passes, so any length gets past
 * the header. CRC16 passes and records how many bytes it was asked to check:
 * that is index, the number of bytes the parser wrote into protocol_packet.
 */

#include "test.h"
#include "board_lib.h"
#include "bsp_referee.h"

/* Byte queue stand-in: a flat array, read front to back. */
static uint8_t feed[1024];
static uint16_t feed_len, feed_pos;

uint16_t queue_get_size(queue_t *queue) {
	(void) queue;
	return feed_len - feed_pos;
}

uint8_t queue_pop_element(queue_t *queue) {
	(void) queue;
	return feed[feed_pos++];
}

static uint32_t crc16_calls, crc16_max_len;

uint32_t verify_CRC8_check_sum(unsigned char *msg, unsigned int len) {
	(void) msg;
	(void) len;
	return 1;
}

uint32_t verify_CRC16_check_sum(uint8_t *msg, uint32_t len) {
	(void) msg;
	crc16_calls++;
	if (len > crc16_max_len) {
		crc16_max_len = len;
	}
	return 1;
}

static void clear(void) {
	feed_len = feed_pos = 0;
	crc16_calls = crc16_max_len = 0;
	ref_parser_reset();
}

/* Queue one frame: header, cmd_id, data_len bytes of 0x00, CRC16. Nothing in
 * it is 0xA5 past the SOF, so a rejected frame can't resync inside itself. */
static void push_frame(uint16_t data_len, uint16_t cmd_id) {
	feed[feed_len++] = 0xA5;
	feed[feed_len++] = data_len & 0xFF;
	feed[feed_len++] = data_len >> 8;
	feed[feed_len++] = 0;	// seq
	feed[feed_len++] = 0;	// CRC8 (stand-in passes)
	feed[feed_len++] = cmd_id & 0xFF;
	feed[feed_len++] = cmd_id >> 8;
	for (uint16_t i = 0; i < data_len; i++) {
		feed[feed_len++] = 0;
	}
	feed[feed_len++] = 0;	// CRC16 (stand-in passes)
	feed[feed_len++] = 0;
}

/* Run the parser over everything queued; returns how many frames it decoded,
 * and the last one in *last. */
static int parse_all(ref_msg_t *last) {
	static queue_t unused;
	int frames = 0;
	while (queue_get_size(&unused) > 0) {
		ref_msg_t msg;
		if (ref_process_data(&unused, &msg) == PROCESS_SUCCESS) {
			*last = msg;
			frames++;
		}
	}
	return frames;
}

static void test_limit_is_119(void) {
	CHECK(REF_DATA_MAX_LEN == 119);
	CHECK(REF_HEADER_CRC_CMDID_LEN + REF_DATA_MAX_LEN + REF_CRC16_LEN == REF_PROTOCOL_FRAME_MAX_SIZE);
}

static void test_119_fills_the_buffer_exactly(void) {
	ref_msg_t msg = { 0 };
	clear();
	push_frame(119, REF_ROBOT_COMMS_CMD_ID);
	CHECK(parse_all(&msg) == 1);
	CHECK(crc16_max_len == REF_PROTOCOL_FRAME_MAX_SIZE);
	CHECK(msg.data_length == 119);	// 0x0301 isn't decoded, so cmd_id is 0xFFFF
}

/* 0x0301 at its largest: 6 B data header + 112 B content (Protocol V1.9.0). */
static void test_largest_legal_frame(void) {
	ref_msg_t msg = { 0 };
	clear();
	push_frame(6 + 112, REF_ROBOT_COMMS_CMD_ID);
	CHECK(parse_all(&msg) == 1);
	CHECK(crc16_max_len == 127);
	CHECK(msg.data_length == 118);
}

/* The old limit accepted 120: CRC16 would then check 129 bytes, the last one
 * written past the end of protocol_packet. */
static void test_120_is_rejected(void) {
	ref_msg_t msg = { 0 };
	clear();
	push_frame(120, REF_ROBOT_COMMS_CMD_ID);
	CHECK(parse_all(&msg) == 0);
	CHECK(crc16_calls == 0);
	CHECK(crc16_max_len <= REF_PROTOCOL_FRAME_MAX_SIZE);
}

static void test_huge_length_is_rejected(void) {
	ref_msg_t msg = { 0 };
	clear();
	push_frame(300, REF_ROBOT_COMMS_CMD_ID);
	CHECK(parse_all(&msg) == 0);
	CHECK(crc16_calls == 0);
}

/* After a rejected header the parser hunts for the next SOF and decodes the
 * frame behind it. */
static void test_resyncs_after_rejected_frame(void) {
	ref_msg_t msg = { 0 };
	clear();
	push_frame(120, REF_ROBOT_COMMS_CMD_ID);
	push_frame(sizeof(ref_game_robot_data_t), REF_ROBOT_DATA_CMD_ID);
	CHECK(parse_all(&msg) == 1);
	CHECK(msg.cmd_id == REF_ROBOT_DATA_CMD_ID);
	CHECK(crc16_max_len == REF_HEADER_CRC_CMDID_LEN + sizeof(ref_game_robot_data_t) + REF_CRC16_LEN);
}

int main(void) {
	test_limit_is_119();
	test_119_fills_the_buffer_exactly();
	test_largest_legal_frame();
	test_120_is_rejected();
	test_huge_length_is_rejected();
	test_resyncs_after_rejected_frame();
	return TEST_RESULT();
}
