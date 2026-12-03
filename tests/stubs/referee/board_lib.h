/*
 * Host stand-in for darkstd's board_lib.h, so bsp_referee.c builds on the PC
 * (test_referee_frame.c). No HAL or FreeRTOS: just the types and prototypes
 * bsp_referee.c uses. The queue and CRC functions are defined in the test.
 */

#ifndef BOARD_LIB_H_
#define BOARD_LIB_H_

#include <stdint.h>
#include <string.h>

#define __packed __attribute__((__packed__))
#define __PACKED_STRUCT struct __attribute__((packed, aligned(1)))

#include "bsp_queue.h"
#include "crc8_crc16.h"

#endif
