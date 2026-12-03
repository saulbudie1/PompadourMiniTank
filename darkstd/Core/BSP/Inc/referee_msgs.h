/*
 * referee_msgs.h
 *
 *  Created on: Feb 21, 2023
 *      Author: cwx
 */

#ifndef BSP_INC_REFEREE_MSGS_H_
#define BSP_INC_REFEREE_MSGS_H_


#define REFEREE_DATA_SIZE (9 + INTERACTION_DATA_LEN)

/* Popped at the end of this file. Unpopped, it packed every struct declared
 * after this header in a file that includes it (board_lib.h does), but not in
 * files that don't, so one type got two layouts (spin_cmd_t was 8 B in
 * control_remote.c, 12 B in spin_logic.c). */
#pragma pack(push, 1)

typedef enum
{
    RED_HERO        = 1,
    RED_ENGINEER    = 2,
    RED_STANDARD_1  = 3,
    RED_STANDARD_2  = 4,
    RED_STANDARD_3  = 5,
    RED_AERIAL      = 6,
    RED_SENTRY      = 7,
    BLUE_HERO       = 11,
    BLUE_ENGINEER   = 12,
    BLUE_STANDARD_1 = 13,
    BLUE_STANDARD_2 = 14,
    BLUE_STANDARD_3 = 15,
    BLUE_AERIAL     = 16,
    BLUE_SENTRY     = 17,
} robot_id_t;

typedef enum
{
    PROGRESS_UNSTART        = 0,
    PROGRESS_PREPARE        = 1,
    PROGRESS_SELFCHECK      = 2,
    PROGRESS_5sCOUNTDOWN    = 3,
    PROGRESS_BATTLE         = 4,
    PROGRESS_CALCULATING    = 5,
} game_progress_t;

#define REF_GAME_STATE_CMD_ID 0x0001
typedef struct __packed//0001
{
    uint8_t game_type : 4;
    uint8_t game_progress : 4;
    uint16_t stage_remain_time;
    uint64_t SyncTimeStamp;
} ref_game_state_t;


typedef enum
{
	NONE_WIN		= 0,
	RED_WIN			= 1,
	BLUE_WIN		= 2,
} ref_game_winner_t;


#define REF_GAME_RESULT_ID 0x0002
typedef struct __packed //0002
{
    uint8_t winner;
} ref_game_result_t;


#define REF_ROBOT_HP_CMD_ID 0x0003
/* game_robot_HP_t, 32 bytes (Referee System Serial Port Protocol V1.9.0,
 * Table 2-4): the red team's block first, then the blue team's. Absolute
 * colours, not ally/enemy: pick the block by your own robot_id. */
typedef struct __packed          // one team, 16 bytes
{
	uint16_t hero_HP, engineer_HP, standard_3_HP, standard_4_HP;
	uint16_t reserved;
	uint16_t sentry_HP, outpost_HP, base_HP;
} ref_team_hp_t;

typedef struct __packed          // 0x0003, 32 bytes: red first, then blue
{
	ref_team_hp_t red;
	ref_team_hp_t blue;
} ref_game_robot_HP_t;

#define REF_GAME_EVENT_CMD_ID 0x0101
typedef struct __packed //0101
{
    uint32_t event_type;
} ref_game_event_data_t;


#define REF_FOUL_CMD_ID 0x0104
typedef struct __packed //0x0104
{
    uint8_t level;
    uint8_t foul_robot_id;
    uint8_t count;
} ref_referee_warning_t;


#define REF_DART_COOLDOWN_CMD_ID 0x0105
typedef struct __packed //0x0105
{
	uint8_t dart_remaining_time;
	uint16_t dart_info;
} ref_dart_cooldown_t;


#define REF_ROBOT_DATA_CMD_ID 0x0201
typedef struct __packed //0x0201
{
	uint8_t robot_id;
	uint8_t robot_level;
	uint16_t current_HP;
	uint16_t maximum_HP;
	uint16_t shooter_barrel_cooling_value;
	uint16_t shooter_barrel_heat_limit;
	uint16_t chassis_power_limit;
	uint8_t power_management_gimbal_output : 1;
	uint8_t power_management_chassis_output : 1;
	uint8_t power_management_shooter_output : 1;
} ref_game_robot_data_t;

#define REF_ROBOT_POWER_DATA_CMD_ID 0x0202
/* power_heat_data_t, 16 bytes (Referee System Serial Port Protocol V1.9.0,
 * Table 2-9). The first three fields are RESERVED: the referee no longer
 * reports chassis voltage, current or power here, so only buffer_energy and
 * the barrel heats are real data.
 */
typedef struct __packed //0x0202
{
	uint16_t reserved_1;					// offset 0  (was chassis_voltage)
	uint16_t reserved_2;					// offset 2  (was chassis_current)
	float reserved_3;						// offset 4  (was chassis_power)
	uint16_t buffer_energy;					// offset 8, unit J
	uint16_t shooter_17mm_1_barrel_heat;	// offset 10
	uint16_t shooter_17mm_2_barrel_heat;	// offset 12
	uint16_t shooter_42mm_barrel_heat;		// offset 14
} ref_robot_power_data_t;


#define REF_ROBOT_POS_DATA_CMD_ID 0x0203
typedef struct __packed //0x0203
{
	float x;
	float y;
	float angle;
} ref_game_robot_pos_t;


#define REF_ROBOT_BUFF_DATA_CMD_ID 0x0204
/* buff_t, 7 bytes (Protocol V1.9.0, Table 2-11). cooling_buff is one byte;
 * as a uint16_t the struct was 8 and every 7-byte frame was dropped. */
typedef struct __packed //0x0204
{
	uint8_t recovery_buff;
	uint8_t cooling_buff;
	uint8_t defence_buff;
	uint8_t vulnerability_buff;
	uint16_t attack_buff;
	uint8_t remaining_energy;
} ref_buff_data_t;

#define REF_ROBOT_DMG_DATA_CMD_ID 0x0206
typedef struct __packed //0x0206
{
    uint8_t armor_type : 4;
    uint8_t dmg_type : 4;
} ref_robot_dmg_t;


#define REF_ROBOT_SHOOT_DATA_CMD_ID 0x0207
/* shoot_data_t, 7 bytes (Protocol V1.9.0, Table 2-13). Byte 0 is the
 * projectile type and byte 1 the launching mechanism; the old names had
 * those two swapped. */
typedef struct __packed //0x0207
{
	uint8_t bullet_type;				// byte 0: 1 = 17 mm, 2 = 42 mm
	uint8_t launching_mechanism_id;		// byte 1 (was shooter_id)
	uint8_t bullet_freq;				// byte 2, Hz
	float bullet_speed;					// bytes 3-6, m/s
} ref_shoot_data_t;


#define REF_ROBOT_MAGAZINE_DATA_CMD_ID 0x0208
typedef struct __packed //0x0208
{
    uint16_t magazine_17mm;
    uint16_t magazine_42mm;
    uint16_t game_coins;
    uint16_t projectile_allowance_fortress;
} ref_magazine_data_t;

#define REF_RFID_BASE_ZONE 			(1)
#define REF_RFID_ELEVATED_ZONE 		(1<<1)
#define REF_RFID_POWER_RUNE_ZONE 	(1<<2)
#define REF_RFID_LAUNCH_RAMP_ZONE 	(1<<3)
#define REF_RFID_OUTPOST_ZONE 		(1<<4)
#define REF_RFID_REGEN_ZONE			(1<<6)
#define REF_RFID_ENGI_REGEN			(1<<7)

#define REF_ROBOT_RFID_BUFF_DATA_CMD_ID 0x0209
typedef struct __packed //0x209
{
	uint32_t rfid_status;
	uint8_t rfid_status_2;
} ref_rfid_status_t;


#define REF_DART_STATUS_CMD_ID 0x020A
typedef struct __packed //0x20A
{
	uint8_t dart_launch_opening_status;
	 uint8_t reserved;
	 uint16_t target_change_time;
	 uint16_t latest_launch_cmd_time;
} ref_dart_cmd_t;


#define REF_ROBOT_COMMS_CMD_ID 0x0301
typedef struct __packed//0x0301
{
	uint16_t cmd_ID;
    uint16_t send_ID;
    uint16_t receiver_ID;
} ref_inter_robot_data_t;

typedef struct __packed//0x0301
{
	uint16_t cmd_ID;
    uint16_t send_ID;
    uint16_t receiver_ID;
    uint8_t graphic_operation;
    uint8_t graphic_layer;
} ref_delete_graphic_t;


#define REF_CUSTOM_DATA_CMD_ID 0x0302
typedef struct __packed
{
    float data1;
    float data2;
    float data3;
    uint8_t data4;
} ref_custom_data_t;

//find the cmd id
typedef struct __packed
{
    uint8_t data[64];
} ref_up_stream_data_t;

typedef struct __packed
{
    uint8_t data[32];
} ref_download_stream_data_t;


typedef struct __packed
{
	uint8_t operation_type;
	uint8_t layer;
} ext_client_custom_graphic_delete_t;

typedef struct __packed
{
uint8_t graphic_name[3];
uint32_t operation_type:3;
uint32_t graphic_type:3;
uint32_t layer:4;
uint32_t color:4;
uint32_t details_a:9;
uint32_t details_b:9;
uint32_t width:10;
uint32_t start_x:11;
uint32_t start_y:11;
uint32_t details_c:10;
uint32_t details_d:11;
uint32_t details_e:11;
} graphic_data_struct_t;

typedef __PACKED_STRUCT
{
graphic_data_struct_t grapic_data_struct;
} ext_client_custom_graphic_single_t;


typedef union
{
	ref_game_state_t game_state;
	ref_game_result_t game_result;
	ref_game_robot_HP_t robot_hp;
	ref_game_event_data_t game_event;
	ref_referee_warning_t referee_warning;
	ref_dart_cooldown_t dart_cooldown;
	ref_game_robot_data_t robot_state;
	ref_robot_power_data_t power_data;
	ref_game_robot_pos_t robot_pos;
	ref_buff_data_t robot_buff;
	ref_robot_dmg_t damage_data;
	ref_shoot_data_t shooting_data;
	ref_magazine_data_t magazine_data;
	ref_rfid_status_t rfid_buff;
	ref_dart_cmd_t dart_cmd;
	ref_inter_robot_data_t robot_comms;
	ref_custom_data_t custom_data;
	ref_up_stream_data_t upstream_data;
	ref_download_stream_data_t download_data;
} ref_data_u;

#define REF_HEADER_SIZE 5
typedef struct __packed
{
	uint8_t start_frame;
	uint16_t data_length;
	uint8_t seq;
	uint8_t crc;
	uint16_t cmd_id;
} ref_frame_header_t;

typedef struct __packed
{
	uint16_t cmd_id;
	ref_data_u data;
} ref_queue_t;


typedef struct __packed
{
	ref_frame_header_t start_header;
	ref_data_u data;
	uint16_t end_crc;
} ref_data_t;

typedef struct __packed
{
	uint16_t cmd_id;
	uint16_t data_length;  /* actual payload length, for 2026 vs legacy HP format */
	ref_data_u data;
} ref_msg_t;

/* Payload sizes from Protocol V1.9.0. bsp_referee.c only copies a frame when
 * data_length >= sizeof(struct), so a struct one byte too big drops that
 * command for good (0x0204 did); one too small loses the tail (0x0003 did). */
_Static_assert(sizeof(ref_game_robot_HP_t) == 32, "0x0003 is 32 bytes (Table 2-4)");
_Static_assert(sizeof(ref_buff_data_t) == 7, "0x0204 is 7 bytes (Table 2-11)");
_Static_assert(sizeof(ref_shoot_data_t) == 7, "0x0207 is 7 bytes (Table 2-13)");
_Static_assert(sizeof(ref_robot_power_data_t) == 16, "0x0202 is 16 bytes (Table 2-9)");

#pragma pack(pop)

#endif /* BSP_INC_REFEREE_MSGS_H_ */
