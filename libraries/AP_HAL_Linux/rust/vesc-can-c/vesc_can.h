/* C interface of the Rust crate vesc-can: VESC motor frames and battery pack frames.
 * No heap, no waits, no pointer is kept. A null pointer gives false. One object is for one thread at a time. */
#ifndef VESC_CAN_H
#define VESC_CAN_H
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Private content. Set it to zero, then call vesc_bus_init(). */
typedef struct { uint64_t words[640]; } vesc_bus;

typedef struct { uint32_t eid; uint8_t len; uint8_t data[8]; } vesc_frame; /* extended ID = command << 8 | ID */

/* age_*: milliseconds since the last frame of that kind, UINT32_MAX when there was none */
typedef struct {
	uint8_t id;
	uint32_t age_status, age_status4, age_status5;
	int32_t erpm, tacho;
	float current, duty, temp_fet, temp_motor, current_in, v_in;
} vesc_motor;

typedef struct {
	uint8_t id, state; /* state: enum vesc_pack_state */
	bool carries_bus, charging, balancing;
	uint8_t cells, temps;
	int8_t temp_max;
	uint32_t age_voltage, age_current, age_soc, age_share, serial;
	float v_pack, v_bus, i_pack, i_bus, i_max, ah_used, wh_used, soc, soh, cell_min, cell_max;
	uint16_t cell_mv[24];
	int16_t temp_cc[8]; /* 0.01 degrees C */
} vesc_pack;

typedef struct { uint8_t sharing; float v_bus, i_bus, i_max, soc_min, soc_mean, ah_used, wh_used; } vesc_total;

enum vesc_mode { VESC_DUTY = 0, VESC_CURRENT = 1, VESC_BRAKE = 2, VESC_ERPM = 3, VESC_CURRENT_REL = 10 };
enum vesc_pack_state { VESC_PACK_SLEEP, VESC_PACK_CHECK, VESC_PACK_PRECHARGE, VESC_PACK_MATCH, VESC_PACK_SHARING, VESC_PACK_LEAVE, VESC_PACK_RELEASED, VESC_PACK_FAULT };
enum vesc_release { VESC_RELEASE_IDLE, VESC_RELEASE_LEAVING, VESC_RELEASE_OPENING, VESC_RELEASE_DONE, VESC_RELEASE_FAILED, VESC_RELEASE_REFUSED };

bool vesc_bus_init(vesc_bus *b);
bool vesc_bus_receive(vesc_bus *b, uint32_t eid, const uint8_t *data, uint8_t len, uint32_t now_ms);
bool vesc_bus_motor(vesc_bus *b, uint8_t id, uint32_t now_ms, vesc_motor *out);
bool vesc_bus_pack(vesc_bus *b, uint8_t n, uint32_t now_ms, vesc_pack *out); /* n from 0 */
bool vesc_bus_total(vesc_bus *b, uint32_t now_ms, vesc_total *out);

/* Release of a pack: true = send *out now. Refused when no other pack carries the bus. */
bool vesc_bus_release_request(vesc_bus *b, uint8_t id, uint32_t now_ms, vesc_frame *out);
bool vesc_bus_release_poll(vesc_bus *b, uint32_t now_ms, vesc_frame *out); /* call it at 20 Hz or faster */
uint8_t vesc_bus_release_step(vesc_bus *b);

/* Check it one time at start: false means that this header and the library are from different versions. */
bool vesc_abi_check(uint32_t bus, uint32_t frame, uint32_t motor, uint32_t pack, uint32_t total);
static inline bool vesc_abi_ok(void) { return vesc_abi_check(sizeof(vesc_bus), sizeof(vesc_frame), sizeof(vesc_motor), sizeof(vesc_pack), sizeof(vesc_total)); }

bool vesc_motor_command(uint8_t mode, float value, uint8_t id, vesc_frame *out);

#ifdef __cplusplus
}
#endif
#endif
