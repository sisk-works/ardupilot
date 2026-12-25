/*
  C interface of the Rust code for a bus with VESC motor controllers and
  battery packs. The logic is in vesc-core, the frames are in vesc-can.

  The caller gives the memory of each object and calls its init function one
  time before other threads use it. No function waits, uses the heap or keeps
  a pointer. A null pointer gives false or has no effect. The time is
  AP_HAL::millis().
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t eid;               // extended ID: command << 8 | CAN ID
    uint8_t len;
    uint8_t data[8];
} ap_vesc_frame;

/*
  motor commands. The main loop sets them, the CAN thread sends them. The
  object is for all threads, without a lock
 */
typedef struct { uint64_t words[17]; } ap_motors;

// how a throttle becomes a command
enum ap_motors_mode {
    AP_MOTORS_DUTY        = 0,
    AP_MOTORS_CURRENT     = 1,  // part of the scale in A
    AP_MOTORS_ERPM        = 3,  // part of the scale in electrical rpm
    AP_MOTORS_CURRENT_REL = 10, // part of the maximum current in the motor controller
};

enum ap_motors_link {
    AP_MOTORS_NO_IO_PROCESSOR,
    AP_MOTORS_LINK_GOOD,
    AP_MOTORS_BACKUP_ACTIVE,
    AP_MOTORS_LINK_LOST,
};

enum ap_motors_who {
    AP_MOTORS_WE_SEND,
    AP_MOTORS_BACKUP_SENDS,
    AP_MOTORS_WAIT,
};

bool ap_motors_init(ap_motors *m);
void ap_motors_configure(const ap_motors *m, uint8_t mode, float scale, const uint8_t *ids, uint8_t count);
// throttle from -1 to 1. Without this call for 100ms the current is zero
void ap_motors_set(const ap_motors *m, const float *values, uint8_t count, bool armed, uint32_t now_ms);
// each extended frame from another node
void ap_motors_on_frame(const ap_motors *m, uint32_t eid, uint32_t now_ms);
uint8_t ap_motors_sender(const ap_motors *m, uint8_t link, uint32_t now_ms);
bool ap_motors_frame(const ap_motors *m, uint8_t n, uint32_t now_ms, ap_vesc_frame *out);

/*
  the values of the bus. One thread at a time: the caller has the lock
 */
typedef struct { uint64_t words[768]; } ap_vesc;

// values from parameters, and the state of the vehicle
typedef struct {
    float power;                // W, the packs must be able to give this. 0 = no limit
    uint8_t packs;              // packs that must carry the bus before arming
    uint8_t slots;              // battery slots for single packs
    bool armed;
} ap_vesc_limits;

typedef struct {
    uint8_t id;
    uint8_t fault;              // fault code of the VESC firmware
    uint32_t age_status;        // ms, UINT32_MAX = no such frame yet
    uint32_t age_status4;
    uint32_t age_status5;
    int32_t erpm;
    float current;              // A in the motor
    float duty;
    float temp_fet;
    float temp_motor;
    float current_in;           // A from the battery
    float v_in;
} ap_vesc_motor;

enum ap_vesc_pack_state {
    AP_VESC_PACK_SLEEP,
    AP_VESC_PACK_CHECK,
    AP_VESC_PACK_PRECHARGE,
    AP_VESC_PACK_MATCH,
    AP_VESC_PACK_SHARING,       // carries the bus
    AP_VESC_PACK_LEAVE,
    AP_VESC_PACK_RELEASED,
    AP_VESC_PACK_FAULT,
};

typedef struct {
    uint8_t id;                 // CAN ID
    uint8_t state;
    bool carries_bus;
    bool in_dock;               // it sends frames
    bool lost;                  // it went off the bus without a word
    bool charging;
    uint8_t cells;
    int8_t temp_max;
    uint32_t serial;            // the low 24 bits
    uint32_t age_values;        // age of the oldest of voltage, current and charge
    float v_pack;
    float v_bus;
    float i_pack;
    float i_bus;
    float i_max;                // A, the most that it can give now
    float soc;                  // 0 to 1
    float soh;                  // 0 to 1
    uint16_t cell_mv[24];
    int16_t temp_cc[8];
} ap_vesc_pack;

// sum over the packs that carry the bus
typedef struct {
    uint8_t sharing;            // number of these packs
    float v_bus;
    float i_bus;
    float i_max;
    float soc;                  // mean, -1 = not known
} ap_vesc_total;

enum ap_vesc_what {
    AP_VESC_NOTHING,
    AP_VESC_PACK_FOUND,         // n is the slot, 255 = no slot is free
    AP_VESC_PACK_OFF,           // off the bus after it said so
    AP_VESC_PACK_GONE,          // not in its dock
    AP_VESC_PACK_LOST,          // off the bus without a word
    AP_VESC_PACK_FAULT_FOUND,
    AP_VESC_RELEASED,
    AP_VESC_RELEASE_FAILED,
    AP_VESC_LOW_POWER,          // value is the power in W
    AP_VESC_NO_PACK,
    AP_VESC_MOTOR_FOUND,        // n is the motor, from 0
    AP_VESC_MOTOR_SILENT,
    AP_VESC_MOTOR_FAULT,        // value is the fault code
    AP_VESC_MOTOR_FAULT_GONE,
};

typedef struct {
    uint8_t what;
    uint8_t id;
    uint8_t n;
    uint16_t value;
} ap_vesc_event;

// reason for a failsafe
enum ap_vesc_alarm {
    AP_VESC_NO_ALARM,
    AP_VESC_ALARM_LOW_POWER,
    AP_VESC_ALARM_PACK_LOST,
    AP_VESC_ALARM_PACK_FAULT,
    AP_VESC_ALARM_NO_PACK,
};

enum ap_vesc_answer {
    AP_VESC_RELEASE_STARTED,
    AP_VESC_RELEASE_UNKNOWN,    // no such pack
    AP_VESC_RELEASE_LAST_PACK,  // no other pack carries the bus
    AP_VESC_RELEASE_TOO_WEAK,   // the others can not give the current of now
    AP_VESC_RELEASE_BUSY,       // another release is not complete
};

enum ap_vesc_refusal {
    AP_VESC_MAY_ARM,
    AP_VESC_RELEASE_ACTIVE,     // id is the pack
    AP_VESC_REFUSE_MOTOR_SILENT,
    AP_VESC_REFUSE_MOTOR_FAULT, // value is the fault code
    AP_VESC_REFUSE_PACK_FAULT,
    AP_VESC_REFUSE_FEW_PACKS,   // n packs carry the bus, value are necessary
    AP_VESC_REFUSE_LOW_POWER,   // value is the power in W
};

typedef struct {
    uint8_t refusal;
    uint8_t id;
    uint8_t n;
    uint16_t value;
} ap_vesc_check;

// ids: CAN ID of motor 1, 2, ...
bool ap_vesc_init(ap_vesc *v, const uint8_t *ids, uint8_t count);
// true when the frame gave new values
bool ap_vesc_receive(ap_vesc *v, uint32_t eid, const uint8_t *data, uint8_t len, uint32_t now_ms);
// questions and release frames, for the thread that sends. False: nothing to send
bool ap_vesc_next_frame(ap_vesc *v, uint32_t now_ms, ap_vesc_frame *out);
// at about 10Hz. Then take all events and the alarm
void ap_vesc_tick(ap_vesc *v, const ap_vesc_limits *limits, uint32_t now_ms);
bool ap_vesc_next_event(ap_vesc *v, ap_vesc_event *out);
uint8_t ap_vesc_take_alarm(ap_vesc *v);
// n is from 0. False when the motor never sent anything
bool ap_vesc_get_motor(ap_vesc *v, uint8_t n, uint32_t now_ms, ap_vesc_motor *out);
// false when no pack is in the slot
bool ap_vesc_get_pack(ap_vesc *v, uint8_t slot, uint32_t now_ms, ap_vesc_pack *out);
bool ap_vesc_get_total(ap_vesc *v, uint32_t now_ms, ap_vesc_total *out);
// id 0 is the pack with the lowest charge. Writes the ID of the pack
uint8_t ap_vesc_release(ap_vesc *v, uint8_t *id, uint32_t now_ms);
bool ap_vesc_may_arm(ap_vesc *v, const ap_vesc_limits *limits, uint32_t now_ms, ap_vesc_check *out);

// check it one time at the start. false: this header and the library are from different versions
bool ap_vesc_abi_check(uint32_t vesc, uint32_t motors, uint32_t frame, uint32_t motor, uint32_t pack,
                       uint32_t total, uint32_t limits, uint32_t event, uint32_t check);
static inline bool ap_vesc_abi_ok(void)
{
    return ap_vesc_abi_check(sizeof(ap_vesc), sizeof(ap_motors), sizeof(ap_vesc_frame), sizeof(ap_vesc_motor),
                             sizeof(ap_vesc_pack), sizeof(ap_vesc_total), sizeof(ap_vesc_limits),
                             sizeof(ap_vesc_event), sizeof(ap_vesc_check));
}

#ifdef __cplusplus
}
#endif
