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

// a winch with a VESC of its own. It moves only when all values are there
typedef struct {
    float steps;                // tachometer steps for 1 m of line. Negative: a positive speed pulls the line in
    float amps;                 // limit of the motor current when it moves
    float hold;                 // motor current that holds the line
    float speed;                // m/s, the largest speed
    float length;               // m, the most line that goes out
    uint8_t id;                 // CAN ID, 0 = no winch
} ap_winch_setup;

// values from parameters, and the state of the vehicle
typedef struct {
    float power;                // W, the packs must be able to give this. 0 = no limit
    float full;                 // W, full throttle. In flight a pack goes only when the others can give this. 0 = no limit
    float v_bus;                // V, the bus from a sensor of the autopilot. Negative = no value
    float v_min;                // V, a lower bus is dead. 0 = voltages do not count
    uint8_t packs;              // packs that must carry the bus before arming
    uint8_t slots;              // battery slots for single packs
    bool armed;
    bool ground;                // proof that the vehicle stands on the ground. It counts at the time of arming
    bool measured;              // v_bus must have a value before arming
    ap_winch_setup winch;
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
    bool ready;                 // the cells have 40 C or less
    bool hot;                   // heat reduces the continuous power, or the pack has no cell data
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
    int16_t temp_cc[8];         // 0.01 C. The first three are at the cells, the fourth is on the board
} ap_vesc_pack;

// sum over the packs that carry the bus
typedef struct {
    uint8_t sharing;            // number of these packs
    float v_bus;                // 0 = the packs send no voltage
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
    AP_VESC_RELEASE_FAILED,     // n is the number of the next try, 0 = none
    AP_VESC_LOW_POWER,          // value is the power in W
    AP_VESC_SUPPLY,             // n is the ap_vesc_supply_state, value the voltage in 0.1 V, 0 = not known
    AP_VESC_MOTOR_FOUND,        // n is the motor, from 0. The winch comes after the last motor
    AP_VESC_MOTOR_SILENT,
    AP_VESC_MOTOR_FAULT,        // value is the fault code
    AP_VESC_MOTOR_FAULT_GONE,
    AP_VESC_WINCH_THERE,        // the line has the length of the command
    AP_VESC_WINCH_STALLED,
    AP_VESC_WINCH_FULL,         // the hook is at the reel
    AP_VESC_WINCH_PACK,         // id is the pack that came into the bay
    AP_VESC_WINCH_STOPPED,      // the controller or the main loop was silent
    AP_VESC_MOTOR_STOPPED,      // it has no current, or it is blocked. value is 1 when its controller is silent
    AP_VESC_PWM_ONLY,           // all motor controllers are silent, but the bus has power
    AP_VESC_PACK_WARM,          // it came in the air and is not ready. value is the warmest cell in 0.1 C, 0 = no cell data
    AP_VESC_PACK_HOT,           // heat reduces its power, but not the one of all packs. value is the warmest cell in 0.1 C
    AP_VESC_ALL_HOT,            // heat reduces the power of all packs. n is 1 when a pickup is under way, value as above
    AP_VESC_MOTOR_PWM,          // the controller is silent, but the motor takes its power: it obeys the PWM
    AP_VESC_NO_PICKUP,          // the pack of the last release is in its bay. id is 0 when no release started
    AP_VESC_WINCH_OUT,          // the released pack is gone, and the line goes out now
};

typedef struct {
    uint8_t what;
    uint8_t id;
    uint8_t n;
    uint16_t value;
} ap_vesc_event;

/*
  state of the bus of an armed vehicle. When no pack sends, the voltage of the
  motor controllers or of the autopilot decides. A cut CAN cable is not a dead
  bus: the motors take the throttle from the PWM
 */
enum ap_vesc_supply_state {
    AP_VESC_SUPPLY_NONE,        // not armed, or never a pack
    AP_VESC_SUPPLY_GOOD,
    AP_VESC_SUPPLY_PACKS_SILENT, // the motor controllers have power
    AP_VESC_SUPPLY_CUT,         // nobody sends, but the bus has a voltage
    AP_VESC_SUPPLY_DEAD,
    AP_VESC_SUPPLY_BLIND,       // nobody sends and the voltage is not known. It counts as dead
};

// the bay of the last release
enum ap_vesc_bay {
    AP_VESC_BAY_FREE,           // no release, or the pack is gone
    AP_VESC_BAY_WAITS,          // the release is not complete
    AP_VESC_BAY_STUCK,          // the pack did not go. Until it is gone, a new release starts or the vehicle is disarmed
};

typedef struct {
    uint8_t state;
    bool dead;                  // no thrust. For failsafes, late
    bool dead_now;              // no thrust. At once
    uint8_t stopped;            // the motor that stopped, from 0. 255 = none. Until the vehicle is disarmed
    uint8_t bay;                // ap_vesc_bay
} ap_vesc_supply;

// reason for a failsafe
enum ap_vesc_alarm {
    AP_VESC_NO_ALARM,
    AP_VESC_ALARM_HOT,          // all packs are hot
    AP_VESC_ALARM_LOW_POWER,
    AP_VESC_ALARM_PACK_LOST,
    AP_VESC_ALARM_PACK_FAULT,
    AP_VESC_ALARM_SILENT,       // no pack sends, but the bus has power
    AP_VESC_ALARM_NO_POWER,
};

enum ap_vesc_answer {
    AP_VESC_RELEASE_STARTED,
    AP_VESC_RELEASE_UNKNOWN,    // no such pack
    AP_VESC_RELEASE_LAST_PACK,  // no other pack carries the bus
    AP_VESC_RELEASE_TOO_WEAK,   // the others can not give the current of now, or `full`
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
    AP_VESC_REFUSE_WINCH_SILENT, // status 1 or 5 does not come
    AP_VESC_REFUSE_NO_VOLTAGE,  // the packs send no voltage
    AP_VESC_REFUSE_BUS_VOLTAGE, // v_bus is missing or wrong, value in 0.1 V
    AP_VESC_REFUSE_PACK_WARM,   // id is not ready, value is its warmest cell in 0.1 C, 0 = no cell data
};

typedef struct {
    uint8_t refusal;
    uint8_t id;
    uint8_t n;
    uint16_t value;
} ap_vesc_check;

enum ap_winch_state {
    AP_WINCH_OFF,               // no commands go out
    AP_WINCH_HOLD,
    AP_WINCH_OUT,
    AP_WINCH_IN,
    AP_WINCH_FREE,              // the motor has no current
};

typedef struct {
    uint8_t state;
    bool healthy;               // status 1 and 5 come
    bool full;                  // the hook is at the reel
    bool empty;                 // proof that nothing hangs on the line: it was not used, or its pack is in the bay and carries the bus
    float length;               // m of line that are out, without the line that slipped through the clutch
    float target;               // m, end of the movement
    float speed;                // m/s, positive = out
    float current;              // A in the motor
    float current_in;           // A from the battery
    float v_in;
    float temp_motor;
} ap_winch;

enum ap_winch_answer {
    AP_WINCH_STARTED,
    AP_WINCH_NONE,              // the vehicle has no winch
    AP_WINCH_NOT_SET,           // a value in ap_winch_setup is missing
    AP_WINCH_SILENT,
    AP_WINCH_WRONG,             // not a number, or not an action of this winch
    AP_WINCH_TOO_LONG,
    AP_WINCH_WAITS,             // the line goes out when the released pack is gone
    AP_WINCH_NO_BAY,            // the pack of the last release is still in its bay
};

// ids: CAN ID of motor 1, 2, ... and then of the winch
bool ap_vesc_init(ap_vesc *v, const uint8_t *ids, uint8_t count);
// true when the frame gave new values
bool ap_vesc_receive(ap_vesc *v, uint32_t eid, const uint8_t *data, uint8_t len, uint32_t now_ms);
// after ap_vesc_receive() took a status 1 (command 9): finds the stop of one of two motors
void ap_vesc_watch_stop(ap_vesc *v, const ap_motors *m, uint8_t id, uint32_t now_ms);
// questions and release frames, for the thread that sends. False: nothing to send
bool ap_vesc_next_frame(ap_vesc *v, uint32_t now_ms, ap_vesc_frame *out);
// at about 10Hz. Then take all events and the alarm
void ap_vesc_tick(ap_vesc *v, const ap_vesc_limits *limits, uint32_t now_ms);
bool ap_vesc_next_event(ap_vesc *v, ap_vesc_event *out);
uint8_t ap_vesc_take_alarm(ap_vesc *v);
bool ap_vesc_get_supply(ap_vesc *v, ap_vesc_supply *out);
// n is from 0. False when the motor never sent anything
bool ap_vesc_get_motor(ap_vesc *v, uint8_t n, uint32_t now_ms, ap_vesc_motor *out);
// false when no pack is in the slot
bool ap_vesc_get_pack(ap_vesc *v, uint8_t slot, uint32_t now_ms, ap_vesc_pack *out);
bool ap_vesc_get_total(ap_vesc *v, uint32_t now_ms, ap_vesc_total *out);
// id 0 is the pack with the lowest charge. Writes the ID of the pack
uint8_t ap_vesc_release(ap_vesc *v, uint8_t *id, uint32_t now_ms);
// the mission needs a free bay, and the release was refused
void ap_vesc_release_refused(ap_vesc *v);
bool ap_vesc_may_arm(ap_vesc *v, const ap_vesc_limits *limits, uint32_t now_ms, ap_vesc_check *out);
// action: WINCH_ACTIONS of MAVLink. length in m, rate in m/s, positive = more line, rate 0 = the largest speed
uint8_t ap_winch_command(ap_vesc *v, uint8_t action, float length, float rate, uint32_t now_ms);
// false when the winch never sent anything
bool ap_winch_get(ap_vesc *v, uint32_t now_ms, ap_winch *out);

// check it one time at the start. false: this header and the library are from different versions
bool ap_vesc_abi_check(uint32_t vesc, uint32_t motors, uint32_t frame, uint32_t motor, uint32_t pack,
                       uint32_t total, uint32_t limits, uint32_t event, uint32_t check, uint32_t winch,
                       uint32_t supply);
static inline bool ap_vesc_abi_ok(void)
{
    return ap_vesc_abi_check(sizeof(ap_vesc), sizeof(ap_motors), sizeof(ap_vesc_frame), sizeof(ap_vesc_motor),
                             sizeof(ap_vesc_pack), sizeof(ap_vesc_total), sizeof(ap_vesc_limits),
                             sizeof(ap_vesc_event), sizeof(ap_vesc_check), sizeof(ap_winch),
                             sizeof(ap_vesc_supply));
}

#ifdef __cplusplus
}
#endif
