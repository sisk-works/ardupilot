/*
  C interface of the Rust code for the VESC bus: frames, limits and wrong
  input. The Rust crates have their own tests, run "cargo test" in
  libraries/AP_Rust
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_VESCCAN/AP_VESCCAN_config.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if AP_VESC_RUST_ENABLED

#include <AP_Rust/vesc-core-c/ap_vesc.h>
#include <random>
#include <vector>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && HAVE_FEENABLEEXCEPT
// SITL stops at these errors, so the Rust code must not have one
#include <fenv.h>
static const int old_traps = feenableexcept(FE_OVERFLOW | FE_DIVBYZERO | FE_INVALID);
#endif

typedef std::vector<uint8_t> bytes;

static bytes payload(const ap_vesc_frame &f)
{
    return bytes(f.data, f.data + f.len);
}

static bool receive(ap_vesc &v, uint32_t eid, const bytes &data, uint32_t now_ms)
{
    return ap_vesc_receive(&v, eid, data.data(), data.size(), now_ms);
}

TEST(VESC, header_and_library_have_the_same_version)
{
    EXPECT_TRUE(ap_vesc_abi_ok());
}

TEST(VESC, null_and_zero_objects_do_nothing)
{
    // memory without init
    static ap_vesc v;
    static ap_motors m;
    ap_vesc_frame f;
    ap_vesc_total t;
    ap_vesc_check c;
    ap_vesc_limits l {};
    uint8_t id = 100;
    EXPECT_FALSE(ap_vesc_init(nullptr, nullptr, 0));
    EXPECT_FALSE(ap_motors_frame(&m, 0, 0, &f));
    EXPECT_EQ(ap_motors_sender(&m, AP_MOTORS_NO_IO_PROCESSOR, 0), AP_MOTORS_WAIT);
    EXPECT_FALSE(ap_vesc_next_frame(&v, 0, &f));
    EXPECT_FALSE(ap_vesc_get_total(&v, 0, &t));
    EXPECT_FALSE(ap_vesc_may_arm(&v, &l, 0, &c));
    EXPECT_EQ(ap_vesc_release(&v, &id, 0), AP_VESC_RELEASE_UNKNOWN);
    ap_vesc_supply s;
    EXPECT_FALSE(ap_vesc_get_supply(&v, &s));
    ap_vesc_watch_stop(&v, &m, 1, 0);
    ap_vesc_tick(&v, &l, 0);

    ASSERT_TRUE(ap_vesc_init(&v, nullptr, 5));
    ap_vesc_watch_stop(&v, nullptr, 1, 0);
    EXPECT_FALSE(ap_vesc_get_supply(&v, nullptr));
    EXPECT_FALSE(ap_vesc_receive(&v, 0x901, nullptr, 8, 0));
    EXPECT_FALSE(ap_vesc_get_total(&v, 0, nullptr));
    EXPECT_FALSE(ap_vesc_may_arm(&v, nullptr, 0, &c));
    EXPECT_FALSE(ap_vesc_may_arm(&v, &l, 0, nullptr));
    EXPECT_EQ(ap_vesc_release(&v, nullptr, 0), AP_VESC_RELEASE_UNKNOWN);
    ap_vesc_tick(&v, nullptr, 0);
    // a vehicle without motors and packs on the bus may arm
    EXPECT_TRUE(ap_vesc_may_arm(&v, &l, 0, &c));
}

TEST(VESC, motor_commands_have_the_vesc_format)
{
    // buffer_append_int32() with the scales of comm_can_set_*() in the VESC firmware
    const struct { uint8_t mode; float scale; float value; uint32_t eid; bytes data; } cases[] {
        { AP_MOTORS_DUTY, 0, 0.5f, 0x007, {0x00, 0x00, 0xC3, 0x50} },           // 50000
        { AP_MOTORS_DUTY, 0, 7, 0x007, {0x00, 0x01, 0x86, 0xA0} },
        { AP_MOTORS_DUTY, 0, nanf(""), 0x107, {0, 0, 0, 0} },
        { AP_MOTORS_CURRENT, 25, -0.5f, 0x107, {0xFF, 0xFF, 0xCF, 0x2C} },      // -12500
        { AP_MOTORS_ERPM, 62000, 0.5f, 0x307, {0x00, 0x00, 0x79, 0x18} },       // 31000
        { AP_MOTORS_CURRENT_REL, 0, 1, 0xA07, {0x00, 0x01, 0x86, 0xA0} },       // 100000
    };
    const uint8_t id = 7;
    for (const auto &c : cases) {
        ap_motors m;
        ap_vesc_frame f;
        ASSERT_TRUE(ap_motors_init(&m));
        ap_motors_configure(&m, c.mode, c.scale, &id, 1);
        ap_motors_set(&m, &c.value, 1, true, 1000);
        ASSERT_TRUE(ap_motors_frame(&m, 0, 1010, &f));
        EXPECT_EQ(f.eid, c.eid);
        EXPECT_EQ(payload(f), c.data);
        EXPECT_FALSE(ap_motors_frame(&m, 1, 1010, &f));
    }
}

TEST(VESC, motor_commands_stop_in_time)
{
    static ap_motors m;
    ASSERT_TRUE(ap_motors_init(&m));
    const uint8_t ids[2] { 7, 9 };
    ap_motors_configure(&m, AP_MOTORS_CURRENT, 80, ids, 2);
    const float values[2] { 0.5, 1 };
    ap_motors_set(&m, values, 2, true, 1000);
    ap_vesc_frame f;
    ASSERT_TRUE(ap_motors_frame(&m, 0, 1099, &f));
    EXPECT_EQ(payload(f), bytes({ 0x00, 0x00, 0x9C, 0x40 }));   // 40 A
    // the main loop stopped
    ASSERT_TRUE(ap_motors_frame(&m, 0, 1100, &f));
    EXPECT_EQ(payload(f), bytes(4));
    // disarmed
    ap_motors_set(&m, values, 2, false, 1200);
    ASSERT_TRUE(ap_motors_frame(&m, 1, 1201, &f));
    EXPECT_EQ(f.eid, 0x109U);
    EXPECT_EQ(payload(f), bytes(4));

    // only one sender
    EXPECT_EQ(ap_motors_sender(&m, AP_MOTORS_LINK_GOOD, 2000), AP_MOTORS_WE_SEND);
    EXPECT_EQ(ap_motors_sender(&m, AP_MOTORS_BACKUP_ACTIVE, 2001), AP_MOTORS_BACKUP_SENDS);
    EXPECT_EQ(ap_motors_sender(&m, AP_MOTORS_LINK_LOST, 2002), AP_MOTORS_WAIT);
    ap_motors_on_frame(&m, 0x007, 2200);
    EXPECT_EQ(ap_motors_sender(&m, AP_MOTORS_LINK_LOST, 2300), AP_MOTORS_WAIT);
    EXPECT_EQ(ap_motors_sender(&m, AP_MOTORS_LINK_LOST, 2700), AP_MOTORS_WE_SEND);
}

TEST(VESC, motor_status_and_fault)
{
    static ap_vesc v;
    const uint8_t ids[2] { 3, 4 };
    ASSERT_TRUE(ap_vesc_init(&v, ids, 2));
    const bytes status { 0xFF, 0xFF, 0xD8, 0xF0, 0x01, 0x2C, 0xFE, 0x0C };      // -10000 erpm, 30 A, -0.5
    EXPECT_FALSE(receive(v, 0x903, bytes(status.begin(), status.end() - 1), 1000));
    EXPECT_TRUE(receive(v, 0x903, status, 1000));
    EXPECT_TRUE(receive(v, 0x1003, { 0x01, 0x9F, 0x02, 0x0B, 0x00, 0x7B, 0, 0 }, 1010));    // 41.5, 52.3, 12.3
    EXPECT_TRUE(receive(v, 0x1B03, { 0, 0, 0x04, 0xD2, 0x02, 0x32, 0, 0 }, 1020));          // 56.2 V
    ap_vesc_motor m;
    EXPECT_FALSE(ap_vesc_get_motor(&v, 1, 1100, &m));
    EXPECT_FALSE(ap_vesc_get_motor(&v, 2, 1100, &m));
    ASSERT_TRUE(ap_vesc_get_motor(&v, 0, 1100, &m));
    EXPECT_EQ(m.id, 3);
    EXPECT_EQ(m.age_status, 100U);
    EXPECT_EQ(m.age_status4, 90U);
    EXPECT_EQ(m.age_status5, 80U);
    EXPECT_EQ(m.erpm, -10000);
    EXPECT_FLOAT_EQ(m.current, 30);
    EXPECT_FLOAT_EQ(m.duty, -0.5);
    EXPECT_FLOAT_EQ(m.temp_fet, 41.5);
    EXPECT_FLOAT_EQ(m.temp_motor, 52.3f);
    EXPECT_FLOAT_EQ(m.current_in, 12.3f);
    EXPECT_FLOAT_EQ(m.v_in, 56.2f);
    EXPECT_EQ(m.fault, 0);

    // COMM_GET_VALUES_SELECTIVE for the fault code, from ID 254
    ap_vesc_frame f;
    ASSERT_TRUE(ap_vesc_next_frame(&v, 1100, &f));
    EXPECT_EQ(f.eid, 0x803U);
    EXPECT_EQ(payload(f), bytes({ 254, 0, 50, 0, 0, 0x80, 0 }));
    EXPECT_FALSE(ap_vesc_next_frame(&v, 1101, &f));
    EXPECT_TRUE(receive(v, 0x8FE, { 3, 1, 50, 0, 0, 0x80, 0, 5 }, 1102));
    ASSERT_TRUE(ap_vesc_get_motor(&v, 0, 1110, &m));
    EXPECT_EQ(m.fault, 5);
    const ap_vesc_limits l {};
    ap_vesc_check c;
    EXPECT_FALSE(ap_vesc_may_arm(&v, &l, 1110, &c));
    EXPECT_EQ(c.refusal, AP_VESC_REFUSE_MOTOR_FAULT);
    EXPECT_EQ(c.id, 3);
    EXPECT_EQ(c.n, 0);
    EXPECT_EQ(c.value, 5);
}

// the frames of a pack that carries the bus with 10 A
static void pack_frames(ap_vesc &v, uint8_t id, uint8_t state, uint32_t now_ms)
{
    EXPECT_TRUE(receive(v, 38U << 8 | id, { 0x42, 0x61, 0, 0, 0x42, 0x60, 0, 0 }, now_ms));     // 56.25 V, 56 V
    EXPECT_TRUE(receive(v, 39U << 8 | id, { 0x41, 0x20, 0, 0, 0x41, 0x20, 0, 0 }, now_ms));     // 10 A
    EXPECT_TRUE(receive(v, 41U << 8 | id, { 12, 14, 0x0F, 0xA0, 0x0F, 0xAA }, now_ms));         // cell 13: 4000 mV, cell 14: 4010 mV
    EXPECT_TRUE(receive(v, 45U << 8 | id, { 0x0F, 0xA0, 0x0F, 0xAA, 204, 255, 0xFB, 0x02 }, now_ms));
    EXPECT_TRUE(receive(v, 200U << 8 | id, { 0x03, 0xE8, 0x22, 0xC4, 0, 1, id, state }, now_ms));
}

TEST(VESC, battery_packs)
{
    static ap_vesc v;
    ASSERT_TRUE(ap_vesc_init(&v, nullptr, 0));
    pack_frames(v, 103, AP_VESC_PACK_SHARING, 1000);
    pack_frames(v, 100, AP_VESC_PACK_SHARING, 1000);
    ap_vesc_limits l {};
    l.slots = 2;
    ap_vesc_tick(&v, &l, 1000);
    ap_vesc_event e;
    for (uint8_t i=0; i<2; i++) {
        ASSERT_TRUE(ap_vesc_next_event(&v, &e));
        EXPECT_EQ(e.what, AP_VESC_PACK_FOUND);
        EXPECT_EQ(e.id, i == 0 ? 103 : 100);
        EXPECT_EQ(e.n, i);
    }
    EXPECT_FALSE(ap_vesc_next_event(&v, &e));

    ap_vesc_pack p;
    EXPECT_FALSE(ap_vesc_get_pack(&v, 2, 1050, &p));
    ASSERT_TRUE(ap_vesc_get_pack(&v, 0, 1050, &p));
    EXPECT_EQ(p.id, 103);
    EXPECT_EQ(p.serial, 0x167U);
    EXPECT_EQ(p.state, AP_VESC_PACK_SHARING);
    EXPECT_TRUE(p.carries_bus);
    EXPECT_TRUE(p.in_dock);
    EXPECT_FALSE(p.lost);
    EXPECT_FALSE(p.charging);
    EXPECT_TRUE(p.ready);
    EXPECT_FALSE(p.hot);
    EXPECT_FLOAT_EQ(p.v_pack, 56.25);
    EXPECT_FLOAT_EQ(p.v_bus, 56);
    EXPECT_FLOAT_EQ(p.i_pack, 10);
    EXPECT_FLOAT_EQ(p.i_bus, 10);
    EXPECT_FLOAT_EQ(p.i_max, 89);
    EXPECT_FLOAT_EQ(p.soc, 0.8f);
    EXPECT_FLOAT_EQ(p.soh, 1);
    EXPECT_EQ(p.temp_max, -5);
    EXPECT_EQ(p.cells, 14);
    EXPECT_EQ(p.cell_mv[12], 4000);
    EXPECT_EQ(p.cell_mv[13], 4010);
    EXPECT_EQ(p.age_values, 50U);

    ap_vesc_total t;
    ASSERT_TRUE(ap_vesc_get_total(&v, 1050, &t));
    EXPECT_EQ(t.sharing, 2);
    EXPECT_FLOAT_EQ(t.v_bus, 56);
    EXPECT_FLOAT_EQ(t.i_bus, 20);
    EXPECT_FLOAT_EQ(t.i_max, 178);
    EXPECT_FLOAT_EQ(t.soc, 0.8f);
    // silent packs do not carry the bus
    ASSERT_TRUE(ap_vesc_get_total(&v, 1300, &t));
    EXPECT_EQ(t.sharing, 0);
    EXPECT_FLOAT_EQ(t.soc, -1);

    // the vehicle needs more packs or more power
    ap_vesc_check c;
    l.packs = 3;
    EXPECT_FALSE(ap_vesc_may_arm(&v, &l, 1050, &c));
    EXPECT_EQ(c.refusal, AP_VESC_REFUSE_FEW_PACKS);
    l.packs = 2;
    l.power = 10000;
    EXPECT_FALSE(ap_vesc_may_arm(&v, &l, 1050, &c));
    EXPECT_EQ(c.refusal, AP_VESC_REFUSE_LOW_POWER);
    EXPECT_EQ(c.value, 9968);       // 178 A * 56 V

    // a lost pack is one alarm
    l.armed = true;
    ap_vesc_tick(&v, &l, 1060);
    EXPECT_EQ(ap_vesc_take_alarm(&v), AP_VESC_NO_ALARM);
    pack_frames(v, 100, AP_VESC_PACK_SHARING, 2050);
    ap_vesc_tick(&v, &l, 2060);
    EXPECT_EQ(ap_vesc_take_alarm(&v), AP_VESC_ALARM_PACK_LOST);
    EXPECT_EQ(ap_vesc_take_alarm(&v), AP_VESC_NO_ALARM);

    // all are silent. The bus of the vehicle has a voltage, and then it has none
    ap_vesc_supply s;
    ASSERT_TRUE(ap_vesc_get_supply(&v, &s));
    EXPECT_EQ(s.state, AP_VESC_SUPPLY_GOOD);
    EXPECT_FALSE(s.dead || s.dead_now);
    EXPECT_EQ(s.stopped, 255);
    l.v_min = 35;
    for (const float volts : { 43.0f, 3.0f }) {
        l.v_bus = volts;
        for (uint32_t t2 = 0; t2 < 3000; t2 += 100) {
            ap_vesc_tick(&v, &l, (volts > 40 ? 3000 : 6000) + t2);
        }
        ASSERT_TRUE(ap_vesc_get_supply(&v, &s));
        EXPECT_EQ(s.state, volts > 40 ? AP_VESC_SUPPLY_CUT : AP_VESC_SUPPLY_DEAD);
        EXPECT_EQ(s.dead, volts < 40);
        EXPECT_EQ(s.dead_now, volts < 40);
        EXPECT_EQ(ap_vesc_take_alarm(&v), volts > 40 ? AP_VESC_ALARM_SILENT : AP_VESC_ALARM_NO_POWER);
    }
}

TEST(VESC, heat_of_a_pack)
{
    static ap_vesc v;
    ASSERT_TRUE(ap_vesc_init(&v, nullptr, 0));
    ap_vesc_limits l {};
    ap_vesc_check c;
    ap_vesc_pack p;
    l.slots = 1;
    pack_frames(v, 100, AP_VESC_PACK_SHARING | 0x40, 1000);
    ap_vesc_tick(&v, &l, 1000);
    EXPECT_FALSE(ap_vesc_may_arm(&v, &l, 1000, &c));
    EXPECT_EQ(c.refusal, AP_VESC_REFUSE_PACK_WARM);
    EXPECT_EQ(c.id, 100);
    EXPECT_EQ(c.value, 0);
    // three cells with 43.5 C at most. The board has 60 C
    EXPECT_TRUE(receive(v, 43U << 8 | 100, { 0, 4, 0x0F, 0xA0, 0x10, 0xFE, 0x10, 0x68 }, 1000));
    EXPECT_TRUE(receive(v, 43U << 8 | 100, { 3, 4, 0x17, 0x70 }, 1000));
    EXPECT_FALSE(ap_vesc_may_arm(&v, &l, 1000, &c));
    EXPECT_EQ(c.value, 435);
    ASSERT_TRUE(ap_vesc_get_pack(&v, 0, 1000, &p));
    EXPECT_FALSE(p.ready || p.hot);
    EXPECT_EQ(p.state, AP_VESC_PACK_SHARING);
    EXPECT_EQ(p.temp_cc[1], 4350);
    // hot for 3 s
    l.armed = true;
    ap_vesc_event e;
    uint8_t alarm = AP_VESC_NO_ALARM;
    bool all_hot = false;
    for (uint32_t t = 1100; t < 5000; t += 100) {
        pack_frames(v, 100, AP_VESC_PACK_SHARING | 0x60, t);
        ap_vesc_tick(&v, &l, t);
        while (ap_vesc_next_event(&v, &e)) {
            if (e.what == AP_VESC_ALL_HOT) {
                all_hot = true;
                EXPECT_EQ(t, 4100U);
                EXPECT_EQ(e.n, 0);
                EXPECT_EQ(e.value, 435);
            }
        }
        const uint8_t new_alarm = ap_vesc_take_alarm(&v);
        if (new_alarm != AP_VESC_NO_ALARM) {
            EXPECT_EQ(alarm, AP_VESC_NO_ALARM);
            alarm = new_alarm;
        }
    }
    EXPECT_TRUE(all_hot);
    EXPECT_EQ(alarm, AP_VESC_ALARM_HOT);
    ASSERT_TRUE(ap_vesc_get_pack(&v, 0, 5000, &p));
    EXPECT_TRUE(p.hot);
}

TEST(VESC, release_of_a_pack_needs_two_frames_and_another_pack)
{
    static ap_vesc v;
    ASSERT_TRUE(ap_vesc_init(&v, nullptr, 0));
    pack_frames(v, 100, AP_VESC_PACK_SHARING, 1000);
    uint8_t id = 100;
    EXPECT_EQ(ap_vesc_release(&v, &id, 1010), AP_VESC_RELEASE_LAST_PACK);
    pack_frames(v, 101, AP_VESC_PACK_SHARING, 1010);
    id = 102;
    EXPECT_EQ(ap_vesc_release(&v, &id, 1020), AP_VESC_RELEASE_UNKNOWN);
    id = 0;     // the same charge: the first one
    EXPECT_EQ(ap_vesc_release(&v, &id, 1020), AP_VESC_RELEASE_STARTED);
    EXPECT_EQ(id, 100);
    ap_vesc_frame f;
    ASSERT_TRUE(ap_vesc_next_frame(&v, 1021, &f));
    EXPECT_EQ(f.eid, 201U << 8 | 100);
    EXPECT_EQ(payload(f), bytes({ 0x52, 0xAD }));
    // one release at a time, and no second frame before the pack is off the bus
    id = 101;
    EXPECT_EQ(ap_vesc_release(&v, &id, 1030), AP_VESC_RELEASE_BUSY);
    EXPECT_FALSE(ap_vesc_next_frame(&v, 1100, &f));
    EXPECT_TRUE(receive(v, 200U << 8 | 100, { 0, 0, 0, 0, 0, 1, 100, AP_VESC_PACK_LEAVE }, 1110));
    ASSERT_TRUE(ap_vesc_next_frame(&v, 1120, &f));
    EXPECT_EQ(f.eid, 201U << 8 | 100);
    EXPECT_EQ(payload(f), bytes({ 0x52, 0xAD }));
    EXPECT_FALSE(ap_vesc_next_frame(&v, 1130, &f));
}

TEST(VESC, winch_moves_only_with_a_command)
{
    static ap_vesc v;
    const uint8_t id = 10;
    ASSERT_TRUE(ap_vesc_init(&v, &id, 1));
    ap_vesc_limits l {};
    l.winch = { 1000, 40, 60, 1, 15, id };
    ap_vesc_check c;
    ap_vesc_frame f;
    ap_winch w;
    EXPECT_FALSE(ap_winch_get(&v, 1000, &w));
    ap_vesc_tick(&v, &l, 1000);
    EXPECT_FALSE(ap_vesc_may_arm(&v, &l, 1000, &c));
    EXPECT_EQ(c.refusal, AP_VESC_REFUSE_MOTOR_SILENT);
    EXPECT_TRUE(receive(v, 0x90A, bytes(8), 1000));
    EXPECT_FALSE(ap_vesc_may_arm(&v, &l, 1000, &c));
    EXPECT_EQ(c.refusal, AP_VESC_REFUSE_WINCH_SILENT);
    EXPECT_EQ(ap_winch_command(&v, 6, 0, 0, 1000), AP_WINCH_SILENT);
    // 5 m of line are out, 56 V
    EXPECT_TRUE(receive(v, 0x1B0A, { 0, 0, 0x13, 0x88, 0x02, 0x30, 0, 0 }, 1000));
    EXPECT_TRUE(ap_vesc_may_arm(&v, &l, 1000, &c));
    ASSERT_TRUE(ap_winch_get(&v, 1000, &w));
    EXPECT_FLOAT_EQ(w.length, 5);
    EXPECT_FLOAT_EQ(w.v_in, 56);
    EXPECT_EQ(w.state, AP_WINCH_OFF);
    EXPECT_TRUE(w.healthy);
    // a length of zero is no proof
    EXPECT_FALSE(w.empty);
    // the question for the fault code, and nothing for the winch
    ASSERT_TRUE(ap_vesc_next_frame(&v, 1010, &f));
    EXPECT_EQ(f.eid, 0x80AU);
    EXPECT_FALSE(ap_vesc_next_frame(&v, 1100, &f));

    EXPECT_EQ(ap_winch_command(&v, 1, 11, 0, 1100), AP_WINCH_TOO_LONG);
    EXPECT_EQ(ap_winch_command(&v, 1, nanf(""), 0, 1100), AP_WINCH_WRONG);
    EXPECT_EQ(ap_winch_command(&v, 6, nanf(""), nanf(""), 1100), AP_WINCH_STARTED);
    EXPECT_EQ(ap_winch_command(&v, 1, 8, 0.5, 1100), AP_WINCH_STARTED);
    // the limits of the current, -40 A to 40 A, then 0.5 m/s
    ASSERT_TRUE(ap_vesc_next_frame(&v, 1110, &f));
    EXPECT_EQ(f.eid, 0x150AU);
    EXPECT_EQ(payload(f), bytes({ 0xFF, 0xFF, 0x63, 0xC0, 0x00, 0x00, 0x9C, 0x40 }));
    ASSERT_TRUE(ap_vesc_next_frame(&v, 1120, &f));
    EXPECT_EQ(f.eid, 0x30AU);
    EXPECT_EQ(payload(f), bytes({ 0x00, 0x00, 0x13, 0x88 }));
    // the main loop stopped: hold with 60 A
    ASSERT_TRUE(ap_vesc_next_frame(&v, 1500, &f));
    EXPECT_EQ(f.eid, 0x150AU);
    ASSERT_TRUE(ap_vesc_next_frame(&v, 1510, &f));
    EXPECT_EQ(f.eid, 0xC0AU);
    EXPECT_EQ(payload(f), bytes({ 0x00, 0x00, 0xEA, 0x60 }));
    EXPECT_EQ(ap_winch_command(nullptr, 6, 0, 0, 0), AP_WINCH_NONE);
    EXPECT_FALSE(ap_winch_get(&v, 1500, nullptr));
}

TEST(VESC, random_frames)
{
    static ap_vesc v;
    const uint8_t ids[3] { 1, 2, 3 };
    ASSERT_TRUE(ap_vesc_init(&v, ids, 3));
    static ap_motors motors;
    ASSERT_TRUE(ap_motors_init(&motors));
    std::minstd_rand random(1);
    ap_vesc_limits l {};
    l.slots = 8;
    l.armed = true;
    l.power = 1000;
    l.winch = { 1000, 40, 60, 1, 15, 3 };
    for (uint32_t i=0; i<1000000; i++) {
        uint8_t data[8];
        for (auto &b : data) {
            b = random() >> 8;
        }
        const uint32_t eid = i % 4 == 0 ? random() : (random() % 256) << 8 | (random() % 256);
        ap_vesc_receive(&v, eid, data, random() % 20, i);
        ap_motors_on_frame(&motors, eid, i);
        ap_vesc_frame f;
        ap_vesc_next_frame(&v, i, &f);
        if (i % 100 != 0) {
            continue;
        }
        ap_vesc_tick(&v, &l, i);
        ap_vesc_pack p;
        for (uint8_t n=0; n<10; n++) {
            if (ap_vesc_get_pack(&v, n, i, &p)) {
                ASSERT_LE(p.cells, ARRAY_SIZE(p.cell_mv));
                ASSERT_GE(p.id, 100);
                ASSERT_LT(p.id, 120);
            }
        }
        ap_vesc_total t;
        ASSERT_TRUE(ap_vesc_get_total(&v, i, &t));
        ASSERT_LE(t.sharing, 20);
        ASSERT_LE(t.soc, 1);
        ap_vesc_check c;
        ap_vesc_may_arm(&v, &l, i, &c);
        uint8_t id = random() % 130;
        ap_vesc_release(&v, &id, i);
        if (random() % 16 == 0) {
            ap_vesc_release_refused(&v);
        }
        float numbers[2];
        for (auto &number : numbers) {
            // also NaN and infinity, but not a NaN that is a trap in SITL
            uint32_t bits = uint32_t(random()) << 1;
            bits |= (bits & 0x7F800000) == 0x7F800000 ? 0x00400000 : 0;
            memcpy(&number, &bits, sizeof(number));
        }
        ap_winch_command(&v, random() % 8, numbers[0], numbers[1], i);
        ap_winch w;
        if (ap_winch_get(&v, i, &w)) {
            ASSERT_TRUE(isfinite(w.length) && isfinite(w.speed));
        }
        ap_vesc_event e;
        while (ap_vesc_next_event(&v, &e)) {
            ASSERT_LE(e.what, AP_VESC_WINCH_OUT);
        }
    }
}

#endif  // AP_VESC_RUST_ENABLED

AP_GTEST_MAIN()
