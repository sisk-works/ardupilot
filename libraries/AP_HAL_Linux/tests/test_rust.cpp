/*
  C interface of the Rust code: frames, limits and wrong input. The Rust crates
  have their own tests, run "cargo test" in libraries/AP_HAL_Linux/rust
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if AP_LINUX_RUST_ENABLED

#include <AP_HAL_Linux/rust/ap-linux-rust/ap_linux_rust.h>
#include <random>
#include <thread>
#include <vector>

// a frame of the IO processor, "level_flight" of rust/io-link/vectors/from_io.csv
static const char *LEVEL_FLIGHT =
    "5a01e110d204350003ff00000000dc05dc05b004dc05dc03dc03dc03dc03dc03dc03dc03dc03dc03dc03dc03dc03622d"
    "e015c012e614701715cd5b07fbff0300000000000c0000f8a0e6c547d00980ee36000000000000000000000092632efa";

static std::vector<uint8_t> hex(const char *text)
{
    std::vector<uint8_t> ret;
    for (; text[0] != 0; text += 2) {
        const char byte[3] { text[0], text[1], 0 };
        ret.push_back(strtoul(byte, nullptr, 16));
    }
    return ret;
}

static std::vector<uint8_t> payload(const vesc_frame &f)
{
    return std::vector<uint8_t>(f.data, f.data + f.len);
}

TEST(LinuxRust, header_and_library_have_the_same_version)
{
    EXPECT_TRUE(ap_rust_abi_ok());
}

TEST(LinuxRust, null_and_zero_objects_do_nothing)
{
    EXPECT_FALSE(ap_link_init(nullptr, nullptr));
    ap_link_set_servo(nullptr, 0, 1500);
    ap_link_data data;
    EXPECT_FALSE(ap_link_read(nullptr, 0, &data));
    // memory without init
    static ap_link link;
    static ap_motors motors;
    ap_link_status status;
    vesc_frame frame;
    EXPECT_FALSE(ap_link_get_status(&link, 0, &status));
    EXPECT_FALSE(ap_motors_frame(&motors, 0, 0, &frame));
    EXPECT_FALSE(ap_link_init(&link, nullptr));
    static vesc_bus bus;
    ASSERT_TRUE(vesc_bus_init(&bus));
    EXPECT_FALSE(vesc_bus_motor(&bus, 1, 0, nullptr));
    EXPECT_FALSE(vesc_bus_receive(&bus, 0x901, nullptr, 8, 0));
}

TEST(LinuxRust, link_gives_the_data_of_a_frame)
{
    static ap_link link;
    static ap_link_runner runner;
    ASSERT_TRUE(ap_link_init(&link, &runner));
    const std::vector<uint8_t> bytes = hex(LEVEL_FLIGHT);
    uint8_t rx[AP_LINK_FRAME_LEN];
    ASSERT_EQ(bytes.size(), sizeof(rx));
    memcpy(rx, bytes.data(), sizeof(rx));

    ap_link_data d;
    EXPECT_FALSE(ap_link_read(&link, 1000, &d));
    // one wrong bit
    rx[40] ^= 1;
    EXPECT_FALSE(ap_link_accept(&link, &runner, 1000, &rx));
    rx[40] ^= 1;
    EXPECT_TRUE(ap_link_accept(&link, &runner, 1000, &rx));
    // the same frame again
    EXPECT_FALSE(ap_link_accept(&link, &runner, 2000, &rx));

    ASSERT_TRUE(ap_link_read(&link, 2000, &d));
    EXPECT_EQ(d.sequence, 4321);
    EXPECT_EQ(d.flags, 53);
    EXPECT_EQ(d.rc_us[2], 1200);
    EXPECT_EQ(d.rc_link_quality, 98);
    EXPECT_EQ(d.imu_temperature_c, 45);
    EXPECT_EQ(d.main_input_10mv, 5600);
    EXPECT_EQ(d.servo_rail_mv, 6000);
    EXPECT_EQ(d.imu_time_us, 123456789U);
    EXPECT_EQ(d.gyro[0], -5);
    EXPECT_EQ(d.accel[2], -2048);
    EXPECT_FLOAT_EQ(d.baro_pa, 101325.25f);
    EXPECT_EQ(d.baro_temperature_cc, 2512);
    EXPECT_EQ(d.uptime_ms, 3600000U);

    ap_link_status s;
    ASSERT_TRUE(ap_link_get_status(&link, 2000, &s));
    EXPECT_TRUE(s.good);
    EXPECT_EQ(s.good_frames, 1U);
    EXPECT_EQ(s.repeated, 1U);
    EXPECT_EQ(s.crc_errors, 1U);
    // old data is not data
    EXPECT_FALSE(ap_link_read(&link, 51000, &d));
    ASSERT_TRUE(ap_link_get_status(&link, 51000, &s));
    EXPECT_FALSE(s.good);
}

TEST(LinuxRust, link_is_silent_when_the_main_loop_stops)
{
    static ap_link link;
    static ap_link_runner runner;
    ASSERT_TRUE(ap_link_init(&link, &runner));
    ap_link_set_servo(&link, 0, 1234);
    ap_link_set_servo(&link, 200, 1);
    ap_link_set_flags(&link, AP_LINK_ARMED | AP_LINK_OUTPUTS_ENABLED);
    ap_link_main_loop_ran(&link, 1000000);
    uint8_t tx[AP_LINK_FRAME_LEN];
    ASSERT_TRUE(ap_link_prepare(&link, &runner, 1100000, &tx));
    EXPECT_EQ(tx[0], 0xA5);
    EXPECT_EQ(tx[12] | tx[13] << 8, 1234);
    ASSERT_TRUE(ap_link_prepare(&link, &runner, 1100001, &tx));
    const uint8_t zeros[AP_LINK_FRAME_LEN] {};
    EXPECT_EQ(memcmp(tx, zeros, sizeof(tx)), 0);
    ap_link_main_loop_ran(&link, 1200000);
    ASSERT_TRUE(ap_link_prepare(&link, &runner, 1200001, &tx));
    EXPECT_EQ(tx[0], 0xA5);
}

TEST(LinuxRust, many_threads_use_the_link)
{
    static ap_link link;
    static ap_link_runner runner;
    ASSERT_TRUE(ap_link_init(&link, &runner));
    std::atomic<bool> stop{false};
    std::vector<std::thread> threads;
    for (uint8_t n=0; n<3; n++) {
        threads.emplace_back([&stop, n]() {
            uint32_t i = 0;
            while (!stop) {
                i++;
                ap_link_set_servo(&link, i % 16, 1000 + i % 1000);
                ap_link_param_set(&link, 5, float(i % 20));
                ap_link_param_commit(&link);
                if (n == 0) {
                    ap_link_set_attitude(&link, 1, i, i, i);
                }
                ap_link_data d;
                if (ap_link_read(&link, 1000, &d)) {
                    // all parts are from the same frame
                    EXPECT_EQ(d.imu_time_us, 123456789U);
                    EXPECT_EQ(d.uptime_ms, 3600000U);
                }
            }
        });
    }
    const std::vector<uint8_t> bytes = hex(LEVEL_FLIGHT);
    uint8_t rx[AP_LINK_FRAME_LEN], tx[AP_LINK_FRAME_LEN];
    memcpy(rx, bytes.data(), sizeof(rx));
    for (uint32_t i=0; i<200000; i++) {
        ap_link_prepare(&link, &runner, 1000, &tx);
        ap_link_accept(&link, &runner, 1000, &rx);
    }
    stop = true;
    for (auto &t : threads) {
        t.join();
    }
}

TEST(LinuxRust, motor_commands_have_the_vesc_format)
{
    // buffer_append_int32() with the scales of comm_can_set_*() in the VESC firmware
    const struct { uint8_t mode; float value; uint32_t eid; std::vector<uint8_t> data; } cases[] {
        { VESC_DUTY, 0.5f, 0x007, {0x00, 0x00, 0xC3, 0x50} },           // 50000
        { VESC_CURRENT, -12.5f, 0x107, {0xFF, 0xFF, 0xCF, 0x2C} },      // -12500
        { VESC_BRAKE, 3, 0x207, {0x00, 0x00, 0x0B, 0xB8} },             // 3000
        { VESC_ERPM, 31000, 0x307, {0x00, 0x00, 0x79, 0x18} },
        { VESC_CURRENT_REL, 1, 0xA07, {0x00, 0x01, 0x86, 0xA0} },       // 100000
        { VESC_DUTY, NAN, 0x107, {0, 0, 0, 0} },
        { VESC_DUTY, 7, 0x007, {0x00, 0x01, 0x86, 0xA0} },
    };
    for (const auto &c : cases) {
        vesc_frame f;
        ASSERT_TRUE(vesc_motor_command(c.mode, c.value, 7, &f));
        EXPECT_EQ(f.eid, c.eid);
        EXPECT_EQ(payload(f), c.data);
    }
}

TEST(LinuxRust, motor_status)
{
    static vesc_bus bus;
    ASSERT_TRUE(vesc_bus_init(&bus));
    const uint8_t status[8] { 0xFF, 0xFF, 0xD8, 0xF0, 0x01, 0x2C, 0xFE, 0x0C };     // -10000 erpm, 30 A, -0.5
    const uint8_t status4[8] { 0x01, 0x9F, 0x02, 0x0B, 0x00, 0x7B, 0, 0 };          // 41.5, 52.3, 12.3
    const uint8_t status5[8] { 0, 0, 0x04, 0xD2, 0x02, 0x32, 0, 0 };                // 1234, 56.2
    EXPECT_TRUE(vesc_bus_receive(&bus, 0x903, status, 8, 1000));
    EXPECT_FALSE(vesc_bus_receive(&bus, 0x903, status, 7, 1000));
    EXPECT_TRUE(vesc_bus_receive(&bus, 0x1003, status4, 8, 1010));
    EXPECT_TRUE(vesc_bus_receive(&bus, 0x1B03, status5, 8, 1020));
    vesc_motor m;
    EXPECT_FALSE(vesc_bus_motor(&bus, 4, 1100, &m));
    ASSERT_TRUE(vesc_bus_motor(&bus, 3, 1100, &m));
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
}

// the frames of a pack that carries the bus with 10 A
static void pack_frames(vesc_bus &bus, uint8_t id, uint8_t state, uint32_t now_ms)
{
    const uint8_t v_tot[8] { 0x42, 0x61, 0, 0, 0x42, 0x60, 0, 0 };      // 56.25 V, 56 V
    const uint8_t i_in[8] { 0x41, 0x20, 0, 0, 0x41, 0x20, 0, 0 };       // 10 A
    const uint8_t cells[8] { 12, 14, 0x0F, 0xA0, 0x0F, 0xAA, 0, 0 };    // cell 13: 4000 mV, cell 14: 4010 mV
    const uint8_t soc[8] { 0x0F, 0xA0, 0x0F, 0xAA, 204, 255, 0xFB, 0x02 };
    const uint8_t share[8] { 0x03, 0xE8, 0x22, 0xC4, 0, 0, id, state };
    EXPECT_TRUE(vesc_bus_receive(&bus, 38U << 8 | id, v_tot, 8, now_ms));
    EXPECT_TRUE(vesc_bus_receive(&bus, 39U << 8 | id, i_in, 8, now_ms));
    EXPECT_TRUE(vesc_bus_receive(&bus, 41U << 8 | id, cells, 6, now_ms));
    EXPECT_TRUE(vesc_bus_receive(&bus, 45U << 8 | id, soc, 8, now_ms));
    EXPECT_TRUE(vesc_bus_receive(&bus, 200U << 8 | id, share, 8, now_ms));
}

TEST(LinuxRust, battery_packs)
{
    static vesc_bus bus;
    ASSERT_TRUE(vesc_bus_init(&bus));
    pack_frames(bus, 100, VESC_PACK_SHARING, 1000);
    pack_frames(bus, 103, VESC_PACK_SHARING, 1000);
    vesc_pack p;
    ASSERT_TRUE(vesc_bus_pack(&bus, 1, 1050, &p));
    EXPECT_FALSE(vesc_bus_pack(&bus, 2, 1050, &p));
    EXPECT_EQ(p.id, 103);
    EXPECT_EQ(p.state, VESC_PACK_SHARING);
    EXPECT_TRUE(p.carries_bus);
    EXPECT_FALSE(p.charging);
    EXPECT_TRUE(p.balancing);
    EXPECT_FLOAT_EQ(p.v_pack, 56.25);
    EXPECT_FLOAT_EQ(p.i_pack, 10);
    EXPECT_FLOAT_EQ(p.soc, 0.8f);
    EXPECT_FLOAT_EQ(p.soh, 1);
    EXPECT_EQ(p.temp_max, -5);
    EXPECT_EQ(p.cells, 14);
    EXPECT_EQ(p.cell_mv[12], 4000);
    EXPECT_EQ(p.cell_mv[13], 4010);
    EXPECT_FLOAT_EQ(p.cell_min, 4.0);
    EXPECT_EQ(p.age_voltage, 50U);
    vesc_total t;
    ASSERT_TRUE(vesc_bus_total(&bus, 1050, &t));
    EXPECT_EQ(t.sharing, 2);
    EXPECT_FLOAT_EQ(t.v_bus, 56);
    EXPECT_FLOAT_EQ(t.i_bus, 20);
    // silent packs do not carry the bus
    ASSERT_TRUE(vesc_bus_total(&bus, 1300, &t));
    EXPECT_EQ(t.sharing, 0);
}

TEST(LinuxRust, release_of_a_pack_needs_two_frames_and_another_pack)
{
    static vesc_bus bus;
    ASSERT_TRUE(vesc_bus_init(&bus));
    vesc_frame f;
    pack_frames(bus, 100, VESC_PACK_SHARING, 1000);
    // the last pack
    EXPECT_FALSE(vesc_bus_release_request(&bus, 100, 1010, &f));
    pack_frames(bus, 101, VESC_PACK_SHARING, 1010);
    EXPECT_FALSE(vesc_bus_release_request(&bus, 102, 1020, &f));
    ASSERT_TRUE(vesc_bus_release_request(&bus, 100, 1020, &f));
    const std::vector<uint8_t> key { 0x52, 0xAD };
    EXPECT_EQ(f.eid, 201U << 8 | 100);
    EXPECT_EQ(payload(f), key);
    EXPECT_EQ(vesc_bus_release_step(&bus), VESC_RELEASE_LEAVING);
    // one release at a time, and no second frame before the pack is off the bus
    vesc_frame other;
    EXPECT_FALSE(vesc_bus_release_request(&bus, 101, 1030, &other));
    EXPECT_FALSE(vesc_bus_release_poll(&bus, 1100, &f));
    const uint8_t off[8] { 0, 0, 0, 0, 0, 0, 100, VESC_PACK_LEAVE };
    EXPECT_TRUE(vesc_bus_receive(&bus, 200U << 8 | 100, off, 8, 1110));
    ASSERT_TRUE(vesc_bus_release_poll(&bus, 1120, &f));
    EXPECT_EQ(f.eid, 201U << 8 | 100);
    EXPECT_EQ(payload(f), key);
    EXPECT_FALSE(vesc_bus_release_poll(&bus, 1130, &f));
    const uint8_t released[8] { 0, 0, 0, 0, 0, 0, 100, VESC_PACK_RELEASED };
    EXPECT_TRUE(vesc_bus_receive(&bus, 200U << 8 | 100, released, 8, 1200));
    EXPECT_FALSE(vesc_bus_release_poll(&bus, 1210, &f));
    EXPECT_EQ(vesc_bus_release_step(&bus), VESC_RELEASE_DONE);
}

TEST(LinuxRust, random_frames)
{
    static vesc_bus bus;
    ASSERT_TRUE(vesc_bus_init(&bus));
    static ap_motors motors;
    ASSERT_TRUE(ap_motors_init(&motors));
    std::minstd_rand random(1);
    for (uint32_t i=0; i<1000000; i++) {
        uint8_t data[8];
        for (auto &b : data) {
            b = random() >> 8;
        }
        const uint32_t eid = i % 4 == 0 ? random() : (random() % 256) << 8 | (random() % 256);
        vesc_bus_receive(&bus, eid, data, random() % 20, i);
        ap_motors_on_frame(&motors, eid, i);
        vesc_pack p;
        for (uint8_t n=0; i % 1000 == 0 && vesc_bus_pack(&bus, n, i, &p); n++) {
            ASSERT_LE(p.cells, ARRAY_SIZE(p.cell_mv));
            ASSERT_LE(p.temps, ARRAY_SIZE(p.temp_cc));
        }
    }
}

TEST(LinuxRust, motor_commands_stop_in_time)
{
    static ap_motors m;
    ASSERT_TRUE(ap_motors_init(&m));
    const uint8_t ids[2] { 7, 9 };
    ap_motors_configure(&m, VESC_CURRENT, 80, ids, 2);
    const float values[2] { 0.5, 1 };
    ap_motors_set(&m, values, 2, true, 1000000);
    vesc_frame f;
    ASSERT_TRUE(ap_motors_frame(&m, 0, 1099999, &f));
    EXPECT_EQ(f.eid, 0x107U);
    const std::vector<uint8_t> forty_amperes { 0x00, 0x00, 0x9C, 0x40 };
    EXPECT_EQ(payload(f), forty_amperes);
    EXPECT_FALSE(ap_motors_frame(&m, 2, 1099999, &f));
    // the main loop stopped
    const std::vector<uint8_t> zero { 0, 0, 0, 0 };
    ASSERT_TRUE(ap_motors_frame(&m, 0, 1100000, &f));
    EXPECT_EQ(payload(f), zero);
    // disarmed
    ap_motors_set(&m, values, 2, false, 1200000);
    ASSERT_TRUE(ap_motors_frame(&m, 1, 1200001, &f));
    EXPECT_EQ(f.eid, 0x109U);
    EXPECT_EQ(payload(f), zero);

    // only one sender
    EXPECT_EQ(ap_motors_sender(&m, AP_MOTORS_LINK_GOOD, 2000000), AP_MOTORS_WE_SEND);
    EXPECT_EQ(ap_motors_sender(&m, AP_MOTORS_BACKUP_ACTIVE, 2000001), AP_MOTORS_BACKUP_SENDS);
    EXPECT_EQ(ap_motors_sender(&m, AP_MOTORS_LINK_LOST, 2000002), AP_MOTORS_WAIT);
    ap_motors_on_frame(&m, 0x007, 2200000);
    EXPECT_EQ(ap_motors_sender(&m, AP_MOTORS_LINK_LOST, 2300000), AP_MOTORS_WAIT);
    EXPECT_EQ(ap_motors_sender(&m, AP_MOTORS_LINK_LOST, 2700000), AP_MOTORS_WE_SEND);
}

TEST(LinuxRust, time_of_samples)
{
    static ap_clock c;
    uint64_t t;
    EXPECT_FALSE(ap_clock_sample(&c, 1, 5000, &t));
    ASSERT_TRUE(ap_clock_init(&c));
    ASSERT_TRUE(ap_clock_sample(&c, UINT32_MAX, 5000, &t));
    EXPECT_EQ(t, 5000U);
    EXPECT_FALSE(ap_clock_sample(&c, UINT32_MAX, 5500, &t));
    ASSERT_TRUE(ap_clock_sample(&c, 999, 6100, &t));
    EXPECT_EQ(t, 6000U);
}

TEST(LinuxRust, sign_of_life)
{
    static ap_beat b;
    ASSERT_TRUE(ap_beat_init(&b));
    uint8_t out[AP_BEAT_LEN];
    EXPECT_TRUE(ap_beat_tick(&b, 1000, 5, 42, false, &out));
    EXPECT_EQ(memcmp(out, "APHB", 4), 0);
    EXPECT_EQ(out[8], 1);
    EXPECT_EQ(out[24], 42);
    EXPECT_FALSE(ap_beat_tick(&b, 200000, 6, 42, false, &out));
    EXPECT_TRUE(ap_beat_tick(&b, 202500, 7, 42, true, &out));
    EXPECT_EQ(out[8], 2);
    EXPECT_EQ(out[28], 1);
}

#endif  // AP_LINUX_RUST_ENABLED

AP_GTEST_MAIN()
