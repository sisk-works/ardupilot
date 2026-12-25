/*
  C interface of the Rust code of the Linux HAL: frames, limits and wrong input.
  The Rust crates have their own tests, run "cargo test" in libraries/AP_Rust
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if AP_LINUX_RUST_ENABLED

#include <AP_Rust/ap-linux-rust/ap_linux_rust.h>
#include <random>
#include <thread>
#include <vector>

// a frame of the IO processor, "level_flight" of AP_Rust/io-link/vectors/from_io.csv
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
    ap_link_status status;
    EXPECT_FALSE(ap_link_get_status(&link, 0, &status));
    EXPECT_FALSE(ap_link_init(&link, nullptr));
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
