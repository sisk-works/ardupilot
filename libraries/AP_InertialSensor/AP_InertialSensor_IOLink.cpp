#include "AP_InertialSensor_IOLink.h"

#if AP_INERTIALSENSOR_IOLINK_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL &hal;

// data rate of the sensor
#define IOLINK_IMU_RATE_HZ 1000

// time for the IO processor to start its sensor
#define IOLINK_IMU_START_MS 500

// 2000 deg/s and 16 g full scale, see rust/io-link/src/frame.rs
static constexpr float GYRO_SCALE = radians(2000.0f) / 32768;
static constexpr float ACCEL_SCALE = 16 * GRAVITY_MSS / 32768;

AP_InertialSensor_IOLink::AP_InertialSensor_IOLink(AP_InertialSensor &imu, enum Rotation _rotation) :
    AP_InertialSensor_Backend(imu),
    rotation(_rotation)
{
    ap_clock_init(&clock);
}

AP_InertialSensor_Backend *AP_InertialSensor_IOLink::probe(AP_InertialSensor &imu, enum Rotation _rotation)
{
    auto &link = Linux::IOLink::get();
    link.init();
    const uint32_t start_ms = AP_HAL::millis();
    ap_link_data data;
    while (!link.read(data) || (data.flags & AP_LINK_IMU_GOOD) == 0) {
        if (AP_HAL::millis() - start_ms > IOLINK_IMU_START_MS) {
            return nullptr;
        }
        hal.scheduler->delay(5);
    }
    return NEW_NOTHROW AP_InertialSensor_IOLink(imu, _rotation);
}

void AP_InertialSensor_IOLink::start()
{
    // the sensor is an LSM6DSV16X on a bus of the IO processor
    const uint32_t id = AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SPI, 7, 0, DEVTYPE_INS_LSM6DSV16X);
    if (!_imu.register_gyro(gyro_instance, IOLINK_IMU_RATE_HZ, id) ||
        !_imu.register_accel(accel_instance, IOLINK_IMU_RATE_HZ, id)) {
        return;
    }
    set_gyro_orientation(gyro_instance, rotation);
    set_accel_orientation(accel_instance, rotation);
    Linux::IOLink::get().register_callback(FUNCTOR_BIND_MEMBER(&AP_InertialSensor_IOLink::handle_frame, void, const ap_link_data &));
}

void AP_InertialSensor_IOLink::handle_frame(const ap_link_data &data)
{
    uint64_t sample_us;
    if ((data.flags & AP_LINK_IMU_GOOD) == 0 ||
        !ap_clock_sample(&clock, data.imu_time_us, AP_HAL::micros64(), &sample_us)) {
        return;
    }
    Vector3f accel(data.accel[0], data.accel[1], data.accel[2]);
    accel *= ACCEL_SCALE;
    Vector3f gyro(data.gyro[0], data.gyro[1], data.gyro[2]);
    gyro *= GYRO_SCALE;

    _notify_new_accel_sensor_rate_sample(accel_instance, accel);
    _notify_new_gyro_sensor_rate_sample(gyro_instance, gyro);

    _rotate_and_correct_accel(accel_instance, accel);
    _notify_new_accel_raw_sample(accel_instance, accel, sample_us);
    _rotate_and_correct_gyro(gyro_instance, gyro);
    _notify_new_gyro_raw_sample(gyro_instance, gyro, sample_us);

    WITH_SEMAPHORE(_sem);
    temperature_c = data.imu_temperature_c;
}

bool AP_InertialSensor_IOLink::update()
{
    update_accel(accel_instance);
    update_gyro(gyro_instance);

    WITH_SEMAPHORE(_sem);
    _publish_temperature(accel_instance, temperature_c);
    return true;
}

#endif  // AP_INERTIALSENSOR_IOLINK_ENABLED
