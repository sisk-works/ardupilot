#include "AP_Baro_IOLink.h"

#if AP_BARO_IOLINK_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL &hal;

// time for the IO processor to start its sensor
#define IOLINK_BARO_START_MS 500

AP_Baro_IOLink::AP_Baro_IOLink(AP_Baro &baro) :
    AP_Baro_Backend(baro)
{
    instance = _frontend.register_sensor();
    // the sensor is a DPS368 on a bus of the IO processor
    set_bus_id(instance, AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_I2C, 7, 0, DEVTYPE_BARO_DPS310));
}

AP_Baro_Backend *AP_Baro_IOLink::probe(AP_Baro &baro)
{
    auto &link = Linux::IOLink::get();
    link.init();
    const uint32_t start_ms = AP_HAL::millis();
    ap_link_data data;
    while (!link.read(data) || (data.flags & AP_LINK_BARO_GOOD) == 0) {
        if (AP_HAL::millis() - start_ms > IOLINK_BARO_START_MS) {
            return nullptr;
        }
        hal.scheduler->delay(5);
    }
    return NEW_NOTHROW AP_Baro_IOLink(baro);
}

/*
  the sensor filters its data, so the last value is sufficient
 */
void AP_Baro_IOLink::update()
{
    ap_link_data data;
    if (Linux::IOLink::get().read(data) &&
        (data.flags & AP_LINK_BARO_GOOD) != 0 &&
        pressure_ok(data.baro_pa)) {
        _copy_to_frontend(instance, data.baro_pa, data.baro_temperature_cc * 0.01f);
    }
}

#endif  // AP_BARO_IOLINK_ENABLED
