#include "AnalogIn_IOLink.h"

#if HAL_LINUX_IOLINK_ENABLED

#include <GCS_MAVLink/GCS_MAVLink.h>

#include "IOLink.h"

using namespace Linux;

float AnalogSource_IOLink::voltage(int16_t pin)
{
    ap_link_data data;
    if (!IOLink::get().read(data)) {
        return 0;
    }
    switch (pin) {
    case MAIN_INPUT:
        return data.main_input_10mv * 0.01f;
    case BACKUP_INPUT:
        return data.backup_input_10mv * 0.01f;
    case BOARD_5V:
        return data.rail_5v_mv * 0.001f;
    case SERVO_RAIL:
        return data.servo_rail_mv * 0.001f;
    }
    return 0;
}

bool AnalogSource_IOLink::set_pin(uint8_t pin)
{
    if (pin >= NUM_PINS) {
        return false;
    }
    _pin = pin;
    return true;
}

void AnalogIn_IOLink::init()
{
    IOLink::get().init();
}

AP_HAL::AnalogSource *AnalogIn_IOLink::channel(int16_t pin)
{
    return NEW_NOTHROW AnalogSource_IOLink(pin);
}

uint16_t AnalogIn_IOLink::power_status_flags()
{
    constexpr float MIN_INPUT_V = 6;
    constexpr float MIN_SERVO_V = 4;
    uint16_t flags = 0;
#if HAL_GCS_ENABLED
    if (AnalogSource_IOLink::voltage(AnalogSource_IOLink::MAIN_INPUT) > MIN_INPUT_V) {
        flags |= MAV_POWER_STATUS_BRICK_VALID;
    }
    if (servorail_voltage() > MIN_SERVO_V) {
        flags |= MAV_POWER_STATUS_SERVO_VALID;
    }
#endif
    return flags;
}

#endif  // HAL_LINUX_IOLINK_ENABLED
