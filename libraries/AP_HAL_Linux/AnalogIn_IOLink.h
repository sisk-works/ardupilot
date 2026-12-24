#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#if HAL_LINUX_IOLINK_ENABLED

#include "AP_HAL_Linux.h"

namespace Linux {

/*
  voltages that the IO processor measures. The unit is volt, so the multiplier
  of a battery monitor is 1. A voltage is 0 when the link is lost
 */
class AnalogSource_IOLink : public AP_HAL::AnalogSource {
public:
    enum Pin : uint8_t {
        MAIN_INPUT = 0,
        BACKUP_INPUT = 1,
        BOARD_5V = 2,
        SERVO_RAIL = 3,
        NUM_PINS,
    };

    AnalogSource_IOLink(int16_t pin) : _pin(pin) {}

    static float voltage(int16_t pin);

    float read_average() override { return voltage(_pin); }
    float read_latest() override { return voltage(_pin); }
    bool set_pin(uint8_t pin) override;
    float voltage_average() override { return voltage(_pin); }
    float voltage_latest() override { return voltage(_pin); }
    float voltage_average_ratiometric() override { return voltage(_pin); }

private:
    int16_t _pin;
};

class AnalogIn_IOLink : public AP_HAL::AnalogIn {
public:
    void init() override;
    AP_HAL::AnalogSource *channel(int16_t pin) override;
    bool valid_analog_pin(uint16_t pin) const override { return pin < AnalogSource_IOLink::NUM_PINS; }
    float board_voltage() override { return AnalogSource_IOLink::voltage(AnalogSource_IOLink::BOARD_5V); }
    float servorail_voltage() override { return AnalogSource_IOLink::voltage(AnalogSource_IOLink::SERVO_RAIL); }
    uint16_t power_status_flags() override;
};

}

#endif  // HAL_LINUX_IOLINK_ENABLED
