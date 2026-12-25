#pragma once

#include "AP_BattMonitor_config.h"

#if AP_BATTERY_VESC_ENABLED

#include "AP_BattMonitor_Backend.h"
#include <AP_VESCCAN/AP_VESCCAN.h>

/*
  sum over all battery packs that carry the VESC bus. The failsafes are here
 */
class AP_BattMonitor_VESC : public AP_BattMonitor_Backend
{
public:
    using AP_BattMonitor_Backend::AP_BattMonitor_Backend;

    void init() override;
    void read() override;

    bool has_current() const override { return true; }
    bool has_consumed_energy() const override { return true; }
    bool capacity_remaining_pct(uint8_t &percentage) const override;
    uint8_t get_mavlink_function() const override { return MAV_BATTERY_FUNCTION_ALL; }

    AP_BattMonitor::Failsafe update_failsafes() override;

private:
    void reset_failsafe();

    float _remaining = -1;  // state of charge from 0 to 1, -1 = not known
    bool _had_alarm;
};

/*
  one battery pack on the VESC bus: the next one that comes and has no battery
  yet. No parameter has the ID of a pack
 */
class AP_BattMonitor_VESC_Pack : public AP_BattMonitor_Backend
{
public:
    using AP_BattMonitor_Backend::AP_BattMonitor_Backend;

    void init() override;
    void read() override;

    bool has_battery() const override { return _pack_id != 0; }
    bool has_current() const override { return has_battery(); }
    bool has_consumed_energy() const override { return has_battery(); }
    bool has_cell_voltages() const override { return has_battery(); }
    bool has_temperature() const override { return has_battery(); }
    bool capacity_remaining_pct(uint8_t &percentage) const override;
    // SMART_BATTERY_INFO has the ID of the pack
    uint8_t get_mavlink_function() const override { return has_battery() ? MAV_BATTERY_FUNCTION_ALL : MAV_BATTERY_FUNCTION_UNKNOWN; }

    // packs come and go. The sum has the failsafes
    AP_BattMonitor::Failsafe update_failsafes() override { return AP_BattMonitor::Failsafe::None; }

private:
    void clear();

    uint8_t _slot = AP_VESCCAN::NO_SLOT;
    uint8_t _pack_id;       // CAN ID, 0 = no pack
    uint32_t _serial;
    float _remaining;       // state of charge from 0 to 1
};

#endif  // AP_BATTERY_VESC_ENABLED
