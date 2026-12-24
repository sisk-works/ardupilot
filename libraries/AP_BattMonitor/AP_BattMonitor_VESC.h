#pragma once

#include "AP_BattMonitor_config.h"

#if AP_BATTERY_VESC_ENABLED

#include "AP_BattMonitor_Backend.h"

/*
  battery packs that send the frames of a VESC BMS. BATT_SERIAL_NUM is the CAN
  ID of the pack, or -1 for the sum of all packs that carry the bus
 */
class AP_BattMonitor_VESC : public AP_BattMonitor_Backend
{
public:
    using AP_BattMonitor_Backend::AP_BattMonitor_Backend;

    void read() override;

    bool has_current() const override { return true; }
    bool has_consumed_energy() const override { return true; }
    bool has_cell_voltages() const override { return _is_pack; }
    bool has_temperature() const override { return _is_pack; }
    bool capacity_remaining_pct(uint8_t &percentage) const override;

private:
    bool read_pack(uint8_t id);
    bool read_total();

    bool _is_pack;
    float _remaining;       // state of charge from 0 to 1
};

#endif  // AP_BATTERY_VESC_ENABLED
