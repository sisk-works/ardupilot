#include "AP_BattMonitor_VESC.h"

#if AP_BATTERY_VESC_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_VESCCAN/AP_VESCCAN.h>

// the frames come at 5Hz or faster
#define VESC_PACK_TIMEOUT_MS 1000

/*
  one pack
 */
bool AP_BattMonitor_VESC::read_pack(uint8_t id)
{
    vesc_pack p;
    if (!AP::vesccan()->pack(id, p) ||
        MAX(MAX(p.age_voltage, p.age_current), p.age_soc) > VESC_PACK_TIMEOUT_MS) {
        return false;
    }
    _state.voltage = p.v_pack;
    _state.current_amps = p.i_pack;
    _remaining = p.soc;
    _state.temperature = p.temp_max;
    _state.temperature_time = AP_HAL::millis();
    _state.state_of_health_pct = constrain_float(p.soh * 100, 0, 100);
    _state.has_state_of_health_pct = true;
    _state.charging_state = p.charging ? AP_BattMonitor::ChargingState::CHARGING : AP_BattMonitor::ChargingState::DISCHARGING;
    for (uint8_t i=0; i<ARRAY_SIZE(_state.cell_voltages.cells); i++) {
        _state.cell_voltages.cells[i] = i < p.cells && i < ARRAY_SIZE(p.cell_mv) ? p.cell_mv[i] : UINT16_MAX;
    }
    return p.state != VESC_PACK_FAULT;
}

/*
  all packs that carry the bus
 */
bool AP_BattMonitor_VESC::read_total()
{
    vesc_total t;
    if (!AP::vesccan()->total(t) || t.sharing == 0) {
        return false;
    }
    _state.voltage = t.v_bus;
    _state.current_amps = t.i_bus;
    _remaining = t.soc_mean;
    return true;
}

void AP_BattMonitor_VESC::read()
{
    if (AP::vesccan() == nullptr) {
        _state.healthy = false;
        return;
    }
    const int32_t id = _params._serial_number;
    _is_pack = id >= 0 && id <= UINT8_MAX;
    _state.healthy = _is_pack ? read_pack(id) : read_total();
    if (!_state.healthy) {
        return;
    }

    const uint32_t now_us = AP_HAL::micros();
    update_consumed(_state, now_us - _state.last_time_micros);
    _state.last_time_micros = now_us;
    if (_params._pack_capacity > 0) {
        // the packs know their charge, also when they are not full at the start or when one of them is replaced
        _state.consumed_mah = (1 - _remaining) * _params._pack_capacity;
    }
}

bool AP_BattMonitor_VESC::capacity_remaining_pct(uint8_t &percentage) const
{
    if (!_state.healthy) {
        return false;
    }
    percentage = constrain_float(_remaining * 100, 0, 100);
    return true;
}

#endif  // AP_BATTERY_VESC_ENABLED
