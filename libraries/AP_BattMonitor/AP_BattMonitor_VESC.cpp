#include "AP_BattMonitor_VESC.h"

#if AP_BATTERY_VESC_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL &hal;

// voltage, current and charge come at 5Hz
#define VESC_PACK_TIMEOUT_MS 1000

void AP_BattMonitor_VESC::init()
{
    if (AP::vesccan() != nullptr) {
        AP::vesccan()->set_have_total();
    }
}

void AP_BattMonitor_VESC::read()
{
    ap_vesc_total t;
    _state.healthy = AP::vesccan() != nullptr && AP::vesccan()->total(t) && t.sharing > 0;
    if (!_state.healthy) {
        return;
    }
    if (!is_positive(t.v_bus)) {
        // The packs send no voltage. This is not a bus with 0 V
        t.v_bus = AP::vesccan()->bus_voltage();
    }
    if (is_positive(t.v_bus)) {
        _state.voltage = t.v_bus;
    } else {
        _state.healthy = false;
    }
    _state.current_amps = t.i_bus;
    _remaining = t.soc;

    const uint32_t now_us = AP_HAL::micros();
    update_consumed(_state, now_us - _state.last_time_micros);
    _state.last_time_micros = now_us;
    if (_params._pack_capacity > 0 && !is_negative(_remaining)) {
        // the packs know their charge, also when they are not full at the start or when one of them is replaced
        _state.consumed_mah = (1 - _remaining) * _params._pack_capacity;
    }
    if (!hal.util->get_soft_armed()) {
        reset_failsafe();
    }
}

/*
  a new pack comes without a new start of the autopilot, so the failsafe of
  the last flight must not stop the one of the next flight
 */
void AP_BattMonitor_VESC::reset_failsafe()
{
    if (_state.failsafe == AP_BattMonitor::Failsafe::None && !_had_alarm) {
        return;
    }
    _state.failsafe = AP_BattMonitor_Backend::update_failsafes();
    if (_state.failsafe == AP_BattMonitor::Failsafe::None) {
        _had_alarm = false;
        // no battery, but the state of all batteries together
        _mon.reset_remaining_mask(0, 100);
    }
}

/*
  the vehicle is armed. Each alarm comes one time
 */
AP_BattMonitor::Failsafe AP_BattMonitor_VESC::update_failsafes()
{
    const enum ap_vesc_alarm alarm = AP::vesccan() != nullptr ? AP::vesccan()->take_alarm() : AP_VESC_NO_ALARM;
    switch (alarm) {
    case AP_VESC_NO_ALARM:
        break;
    case AP_VESC_ALARM_HOT:
        // this comes minutes before the packs are weak
        _mon.start_failsafe_action("hot", _params._failsafe_low_action);
        break;
    case AP_VESC_ALARM_LOW_POWER:
        _mon.start_failsafe_action("weak", _params._failsafe_low_action);
        break;
    case AP_VESC_ALARM_PACK_LOST:
        _mon.start_failsafe_action("pack lost", _params._failsafe_low_action);
        break;
    case AP_VESC_ALARM_PACK_FAULT:
        _mon.start_failsafe_action("pack fault", _params._failsafe_low_action);
        break;
    case AP_VESC_ALARM_SILENT:
        // the motors work, so this is a return with thrust
        _mon.start_failsafe_action("silent", _params._failsafe_low_action);
        break;
    case AP_VESC_ALARM_NO_POWER:
        _mon.start_failsafe_action("no power", _params._failsafe_critical_action);
        break;
    }
    _had_alarm |= alarm != AP_VESC_NO_ALARM;
    return AP_BattMonitor_Backend::update_failsafes();
}

bool AP_BattMonitor_VESC::capacity_remaining_pct(uint8_t &percentage) const
{
    if (!_state.healthy || is_negative(_remaining)) {
        return false;
    }
    percentage = constrain_float(_remaining * 100, 0, 100);
    return true;
}

void AP_BattMonitor_VESC_Pack::init()
{
    if (AP::vesccan() != nullptr) {
        _slot = AP::vesccan()->add_slot(_state.instance);
    }
    // a slot without a pack is good
    _state.healthy = _slot != AP_VESCCAN::NO_SLOT;
}

void AP_BattMonitor_VESC_Pack::clear()
{
    _pack_id = 0;
    _state.voltage = 0;
    _state.current_amps = 0;
    _state.consumed_mah = 0;
    _state.consumed_wh = 0;
    _state.last_time_micros = 0;
    _state.temperature_time = 0;
    _state.has_state_of_health_pct = false;
    _state.charging_state = AP_BattMonitor::ChargingState::UNKNOWN;
}

void AP_BattMonitor_VESC_Pack::read()
{
    if (_slot == AP_VESCCAN::NO_SLOT) {
        return;
    }
    ap_vesc_pack p;
    if (!AP::vesccan()->pack(_slot, p)) {
        if (_pack_id != 0) {
            clear();
        }
        _state.healthy = true;
        return;
    }
    if (_pack_id == 0 || _serial != p.serial) {
        clear();
        _serial = p.serial;
    }
    // it can change when another pack has the same
    _pack_id = p.id;

    const bool have_values = p.age_values < VESC_PACK_TIMEOUT_MS;
    _state.healthy = p.in_dock && !p.lost && have_values && p.state != AP_VESC_PACK_FAULT;
    if (!have_values) {
        return;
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
    const uint32_t now_us = AP_HAL::micros();
    update_consumed(_state, now_us - _state.last_time_micros);
    _state.last_time_micros = now_us;
    if (_params._pack_capacity > 0) {
        _state.consumed_mah = (1 - _remaining) * _params._pack_capacity;
    }
}

bool AP_BattMonitor_VESC_Pack::capacity_remaining_pct(uint8_t &percentage) const
{
    if (_pack_id == 0) {
        return false;
    }
    percentage = constrain_float(_remaining * 100, 0, 100);
    return true;
}

#endif  // AP_BATTERY_VESC_ENABLED
