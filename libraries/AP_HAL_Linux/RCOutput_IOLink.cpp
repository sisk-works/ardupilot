#include "RCOutput_IOLink.h"

#if HAL_LINUX_IOLINK_ENABLED

#include <AP_Math/AP_Math.h>

#include "IOLink.h"

using namespace Linux;

void RCOutput_IOLink::init()
{
    IOLink::get().init();
}

void RCOutput_IOLink::set_freq(uint32_t chmask, uint16_t freq_hz)
{
    for (uint8_t group=0; group<ARRAY_SIZE(freq); group++) {
        if (chmask & (0xFU << (group * GROUP_SIZE))) {
            freq[group] = freq_hz;
            IOLink::get().set_rate(group, freq_hz);
        }
    }
}

uint16_t RCOutput_IOLink::get_freq(uint8_t ch)
{
    return ch < NUM_CHANNELS ? freq[ch / GROUP_SIZE].load() : 0;
}

void RCOutput_IOLink::send(uint8_t ch)
{
    const bool enabled = enabled_mask & (1U << ch);
    IOLink::get().set_servo(ch, enabled ? period[ch].load() : 0);
}

void RCOutput_IOLink::enable_ch(uint8_t ch)
{
    if (ch < NUM_CHANNELS) {
        enabled_mask |= 1U << ch;
        send(ch);
    }
}

void RCOutput_IOLink::disable_ch(uint8_t ch)
{
    if (ch < NUM_CHANNELS) {
        enabled_mask &= ~(1U << ch);
        send(ch);
    }
}

void RCOutput_IOLink::write(uint8_t ch, uint16_t period_us)
{
    if (ch >= NUM_CHANNELS) {
        return;
    }
    period[ch] = period_us;
    if (corked) {
        changed_mask |= 1U << ch;
    } else {
        send(ch);
    }
}

uint16_t RCOutput_IOLink::read(uint8_t ch)
{
    return ch < NUM_CHANNELS ? period[ch].load() : 0;
}

void RCOutput_IOLink::read(uint16_t *period_us, uint8_t len)
{
    for (uint8_t i=0; i<len; i++) {
        period_us[i] = read(i);
    }
}

void RCOutput_IOLink::cork()
{
    corked = true;
}

void RCOutput_IOLink::push()
{
    corked = false;
    const uint16_t changed = changed_mask.exchange(0);
    for (uint8_t ch=0; ch<NUM_CHANNELS; ch++) {
        if (changed & (1U << ch)) {
            send(ch);
        }
    }
}

bool RCOutput_IOLink::force_safety_on()
{
    IOLink::get().set_safety(false);
    return true;
}

void RCOutput_IOLink::force_safety_off()
{
    IOLink::get().set_safety(true);
}

#endif  // HAL_LINUX_IOLINK_ENABLED
