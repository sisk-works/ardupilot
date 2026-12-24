#include "RCInput_IOLink.h"

#if HAL_LINUX_IOLINK_ENABLED

#include "IOLink.h"

using namespace Linux;

void RCInput_IOLink::init()
{
    IOLink::get().init();
}

void RCInput_IOLink::_timer_tick()
{
    ap_link_data data;
    if (!IOLink::get().read(data) ||
        (data.flags & (AP_LINK_RC_VALID | AP_LINK_RC_FAILSAFE)) != AP_LINK_RC_VALID) {
        link_quality = -1;
        _rssi = -1;
        return;
    }
    if (data.rc_link_quality <= 100) {
        link_quality = data.rc_link_quality;
        _rssi = link_quality * 255 / 100;
    } else {
        link_quality = -1;
        _rssi = -1;
    }
    _update_periods(data.rc_us, ARRAY_SIZE(data.rc_us));
}

#endif  // HAL_LINUX_IOLINK_ENABLED
