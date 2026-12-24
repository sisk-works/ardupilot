#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#if HAL_LINUX_IOLINK_ENABLED

#include "RCInput.h"

namespace Linux {

/*
  RC receiver on the IO processor. Without a valid signal there is no new
  input, so the failsafe of the vehicle starts
 */
class RCInput_IOLink : public RCInput {
public:
    void init() override;
    void _timer_tick() override;
    int16_t get_rx_link_quality() override { return link_quality; }
    const char *protocol() const override { return "IOLink"; }

private:
    int16_t link_quality = -1;
};

}

#endif  // HAL_LINUX_IOLINK_ENABLED
