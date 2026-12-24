#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#if HAL_LINUX_IOLINK_ENABLED

#include "AP_HAL_Linux.h"

namespace Linux {

/*
  16 servo outputs of the IO processor. The rate is for groups of 4 outputs
 */
class RCOutput_IOLink : public AP_HAL::RCOutput {
public:
    void     init() override;
    void     set_freq(uint32_t chmask, uint16_t freq_hz) override;
    uint16_t get_freq(uint8_t ch) override;
    void     enable_ch(uint8_t ch) override;
    void     disable_ch(uint8_t ch) override;
    void     write(uint8_t ch, uint16_t period_us) override;
    uint16_t read(uint8_t ch) override;
    void     read(uint16_t *period_us, uint8_t len) override;
    void     cork() override;
    void     push() override;
    bool     force_safety_on() override;
    void     force_safety_off() override;
    bool     supports_gpio() override { return false; }

private:
    void send(uint8_t ch);

    static constexpr uint8_t NUM_CHANNELS = 16;
    static constexpr uint8_t GROUP_SIZE = 4;

    uint16_t period[NUM_CHANNELS];
    uint16_t freq[NUM_CHANNELS / GROUP_SIZE] {50, 50, 50, 50};
    uint16_t enabled_mask;
    uint16_t changed_mask;
    bool corked;
};

}

#endif  // HAL_LINUX_IOLINK_ENABLED
