#pragma once

#include "AP_Baro_config.h"

#if AP_BARO_IOLINK_ENABLED

#include <AP_HAL_Linux/IOLink.h>

#include "AP_Baro_Backend.h"

/*
  the barometer of an IO processor on a Linux board
 */
class AP_Baro_IOLink : public AP_Baro_Backend
{
public:
    static AP_Baro_Backend *probe(AP_Baro &baro);

    void update() override;

private:
    AP_Baro_IOLink(AP_Baro &baro);

    uint8_t instance;
};

#endif  // AP_BARO_IOLINK_ENABLED
