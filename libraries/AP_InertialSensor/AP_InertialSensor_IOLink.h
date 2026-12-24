#pragma once

#include "AP_InertialSensor_config.h"

#if AP_INERTIALSENSOR_IOLINK_ENABLED

#include <AP_HAL_Linux/IOLink.h>

#include "AP_InertialSensor.h"
#include "AP_InertialSensor_Backend.h"

/*
  the IMU of an IO processor on a Linux board. It gives the last sample in each
  frame of the link
 */
class AP_InertialSensor_IOLink : public AP_InertialSensor_Backend
{
public:
    static AP_InertialSensor_Backend *probe(AP_InertialSensor &imu, enum Rotation rotation);

    bool update() override;
    void start() override;

private:
    AP_InertialSensor_IOLink(AP_InertialSensor &imu, enum Rotation rotation);

    // for the thread of the link
    void handle_frame(const ap_link_data &data);

    ap_clock clock;
    const enum Rotation rotation;
    int8_t temperature_c;
};

#endif  // AP_INERTIALSENSOR_IOLINK_ENABLED
