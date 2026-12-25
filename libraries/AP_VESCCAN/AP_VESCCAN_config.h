#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

// the frames, their timing and all decisions are in the Rust code in
// libraries/AP_Rust. The build system sets this when it builds that code
#ifndef AP_VESC_RUST_ENABLED
#define AP_VESC_RUST_ENABLED 0
#endif

#ifndef AP_VESCCAN_ENABLED
#define AP_VESCCAN_ENABLED (AP_VESC_RUST_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS)
#endif  // AP_VESCCAN_ENABLED
