#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

// the frames and their timing are in the Rust code of the Linux HAL
#ifndef AP_VESCCAN_ENABLED
#if CONFIG_HAL_BOARD == HAL_BOARD_LINUX
#define AP_VESCCAN_ENABLED (AP_LINUX_RUST_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS)
#else
#define AP_VESCCAN_ENABLED 0
#endif
#endif  // AP_VESCCAN_ENABLED
