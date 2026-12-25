# VESC motor controllers and battery packs on one CAN bus

This driver commands motor controllers with the VESC protocol and reads battery
packs that send VESC BMS frames. The packs can be swapped in flight.

It runs on ChibiOS boards with `env AP_VESC_RUST 1` in `hwdef.dat`
(Pixhawk6C), on the Linux board `portenta_x8`, and in SITL. `./waf configure
--enable-vesc-rust` adds it to another board with a Cortex-M4 or M7. The frames,
the times and the decisions are in `libraries/AP_Rust/vesc-core`. The C++ code
here is the connection to ArduPilot.

## Setup

One CAN driver has `CAN_Dn_PROTOCOL` = 15. Its bus runs with 500 kbit/s and has no
DroneCAN nodes. In the motor controllers switch on the status messages 1 and 4
(5 is optional) at 50 Hz.

| Parameter | Value |
|---|---|
| `VESC_BM` | mask of the servo outputs that are VESC motors |
| `VESC_ID` | CAN ID of the first motor, the others follow |
| `VESC_MODE` | 0 duty, 1 current, 3 ERPM, 10 part of the maximum current |
| `VESC_SCALE` | A or ERPM at full throttle for modes 1 and 3 |
| `VESC_RATE` | commands each second. The time limit in the controller must be more than 3 periods |
| `VESC_POLES` | motor poles, for the speed in the telemetry |
| `VESC_RV` | mask of motors that turn in both directions |
| `VESC_PACKS` | number of packs that must carry the bus before arming |
| `VESC_PWR_LOW` | W. The packs report what they can give now. Less than this for 3 s is a low battery |
| `VESC_OPTIONS` | bit 0 permits the release of a pack when armed |
| `BATT_MONITOR` | 33: the total of all packs. It has the failsafes |
| `BATT2_MONITOR`, `BATT3_MONITOR` ... | 34: one pack each, up to 8 |

`Tools/Frame_params/VESC-battery-swap-plane.param` is an example.

## Which pack is in which battery

No parameter has the ID of a pack. A pack sends its CAN ID (100 to 119) and its
serial number, and the driver finds it with its first frame.

- A new pack gets the first free battery of type 34 and keeps it. The message is
  `Pack 104: is battery 2`.
- A battery without a pack is healthy and has 0 V. MAVLink gives it the charge
  state `UNDEFINED`.
- A pack without a free battery also counts in the total. It gets the next battery
  that becomes free.
- `BATTERY_STATUS.battery_function` is the CAN ID of the pack (100 to 119). The
  enum of this field ends below 100, and the message has no better field.
- The log message `VPCK` has the battery instance, the CAN ID and the serial
  number, so `BAT` can be read for each pack.

A swap in flight:

1. The old pack says that it leaves, and goes off the bus. It is not in the total
   from this moment. This is no failsafe. Message: `Pack 101: off the bus`.
2. When it is out of its dock it is silent. After 1 s its battery is free.
   Message: `Pack 101: gone`.
3. The new pack comes with an ID that nobody knew. It gets this battery.
4. When it carries the bus it is in the total.

A pack that goes off the bus without a word is lost after 1 s. Its battery is not
healthy for 10 s, or until a new pack needs it.

A pack that reports a fault is not lost. It keeps its battery, which is not healthy, and
it counts in the total again when the fault is gone and it carries the bus.

## Failsafes

All of them belong to the battery of type 33. Without it the vehicle does not arm
when `VESC_PACKS` or `VESC_PWR_LOW` is set.

| What | Action |
|---|---|
| charge below `BATT_LOW_MAH`, voltage below `BATT_LOW_VOLT` | `BATT_FS_LOW_ACT` |
| power below `VESC_PWR_LOW` for 3 s | `BATT_FS_LOW_ACT` |
| a pack is lost | `BATT_FS_LOW_ACT` |
| a pack has a fault for 1 s | `BATT_FS_LOW_ACT` |
| no pack carries the bus for 2 s | `BATT_FS_CRT_ACT` |
| charge below `BATT_CRT_MAH`, voltage below `BATT_CRT_VOLT` | `BATT_FS_CRT_ACT` |
| a motor controller is silent for 1 s or has a fault | message only |

The packs report their charge in percent. The mAh values are this part of
`BATT_CAPACITY`. Leave the limits of the batteries of type 34 at 0: a pack with a
low charge is normal before a swap.

The driver does not arm the vehicle when a motor controller is silent or has a
fault, a pack has a fault, fewer packs than `VESC_PACKS` carry the bus, the power is
below `VESC_PWR_LOW`, a release is not complete, or another node commands the motors.

## Release of a pack

`MAV_CMD_USER_1`, as a command from the ground station or as a mission item:

| Field | Value |
|---|---|
| param1 | 0: the pack with the lowest charge. 1 to 99: the number of a battery. 100 to 119: the CAN ID of a pack |
| param2 | 21165 (0x52AD), so that no other command releases a pack |

The driver refuses it when the vehicle is armed and bit 0 of `VESC_OPTIONS` is not
set, when no other pack carries the bus, when the other packs can not carry the
load, and when a release is active. The ground station gets `FAILED` and a message
with the reason. In a mission the vehicle goes on with the next item.

## Motor controllers

ESC telemetry has the speed, the input current, the voltage, the temperatures of
the controller and the motor, and the fault code in the flags. The status messages of
a VESC have no fault code. The driver asks each controller for it every 400 ms with a
`COMM_GET_VALUES_SELECTIVE` question from the CAN ID 254. So no other node may have the
ID 254.

Only one node commands the motors. When commands from another node are on the bus the
driver waits, and it does not arm.

## Tests

    libraries/AP_Rust/vesc-core: cargo test
    ./waf --targets tests/test_vesc
    Tools/autotest/autotest.py build.Plane test.Plane.VESCBus
    libraries/AP_Rust/check-object.py ap_vesc_rust.o

The last one reads the object of a ChibiOS build (`build/<board>/rust`). It checks
that no function can panic or call itself, and gives the largest stack.
