# VESC motor controllers, battery packs and a winch on one CAN bus

This driver commands motor controllers with the VESC protocol and reads battery
packs that send VESC BMS frames. The packs can be swapped in flight. A winch with
a VESC on the same bus picks them up.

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
| `VESC_WN_ID` and the other `VESC_WN_` | winch, see below |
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
- `SMART_BATTERY_INFO` has the name of the pack (`Pack 104`, empty without a pack), its
  serial number and its number of cells. Its `id` is the one of `BATTERY_STATUS`: 1
  for battery 2. One battery is sent every 2 s.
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
below `VESC_PWR_LOW`, a release is not complete, another node commands the motors, or
the winch is silent or not set.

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

## Winch

The motor of the winch has a VESC with the CAN ID `VESC_WN_ID` (0 is no winch), and a
friction clutch between the motor and the reel. The driver controls the speed of the line. The
controller limits the motor current.

| Parameter | Value |
|---|---|
| `VESC_WN_STEPS` | steps of the tachometer for 1 m of line: 3 x motor poles x gear ratio / circumference of the reel in m. Negative when the line comes in with a positive motor speed |
| `VESC_WN_AMPS` | limit of the motor current in a movement. It must seat the pack, with less pull than the slip of the clutch |
| `VESC_WN_HOLD` | current that holds the line. It must hold more than the slip of the clutch |
| `VESC_WN_SPEED` | m/s, the largest speed of the line |
| `VESC_WN_LENGTH` | m, the most line that goes out |

In the controller switch on the status messages 1, 4 and 5 at 50 Hz, and tune the speed
controller. Set its timeout to 500 ms or less and its timeout brake current to
`VESC_WN_HOLD`: then it stops and holds the line when the autopilot is silent.

`MAV_CMD_DO_WINCH`, as a command or as a mission item. param1 is not used, a mission
goes on with the next item at once:

| param2 | Movement |
|---|---|
| 0 | relaxed: the driver sends nothing |
| 1 | param3 m of line out, or in when it is negative, with param4 m/s (0 is `VESC_WN_SPEED`) |
| 2 | param4 m/s: positive is out to `VESC_WN_LENGTH`, negative is in to the end |
| 5 | hold |
| 6 | in to the end |

Nothing moves after a start before a command comes. These end a movement, and then the
winch holds:

- The length of the command. Message: `Winch: holds, 12.0 m out`.
- The motor does not turn for 1 s: `Winch: stalled`. When the line comes in and less than
  3 m are out it is the full reel: `Winch: hook is in`, and the length is 0 again.
- A pack comes on the bus when the line comes in: `Winch: pack 104 is in the bay`. The
  driver knows it from the first frame of the pack, and pulls 1 s more.
- The controller is silent for 0.5 s: `Winch: no signal, stopped`. The same when the main
  loop of the autopilot stops.

The length comes from the tachometer. It starts at 0, so the line must be in when the
autopilot starts. Each slip of the clutch makes an error, and the next `hook is in`
removes it. `WINCH_STATUS` and the log message `VWIN` have the state, the length, the
speed, the voltage, the current and the temperature.

The battery packs must know the ID of the winch. It is not a motor, and it gets no share of
the current limit that they send to the motors.

## Motor controllers

ESC telemetry has the speed, the input current, the voltage, the temperatures of
the controller and the motor, and the fault code in the flags. The status messages of
a VESC have no fault code. The driver asks each controller for it every 400 ms with a
`COMM_GET_VALUES_SELECTIVE` question from the CAN ID 254. So no other node may have the
ID 254.

Only one node commands the motors. When commands from another node are on the bus the
driver waits, and it does not arm.

## Other functions for a swap in flight

They need no VESC. `Tools/Frame_params/VESC-battery-swap-plane.param` has the values.

- **Backup battery of the electronics:** `BATT5_MONITOR` 8 reads the DroneCAN message
  `BatteryInfo` with the battery ID `BATT5_SERIAL_NUM`. ArduPilot does not arm when it is
  missing or below `BATT5_ARM_VOLT`. In flight it gives only a message.
- **One of two links is lost:** `MAV2: ground station lost` after 5 s without a heartbeat
  of the ground station, and `MAV2: ground station is back`. The number is the one of the
  `MAVn_` parameters. The message comes only when another link still works. It
  starts no action: that is `FS_LONG_ACTN`, for all links together.
- **Companion computer:** bit 5 (32) of `MAVn_OPTIONS` permits only a short list on this port,
  and only from the system ID of the aircraft. Everything else has no effect. A
  command gets `DENIED`, and the operator gets one message each 30 s at most:
  `MAV4: refused command 400 from 1/191`.

  | Permitted | |
  |---|---|
  | `HEARTBEAT`, `TIMESYNC`, `STATUSTEXT`, `NAMED_VALUE_FLOAT` | |
  | `SET_MESSAGE_INTERVAL`, `GET_MESSAGE_INTERVAL`, `REQUEST_MESSAGE` | telemetry. `REQUEST_DATA_STREAM` is refused, because it changes parameters |
  | `SET_ATTITUDE_TARGET` | only roll |
  | `GUIDED_CHANGE_ALTITUDE`, `GUIDED_CHANGE_HEADING` | |
  | `GUIDED_CHANGE_SPEED` | airspeed from `AIRSPEED_MIN` to `AIRSPEED_MAX`, only in GUIDED |
  | `DO_SET_MODE` to AUTO | from GUIDED or AUTO. From GUIDED it starts at `GUIDED_GA_TAG`, see below |
  | `DO_SET_MODE` to GUIDED | from AUTO or GUIDED. Not in a takeoff, a landing, a low go-around, a failsafe or a breach of the fence |

- **Go-around from GUIDED:** set `GUIDED_GA_TAG` to the number of a `JUMP_TAG` in the
  mission. Lower than `GUIDED_GA_BELOW` the aircraft flies the mission from this tag when
  no roll request comes for `GUIDED_GA_TIME`, when the downward rangefinder has no value,
  or when it is lower than `GUIDED_GA_MIN`. Message: `Go-around: no roll request`. When the
  mission has no such tag it is an RTL. A person who flies low in GUIDED without roll
  requests also gets the go-around.

  **The companion computer ends its approach** with a change to AUTO, after a pickup and for
  a go-around. In flight this is the same go-around at any height, message
  `Go-around: companion computer`. Without the tag it is also an RTL, and the command gets
  `FAILED`: the mission would go on with the approach, low and with the loop behind the
  aircraft. With `GUIDED_GA_TAG` 0 the mission goes on where it stopped. So it does for a
  change to AUTO from all other ports.
- **Speed in GUIDED:** each change of the mode clears the speed. GUIDED starts with
  `AIRSPEED_CRUISE`, so the companion computer must ask for its speed each time, and again
  until the answer is `ACCEPTED`. ArduPlane also accepts the speed while it does not use the
  airspeed sensor, but then it does not hold it. AUTO also starts with `AIRSPEED_CRUISE`. A
  `DO_CHANGE_SPEED` that the mission had before GUIDED does not come back: put one after the
  tag when the mission needs another speed.

## Tests

    libraries/AP_Rust/vesc-core: cargo test
    ./waf --targets tests/test_vesc
    Tools/autotest/autotest.py build.Plane test.Plane.VESCBus test.Plane.VESCWinch
    Tools/autotest/autotest.py test.Plane.BackupBattery test.Plane.GCSLinkLost
    Tools/autotest/autotest.py test.Plane.CompanionPort test.Plane.GuidedGoAround
    libraries/AP_Rust/check-object.py ap_vesc_rust.o

The last one reads the object of a ChibiOS build (`build/<board>/rust`). It checks
that no function can panic or call itself, and gives the largest stack.
