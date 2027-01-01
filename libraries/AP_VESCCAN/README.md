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
| `VESC_PWR_FULL` | W for full throttle and all other loads. In flight a pack can be released only when the others report this much. 0 is no limit |
| `VESC_OPTIONS` | bit 0 permits the release of a pack when armed |
| `VESC_BUS_BATT` | number of a battery monitor that measures the bus voltage without CAN, see "Bus without power" |
| `VESC_BUS_MIN` | V. Below it the motors give no thrust |
| `VESC_WN_ID` and the other `VESC_WN_` | winch, see below |
| `BATT_MONITOR` | 33: the total of all packs. It has the failsafes |
| `BATT2_MONITOR`, `BATT3_MONITOR` ... | 34: one pack each, up to 8 |

`Tools/Frame_params/VESC-battery-swap-plane.param` is an example. It uses `VESC_MODE` 0:
in a simulation the thrust follows a duty cycle two times faster than a current, and a
stopped motor is found equally well.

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
| all packs that carry the bus are hot for 3 s | `BATT_FS_LOW_ACT`, see "Heat of the packs" |
| a pack is lost | `BATT_FS_LOW_ACT` |
| a pack has a fault for 1 s | `BATT_FS_LOW_ACT` |
| the bus has no power, or its state is not known, for 2 s | `BATT_FS_CRT_ACT` |
| packs and motor controllers are silent, but the bus has power | `BATT_FS_LOW_ACT` |
| charge below `BATT_CRT_MAH`, voltage below `BATT_CRT_VOLT` | `BATT_FS_CRT_ACT` |
| a motor controller has a fault | message only |
| a motor controller is silent for 1 s | message. See "Stop of one motor" for the case that its motor also stopped |

The packs report their charge in percent. The mAh values are this part of
`BATT_CAPACITY`. Leave the limits of the batteries of type 34 at 0: a pack with a
low charge is normal before a swap.

The driver does not arm the vehicle when a motor controller is silent or has a
fault, a pack has a fault, a pack is too warm, fewer packs than `VESC_PACKS` carry the bus,
the power is below `VESC_PWR_LOW`, a release is not complete, another node commands the
motors, or the winch is silent or not set. A forced arm command skips these checks, and so does
`ARMING_SKIPCHK` -1.

## Heat of the packs

A pack sends two bits with its state. **Not ready:** its cells are above 40 °C, or it is hot. **Hot:** heat
reduces its continuous power. A pack without cell data sends both. The temperature in the messages is
the warmest of the first three values of `BMS_TEMPS`. The fourth value is the board.

| What | Result |
|---|---|
| a pack in its dock is not ready before arming | no arming: `Pack 104: not ready, cells have 43.5 C`, or `Pack 104: not ready, board hot or no data` |
| a new pack comes in the air and is not ready | message only: `Pack 104: warm, cells have 45.0 C, fly shorter`. It comes after 2 s on the bus. The pack works |
| a pack is hot, and another one on the bus is not | message only: `Pack 104: hot, cells have 66.0 C` |
| all packs that carry the bus are hot | `All packs hot, cells have 66.0 C: land`, and `BATT_FS_LOW_ACT` |

- A state counts after 3 s. The message and the failsafe come again only after 60 s without heat.
- The packs give enough power for level flight for 6 minutes or more after they get hot. The power
  that they report falls much later, because it has the short peak. So `VESC_PWR_LOW` is no
  warning of heat.
- **A pickup is under way:** the message is `All packs hot, cells have 66.0 C: pickup goes on`, and the
  failsafe waits. The new pack is the help, and a return would stop the approach or fly with a
  pack on the line. The failsafe does not come when a cool pack carries the bus after the pickup. Else it
  comes 10 s after the hook or the pack is in, and at the latest 90 s after the message.
  A pickup is the time from the first command for line out until the hook or a pack is in.
- **One hot pack beside a cool one** starts no failsafe: the cool one can carry the aircraft.
- The log message `VPCK` has the heat of each pack in `Heat`: 0 ready, 1 not ready, 2 hot.

## Bus without power

A silent CAN bus is not always a dead bus. When the cable is cut, the packs still carry the
bus and the motor controllers obey the PWM of the same outputs. So the driver uses three
sources: the frames of the packs, the voltage in the frames of the motor controllers, and
the battery monitor `VESC_BUS_BATT`. This monitor must not use CAN 1. An example is a
voltage divider at an analog pin.

| Packs | Motor controllers | Voltage of `VESC_BUS_BATT` | Result | Motors |
|---|---|---|---|---|
| silent or off | silent | `VESC_BUS_MIN` or more | cut cable: `CAN cut, bus has 44.0 V: motors obey the PWM` | on |
| silent or off | silent | less | dead: `No pack carries the bus: no thrust` | off |
| silent or off | silent | missing | not known, handled as dead: `No pack carries the bus, voltage not known` | off |
| silent or off | `VESC_BUS_MIN` or more | any | `Packs silent, bus has 44.0 V: motors work` | on |
| silent or off | less | any | dead | off |
| one carries the bus | silent | any | `Motors silent on CAN: they obey the PWM` | on |

**Why a missing voltage is a dead bus:** an error in this direction costs a landing at the wrong
place, but with control and with a flare. An error in the other direction costs the airspeed,
because the autopilot waits for thrust that does not come. It needs two faults, because
the vehicle does not arm without this voltage. The PWM outputs also go to zero, so a
wrong decision has no thrust.

A pack that does not report its voltage is not a pack with 0 W. The driver takes the voltage
from another source of the table. Without one the available power is not known, and
`VESC_PWR_LOW` has no effect.

ArduPlane does this when the bus is dead and the aircraft is armed:

- The throttle outputs go to zero, on CAN and on PWM. In flight they start again without the operator when
  the bus has power: `Bus has power, motors on`. On the ground they stay at zero until the aircraft
  is disarmed and armed again.
- After a landing it disarms after `LAND_DISARMDELAY`: `Landed without power, disarmed`. The
  usual disarm is a part of the mission item `NAV_LAND`, and an aircraft without power can land
  before it.
- With `BATT_FS_CRT_ACT` 2 and `AUTOLAND_GLIDE` it glides to a landing, see below.

### Landing without thrust

| Parameter | Value |
|---|---|
| `AUTOLAND_GLIDE` | glide ratio at `AIRSPEED_CRUISE`, without wind. 0 switches this function off. Measure it: a value that is too high makes the landing short |
| `AUTOLAND_GL_MRG` | %, how much more height than necessary makes a landing reachable |
| `AUTOLAND_GL_FIN` | m, shortest straight way to the landing point |

The necessary height includes the way, the turns and the wind. The wind is the estimate of the
EKF. The pitch holds the airspeed.

- **A landing of the mission is reachable:** the aircraft glides to a final of this landing.
  It flies circles when it is too high. Message: `Glide to the landing: needs 140 of 249 m`.
- **It is not reachable:** the aircraft lands near its position, into the wind when the height permits the
  turn, else with less turn. Message: `Landing here, heading 302`. It looks again all the time, and
  takes the landing of the mission when the wind makes it reachable.
- Below 10 m the wings are always level. The flare is the one of `NAV_LAND`, with `LAND_FLARE_ALT`,
  `LAND_FLARE_SEC` and the rangefinder.
- It does not know the ground. Obstacles and slopes are not in the calculation.
- The touchdown can be far behind the landing point: the margin becomes distance. 45
  simulated landings had random positions and wind. 14 of them reached the landing, 135 to 731 m
  from its point, half of these less than 260 m.
- When the bus has power again the aircraft flies the landing of the mission with thrust.

## Stop of one motor

The driver finds the stop from the motor current in the status frames. Both motors get the same command
in the same air, so the live motor shows the current that the other one must have:

| The live motor has | The other motor is stopped when it has |
|---|---|
| 5 A or more | less than 2 A, or less than 20 % of the duty cycle of the live motor (it is blocked) |
| 15 A or more, when the other motor is as fast | the same. So it finds the loss of a propeller |

Four status frames in series must show this. In a calculated model of the motors with status frames at
50 Hz and some lost frames the driver finds the stop in 0.06 to 0.21 s. The loss of a propeller can need
0.5 s when the current has noise of 1 A.

With little throttle the air turns the propellers and the live motor also has no current. No thrust is
missing then, and the driver finds the stop when the throttle goes up: 0.07 to 0.2 s after it opens. After a
command of less than 3 % it can need 0.3 s. With a propeller 12x12E, 250 rpm for each volt, 44 V and 18.3
m/s the live motor has 5 A from 37 % of throttle (calculated). It then gives 2.4 N.

These are not a stop:

- a throttle command of zero, or a frame without a speed value
- a silent controller alone, see below
- two motors without current, for example when the battery is cut
- a command that is less than 90 % of the command of the other motor
- a command that falls faster than 25 % in 1 s, until the fall ends
- the first start after arming, for 1 s, because one motor can start later than the other
- a motor that stood still, for 1 s, when it has current. It can be in its start. So a motor that was blocked
  at low throttle needs 1 s after the throttle opens
- the time in which the live motor gets its speed back after it stood still or its controller was silent

The values fit motors with an idle current of less than 2 A. Use `SCHED_LOOP_RATE` 200. With 50 Hz a fast
move of the throttle has large steps, and in the model such steps at 40 m/s could look like a stop.

### A silent controller

Silence is no proof of a stop. With a cut CAN wire the controller obeys the PWM and its motor pulls. A
controller without power is also silent, but its motor is stopped. The current of the packs shows the difference:

rest = current of all packs - current of the live motor - current of the winch

| The live motor takes 8 A or more, and the rest is | Result |
|---|---|
| less than 25 % of the current of the live motor, in 4 status frames | the silent motor is stopped: `VESC: motor 1 (ID 1) stopped, no power`. The reaction is the one below |
| more than 60 % of it, in 25 status frames | message only: `VESC: motor 1 (ID 1) works with the PWM` |

With one good motor the rest has its current and the electronics. Without it the rest is only the electronics.

- The values count only with a steady throttle, because a controller needs 0.1 s to change to the PWM and then
  changes its duty cycle with 4 % in 20 ms.
- The sum of the packs must first show all sources: 10 good values while both controllers send and both
  motors together take 8 A. A pack that becomes silent can still give power, so after that the sum must show it again.
- In the calculated model the driver finds a dead controller in 0.32 s at full throttle and in 0.55 s at 70 %.
  When the throttle opens after the fault it needs 0.52 s from 50 % and 0.86 s from 0 %.

**What it does not find:**

- With less than about 55 % of throttle the live motor takes less than 8 A. The message is only `is silent` until
  the throttle opens. The thrust that is missing is then small.
- After a pack was lost without a word, or with a pack that gives power and is not on CAN, there is no result
  for a silent controller.
- A dead controller that starts again in flight does not end the state of a stopped motor.

### Reaction

The message is `VESC: motor 1 (ID 1) stopped`. With `MSTOP_BANK` more than 0 ArduPlane also
does this, for the throttle functions 73 (left) and 74 (right):

| | |
|---|---|
| line of the winch | free, see below |
| flaps | up, but not in a landing |
| throttle | the dead motor gets zero. The live motor starts with the limit `MSTOP_THR`. The limit goes down with 200 % each second when the ailerons or the rudder are near their end, and up with 30 % each second when they are not |
| rudder | `MSTOP_RUD` % for full throttle at `MSTOP_SPD`. It changes with (throttle)² and with (`MSTOP_SPD` / airspeed)² |
| roll and pitch | for `MSTOP_TIME`: `MSTOP_BANK` to the live side, and the pitch holds `MSTOP_SPD` |
| largest bank | `MSTOP_BANK_MAX`, until the disarm, in all modes with automatic throttle |
| mode | RTL, but not in a landing. A breach of the fence does not refuse this RTL |

The landing with one motor needs bit 2 of `LAND_OPTIONS`. The live motor stops at the start of the
flare, and then the ailerons need another trim. Without the bit the old trim stays below
`AIRSPEED_MIN`, and the aircraft touches the ground with one wing low.

In a mode where a pilot has the throttle only the line and the outputs of the dead motor
change. The state ends with the disarm.

**The line goes free always, except with a proof that nothing hangs on it.** The controller of the winch
must report now, and one of these two must be true.

The winch pulled a pack into its bay:

- The message was `Winch: pack 104 is in the bay`.
- No command for more line and no free line came after this.
- This pack carries the bus now, so its hooks hold it in the bay. The driver knows it by its serial number.

The line was not used:

- No command moved the line or made it free since the autopilot started. A command to reel in
  also ends this proof. It comes back only with a new start of the autopilot.
- The vehicle was armed on the ground: GPS with a 3D fix and less than 3 m/s, airspeed less than 8 m/s,
  and no start by the watchdog. A value that is missing is no proof.
- Since then the controller of the winch was never silent for 0.5 s, and the measured length stayed
  within 0.2 m of 0.

**The line must be in when the autopilot starts. The driver can not check this.** A pack that hangs on the
line at this time, on the ground and with a length of 0, is not found.

The measured length is no proof, because line that slips through the clutch is not in it. The
message `Winch: hook is in` is also no proof: a pack that touches the belly can stop the winch near
the length 0. So after a pickup without a pack the line also goes free when nothing hangs on it.

**When the change to RTL fails** the roll and pitch of the first part stay longer than `MSTOP_TIME`.
ArduPlane tries RTL again each second. This ends with the RTL, or when somebody changes the mode.
The message is `Motor stop: no RTL, flies straight, change mode`.

The autopilot does not limit the throttle to the power of the packs. The packs send their limit
to the motor controllers, which then reduce the current.

## Throttle before a pickup

A pack at the hook slows the aircraft before the speed controller can react.
`MAV_CMD_USER_2` gives full throttle for param1 seconds (0 is 2.5 s). Put it 0.5 s before
the catch, as a mission item or as a command. It is permitted on the port of a companion
computer. It ends by itself after `THR_OPEN_MAX` seconds at most. The next one is refused for 4
times the time of the last one. `THR_OPEN_MAX` 0 switches it off.

## Release of a pack

`MAV_CMD_USER_1`, as a command from the ground station or as a mission item:

| Field | Value |
|---|---|
| param1 | 0: the pack with the lowest charge. 1 to 99: the number of a battery. 100 to 119: the CAN ID of a pack |
| param2 | 21165 (0x52AD), so that no other command releases a pack |

The driver refuses it when the vehicle is armed and bit 0 of `VESC_OPTIONS` is not
set, when no other pack carries the bus, when the other packs can not carry the
load, and when a release is active. The ground station gets `FAILED` and a message
with the reason.

The load of this moment can be small, and the pickup needs full throttle. So in flight the other packs must also
report `VESC_PWR_FULL`: their current limits x the bus voltage. When the voltage is not known only
the load of this moment counts.

### The bay must be free

A released pack is gone when its frames stop for 1 s, because it has no power without its bay. Its latches can
stay closed. Then its seat contacts show it that it is still there, and it reports a fault after 1.5 s. Its latches
go back to the lock in 0.9 s, and then it goes back to work. It does not try again by itself. A pack also forgets a
release when its processor starts again. The vehicle must not pick up a pack for a bay that is not free:

1. A command for more line waits. Message: `Winch: waits for a free bay`. When the pack is gone the line goes
   out: `Winch: bay is free, line out`.
2. A pack that stays gets three tries, 2.4 s apart. The driver sends the two release frames again 0.5 s after the
   fault, and the latches open 0.9 s after it. The rules for the other packs are the same as for the first try. When
   they do not permit it, the try waits for 4 s at most. Message: `Pack 103: still in its bay, try 2 comes`.
3. After the third one: `Pack 103: release failed` and `No free bay: no line out, no pickup`. A command
   for more line is refused until the pack is gone, a new release starts or the vehicle is disarmed.
4. ArduPlane in AUTO then goes on at the tag `GUIDED_GA_TAG`, as after a go-around: `No pickup: mission goes
   on at tag 100`. It does this only when the tag comes later in the mission, and not in a landing. Without the tag
   the mission flies the pickup with the line in.
5. The low approach of a companion computer ends with `Go-around: no free bay` while the bay is not free.

A release of a mission that is refused has the same result as step 3. A mission must have
the time for three tries between the release and the pickup: 6.3 s (simulated) and the time for the line.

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
| 8 | the line is free: the motor has a current of 0 A, and the clutch opens |

A servo with `SERVOn_FUNCTION` 133 opens the clutch between the reel and the motor. Its `MAX` is
the open clutch, its `MIN` the closed one. It works also when the controller of the winch is silent. The
next other movement closes the clutch. It also closes 20 s after the command, when the line is off the reel. An open
clutch needs power for the servo against a spring, and a bus that starts again does not have this power.

With 0 the driver sends nothing. Then the timeout brake of the controller holds the line. Use 8
to let the line go.

Nothing moves after a start before a command comes. These end a movement, and then the
winch holds:

- The length of the command. Message: `Winch: holds, 12.0 m out`.
- The motor does not turn for 1 s: `Winch: stalled`. When the line comes in and less than
  3 m are out it is the full reel: `Winch: hook is in`, and the length is 0 again. A stall on the
  way in with 3 m or more, also below 0, is not the end: the winch holds for 3 s and pulls again, until the next command
  or the last length. The message comes one time.
- A pack comes on the bus when the line comes in: `Winch: pack 104 is in the bay`. The
  driver knows it from the first frame of the pack, and pulls 1 s more. The length is then 0 again.
  A pack that was on board before does not count, also when it was silent and comes back. The
  driver keeps the serial numbers of all packs that it heard. A released pack goes off this list, and
  arming removes the packs that are not there. A pack in a bay that never sent a frame
  is not on the list.
- The motor turned in `VESC_WN_LENGTH` + 10 m more than out.
- The controller is silent for 0.5 s: `Winch: no signal, stopped`. The same when the main
  loop of the autopilot stops.

The length comes from the tachometer. It starts at 0, so the line must be in when the
autopilot starts.

**The tachometer is on the motor side of the clutch, so the length does not have the line that
slips.** After a catch more line is out than the length says, and the length can be 0 or
negative with a pack on the line. The next `hook is in` or `pack 104 is in the bay` sets it to 0
again. When the winch stalls below -3 m the error stays. From a negative length not more than
`VESC_WN_LENGTH` goes out.

`WINCH_STATUS` and the log message `VWIN` have the state, the length, the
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

- **Backup battery of the electronics:** `BATT5_MONITOR` 3 measures its voltage at an analog pin. ArduPilot
  does not arm when it is below `BATT5_ARM_VOLT`, also with 0 V. In flight it gives only a message:
  `Battery 5 is low` below `BATT5_LOW_VOLT`, and `Battery 5 is missing` after 5 s with less than 10 % of it. This needs
  a `BATT5_LOW_VOLT` of more than 0. With a DroneCAN battery monitor use 8 and `BATT5_SERIAL_NUM`.
- **Two rates for the PWM outputs:** `SERVO_FAST_MASK` and `SERVO_FAST_RATE` give digital servos a fast
  rate, and `SERVO_RATE` stays 50 Hz for the motor controllers. Outputs with the same timer
  always have the same rate. On a Pixhawk 6C these are 1 and 2, 3 and 4, 5 to 8, 9 to 12, 13
  and 14, 15 and 16.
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
  | `MAV_CMD_USER_2` | full throttle before a pickup, only in AUTO and GUIDED |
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
- **Flaps for a pickup:** `FLAP_1_SPEED` 19 and `FLAP_1_PERCNT` set them from the airspeed that is
  requested, not from the measured one. The companion computer asks for 18.0 or 18.3 m/s, and the
  flaps go down with `FLAP_SLEWRATE`. They go up with each end of the approach: the change to AUTO, a
  go-around, a failsafe, or a mode that a person selects, because each of them starts with
  `AIRSPEED_CRUISE`. The stop of a motor also raises them. So the aircraft never flies slowly without
  flaps because the winch has another state. `FLAP_1_SPEED` 0 switches this off. A mission that
  flies the pickup itself uses `DO_CHANGE_SPEED`.
- **Speed in GUIDED:** each change of the mode clears the speed. GUIDED starts with
  `AIRSPEED_CRUISE`, so the companion computer must ask for its speed each time, and again
  until the answer is `ACCEPTED`. ArduPlane also accepts the speed while it does not use the
  airspeed sensor, but then it does not hold it. AUTO also starts with `AIRSPEED_CRUISE`. A
  `DO_CHANGE_SPEED` that the mission had before GUIDED does not come back: put one after the
  tag when the mission needs another speed.

## Tests

    libraries/AP_Rust/vesc-core: cargo test
    ./waf --targets tests/test_vesc
    Tools/autotest/autotest.py build.Plane test.Plane.VESCBus test.Plane.VESCWinch test.Plane.VESCPickupBay
    Tools/autotest/autotest.py test.Plane.VESCPowerLoss test.Plane.VESCGlideLanding
    Tools/autotest/autotest.py test.Plane.VESCMotorStop test.Plane.VESCOpenThrottle test.Plane.VESCPackHeat
    Tools/autotest/autotest.py test.Plane.BackupBattery test.Plane.GCSLinkLost
    Tools/autotest/autotest.py test.Plane.CompanionPort test.Plane.GuidedGoAround
    libraries/AP_Rust/check-object.py ap_vesc_rust.o

The last one reads the object of a ChibiOS build (`build/<board>/rust`). It checks
that no function can panic or call itself, and gives the largest stack.
