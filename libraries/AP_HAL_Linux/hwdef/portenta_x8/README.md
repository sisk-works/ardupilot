# Portenta X8 flight controller

A carrier board for the Arduino Portenta X8 (i.MX 8M Mini, 4 x Cortex-A53) with
an IO processor (STM32G4). Linux needs a PREEMPT_RT kernel. The IO processor
makes the servo pulses, reads the RC receiver and flies the aircraft when the
autopilot stops.

## Devices

| Function | Device |
|---|---|
| IMU 1, ICM-45686 | `/dev/spidev0.0`, 16 MHz |
| IMU 2, ICM-42688-P | `/dev/spidev1.0`, 16 MHz |
| IO processor | `/dev/spidev1.1`, 20 MHz, one 96-byte frame each ms |
| IMU 3 and barometer 2 | on the IO processor, the data is in its frames |
| Barometer 1, BMP581 | `/dev/i2c-2`, address 0x47 |
| Magnetometer, MMC5983MA | `/dev/i2c-2`, address 0x30 |
| External sensors | `/dev/i2c-3` |
| CAN 1, DroneCAN, 1 Mbit/s | `can0` |
| CAN 2, motor controllers, 500 kbit/s | `can1` |

The operating system sets up the CAN interfaces, bit rate included. The program
uses no GPIO line: the IO processor has the safety switch and the LEDs, and the
IMU driver reads the FIFO of the chip at a fixed rate, so it needs no
data-ready interrupt.

The rotations in `hwdef.dat` come from the data sheet figures. Check them on the
first board: move it by hand and look at the signs.

## Serial ports

| Port | Use | Device |
|---|---|---|
| SERIAL0 | MAVLink on the network | `udpin:0.0.0.0:14550` |
| SERIAL1 | TELEM1, RTS/CTS | `/dev/ttymxc1` |
| SERIAL2 | TELEM2, RTS/CTS | USB serial converter, port 1 |
| SERIAL3 | GNSS1 | `/dev/ttymxc3` |
| SERIAL4 | GNSS2 | USB serial converter, port 0 |
| SERIAL5, SERIAL6 | free | USB serial converter, ports 2 and 3 |

`BRD_SER1_RTSCTS` = 1 and `BRD_SER2_RTSCTS` = 1 switch on the flow control of
TELEM1 and TELEM2. The default is 0: a radio without these pins would get no
data.

The ports are options of the program, so another order needs no new build. Use
udev names for the ports of the USB converter:

    arduplane --cpu-affinity 2-3 \
        --serial0 udpin:0.0.0.0:14550 --serial1 /dev/ttymxc1 --serial2 /dev/telem2 \
        --serial3 /dev/ttymxc3 --serial4 /dev/gnss2 --serial5 /dev/spare1 --serial6 /dev/spare2 \
        --storage-directory DIR --terrain-directory DIR --log-directory DIR

Without options the files are in `/var/lib/ardupilot`. Put the storage on the
internal memory and the logs on the SD card.

## Build

    ./waf configure --board portenta_x8
    ./waf plane

The build needs cargo and the target `aarch64-unknown-linux-gnu`
(`rustup target add aarch64-unknown-linux-gnu`). It uses no network. The Rust
code is in `libraries/AP_Rust`: `no_std`, no heap, no panic path with
an unwind. Other Linux boards get the same code with
`./waf configure --board NAME --enable-linux-rust`. Without this option nothing
of it is in the program.

`libraries/AP_Rust/copy-crates.py --verify` checks that the crates with a home in other
repositories are not changed here.

## Real time

| Thread | Priority (SCHED_FIFO) |
|---|---|
| link to the IO processor | 16 |
| timer | 15 |
| SPI and I2C sensors | 14 |
| serial ports, network, RC input | 13 |
| main loop | 12 |
| IO: logs, parameters | 10 |

- The program needs the right to use SCHED_FIFO and to lock its memory: start it
  as root, or with `LimitRTPRIO=` and `LimitMEMLOCK=infinity`.
- The interrupt threads of SPI, I2C, CAN and UART must have a higher priority
  than 16.
- `--cpu-affinity 2-3` keeps all threads on these two cores. Isolate them from
  other programs.
- The log has the message `RTL` each second for each loop (runs, longest and mean delay of
  a start, longest run, lost periods) and `RTM` (page faults, resident memory).
  `@SYS/timers.txt` on MAVLink FTP has the same numbers since the start.

## Sign of life

The main loop adds 1 to a counter in `/run/ardupilot/heartbeat` after each run
that took less than 100 ms. A watchdog program reads the file. The folder must
exist before the start, else there is no file. With `NOTIFY_SOCKET` the program also
sends `READY=1` and `WATCHDOG=1` to systemd, 5 times a second at the most, and
only when the counter moved.

A calibration on the ground stops the main loop for some seconds.

## IO processor

- The thread of the link sends no frame when the main loop did not run for
  100 ms, so a main loop that hangs also starts the backup control.
- After a start of the IO processor the safety is on: no servo pulses. The safety
  switch or a ground station switches it off.
- When the link is lost, RC input is lost too and the RC failsafe acts.
- Analog pins for `BATT_VOLT_PIN`, all in volt (`BATT_VOLT_MULT` = 1): 0 main
  input, 1 backup input, 2 board 5 V, 3 servo rail.
- The IO processor has a heater for its IMU: `BRD_HEAT_TARG`, 45 °C.

## Backup control

`BKUP_ENABLE` = 1 permits the IO processor to fly when it was armed and gets no
frame for 50 ms. With RC the pilot moves the surfaces directly. Without RC the
wings stay level, the pitch is `BKUP_PITCH` and the motors stop.

The settings are copied to the IO processor while the aircraft is not armed:
functions, limits, trim and direction of SERVO1 to SERVO16, the RC channels, the
IDs of the motors, and the parameters `BKUP_*`. The arming check fails while the
copy is not complete.

After a restart in flight the autopilot is not armed, and the backup control
continues. It ends 1 s after the autopilot is armed again. Until then the
autopilot sends no motor commands, so there are never two senders.

A normal stop of the program (SIGTERM) in flight also starts the backup control.

## Motors and battery packs on CAN 2

`AP_VESCCAN` commands motor controllers with the VESC protocol. Set
`CAN_D2_PROTOCOL` = 15 (this is the default here) and:

| Parameter | Value |
|---|---|
| `VESC_BM` | mask of the servo outputs that are VESC motors |
| `VESC_ID` | CAN ID of the first motor, the others follow |
| `VESC_MODE` | 0 duty, 1 current, 3 ERPM, 10 part of the maximum current |
| `VESC_SCALE` | A or ERPM at full throttle for modes 1 and 3 |
| `VESC_RATE` | commands each second. The controllers stop without commands, so keep the time limit in the controller above 3 periods |
| `VESC_POLES` | motor poles, for the RPM in the telemetry |
| `VESC_RV` | mask of motors that turn in both directions |

In the controllers switch on the CAN status messages 1, 4 and 5.

`BATT_MONITOR` = 33 reads battery packs that send VESC BMS frames.
`BATT_SERIAL_NUM` is the CAN ID of the pack (100 or more), or -1 for the sum of
all packs.

`MAV_CMD_USER_1` with param1 = CAN ID of the pack and param2 = 21165 (0x52AD)
switches a pack off so that a person can remove it. The program refuses it when
the aircraft is armed (`VESC_OPTIONS` bit 0 changes this) and when no other pack
carries the load. It sends two frames with a pause between them, and reports the
result.

## Tests

    ./waf configure --board portenta_x8 --toolchain native
    ./waf --targets bin/arduplane,tests/test_rust,examples/RTBench
    (cd libraries/AP_Rust && cargo test)

- `tests/test_rust`: C interface, link frames, VESC frames, battery packs.
- `examples/RTBench`: locks, waits, periodic threads, CAN and SPI of the HAL.
  Run it as root on the board.
- `libraries/AP_Rust/fake-hw` is a library for `LD_PRELOAD` that has the sensors and the CAN
  interfaces of the board, so that the program runs on a PC. `FAKE_HW_IO` is the
  socket of an IO processor emulator (96 bytes in, 96 bytes out), `FAKE_HW_CAN`
  a folder for the CAN buses.
