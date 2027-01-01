#!/usr/bin/env python3
'''
small simulation of VESC motor controllers and battery packs on the multicast
CAN bus of SITL, for the driver AP_VESCCAN

It runs on the simulation time that SITL sends, and with --sim-periph-lockstep
SITL waits for it. Commands come as lines on the standard input:

  pack ID SERIAL [SOC [TEMP]]  a pack goes into its dock and then carries the bus
  remove ID                 the pack is gone, without a word
  set ID KEY VALUE          soc (0 to 1), max (A), fault (0 or 1), deaf (0 or 1),
                            stuck (1: its latches do not open), mute (1: it sends no voltage),
                            temp (C, the warmest cell: above 40 it is not ready, from 65 it is hot), board (C),
                            blind (1: no cell data, so it is not ready and hot)
  volts VOLT                voltage of the bus
  cut 0|1                   the CAN cable between the autopilot and all nodes is cut
  motor ID                  a motor controller has power
  motor-off ID              it has no power: no current and no frames
  motor-cut ID 0|1          its CAN wires are cut. It goes to the PWM, and the motor works
  motor-stop ID 0|1         the controller is off: no current, the air turns the propeller
  motor-speed ID 0|1        the controller reports the speed. 0: it reports zero
  motor-fault ID CODE
  winch ID STEPS            the motor controller of a winch has power, the line is in
  winch-snag METRES         the line does not come in more than this. "none" removes it
  winch-catch ID SERIAL SOC [TEMP]
                            a pack hangs on the hook, 2 m of its line go on the reel
  winch-slip METRES         more line is out, it slipped through the clutch: the tachometer does not see it
  winch-off
  backup VOLT               a power board on the next bus reports its battery with DroneCAN
  backup-off
  status                    prints one line with JSON

AP_FLAKE8_CLEAN
'''

import argparse
import json
import math
import os
import select
import socket
import struct
import subprocess
import sys

STATE_ADDRESS = ('239.255.145.51', 20721)
CAN_ADDRESS = ('239.65.82.%u', 57732)
MAGIC = 0x2934
EXTENDED = 0x80000000
CHANNELS = 32

# commands of the VESC firmware
SET_RPM, SET_HANDBRAKE, CURRENT_LIMITS = 3, 12, 21
SET_DUTY, SET_CURRENT, SHORT_BUFFER, STATUS, SET_CURRENT_REL, STATUS_4, STATUS_5 = 0, 1, 8, 9, 10, 16, 27
V_TOT, I_IN, V_CELL, TEMPS, SOC_SOH_TEMP_STAT = 38, 39, 41, 43, 45
SHARE, RELEASE = 200, 201
RELEASE_KEY = b'\x52\xAD'
ASK_FAULT = b'\x00\x32\x00\x00\x80\x00'

# message of DroneCAN: uavcan.equipment.power.BatteryInfo
BATTERY_INFO, BATTERY_INFO_SIGNATURE = 1092, 0x249C26548A711966
BACKUP_NODE, BACKUP_BATTERY = 42, 9

CHECK, MATCH, SHARING, LEAVE, RELEASED, FAULT = 1, 3, 4, 5, 6, 7
CELLS = 14


def crc16(data):
    '''crc16_ccitt() of AP_Math'''
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = (crc << 1 ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return crc


class Pack:
    '''a battery pack with 14 cells'''
    LEAVING, NOT_READY, HOT = 0x80, 0x40, 0x20      # bits in the state byte

    def __init__(self, id, serial, soc=0.8, temp=25.0):
        self.id = id
        self.serial = serial
        self.soc = soc
        self.temp = temp        # C, the warmest cell
        self.board = 30.0       # C
        self.blind = False
        self.max = 89.0
        self.state = CHECK
        self.age_ms = 0
        self.fault = False
        self.deaf = False
        self.stuck = False
        self.back_ms = None         # time since a release that did not open: the shaft goes back to the lock
        self.frame_ms = None        # time since the last release frame
        self.opens = False          # the release is complete
        self.mute = False
        self.amps = 0.0

    def step(self):
        '''one millisecond'''
        self.age_ms += 1
        if self.frame_ms is not None:
            self.frame_ms += 1
            if self.frame_ms > 1000 and self.state != RELEASED:
                self.frame_ms = None    # no second frame, or the latches did not start: it forgets the release
                self.opens = False
                if self.state == LEAVE:
                    self.state = SHARING
        if self.back_ms is not None:
            self.back_ms += 1
            if self.opens and self.back_ms >= 900:
                self.back_ms = None
                self.state = RELEASED
                self.age_ms = 0
            elif self.back_ms >= 900 and self.frame_ms is None:
                self.back_ms = None
                self.age_ms = 0         # CHECK: it goes back to work
            elif self.back_ms >= 20:
                self.state = CHECK
        elif self.stuck and self.state == RELEASED and self.age_ms > 1500:
            self.state = FAULT      # its seat contacts are closed
            self.back_ms = 0
            self.frame_ms = None
            self.opens = False
        elif self.fault:
            self.state = FAULT
        elif self.state == FAULT:
            self.state = CHECK
            self.age_ms = 0
        elif self.state == CHECK and self.age_ms > 200:
            self.state = MATCH
        elif self.state == MATCH and self.age_ms > 600:
            self.state = SHARING

    def on_release(self, data):
        '''the first frame takes it off the bus, the second one opens the latches'''
        if data != RELEASE_KEY or self.deaf or self.back_ms is not None and self.back_ms < 10:
            return
        if self.state != SHARING and self.frame_ms is not None and self.frame_ms >= 20:
            self.opens = True
        self.frame_ms = 0
        if self.state == SHARING:
            self.state = LEAVE
            self.age_ms = 0
        elif self.state == LEAVE and self.opens:
            self.state = RELEASED
            self.age_ms = 0

    def volts(self):
        '''voltage of the cells'''
        return CELLS * (3.3 + 0.9 * self.soc)

    def frames(self, ms, volts):
        '''frames of this millisecond'''
        if ms % 10 == self.id % 10:
            state = self.state
            state |= self.LEAVING if self.state in (LEAVE, RELEASED) else 0
            state |= self.NOT_READY if self.blind or self.temp > 40 else 0
            state |= self.HOT if self.blind or self.temp >= 65 else 0
            amps = self.amps if self.state == SHARING else 0
            serial = struct.pack('>I', self.serial)[1:]
            yield SHARE, struct.pack('>hH', round(amps * 100), round(self.max * 100)) + serial + bytes([state])
        if ms % 200 == self.id:
            cell = round(1000 * self.volts() / CELLS)
            if not self.mute:
                yield V_TOT, struct.pack('>ff', self.volts(), volts)
            yield I_IN, struct.pack('>ff', self.amps, self.amps)
            yield SOC_SOH_TEMP_STAT, struct.pack('>hhBBbB', cell, cell, round(self.soc * 255), 255,
                                                 round(max(self.temp, self.board)), 0)
            for first in range(0, CELLS, 3):
                n = min(3, CELLS - first)
                yield V_CELL, struct.pack('>BB%uh' % n, first, CELLS, *[cell] * n)
        if ms % 1000 == 300 + self.id:
            # three sensors at the cells and one on the board
            temps = [round(100 * t) for t in (self.temp - 3, self.temp, self.temp - 1, self.board)]
            yield TEMPS, struct.pack('>BB3h', 0, 4, *temps[:3])
            yield TEMPS, struct.pack('>BBh', 3, 4, temps[3])


class Motor:
    '''a motor controller with a motor of 250 rpm for each volt and a propeller 12x12E. The model is the one of the
    tests in libraries/AP_Rust/vesc-core/src/stop.rs. The current of a VESC is the amplitude in one phase, its
    duty cycle is the voltage between two phases'''
    COMMANDS = SET_DUTY, SET_CURRENT, SET_CURRENT_REL
    POLE_PAIRS = 7
    RPM_V = 250
    FOC = 0.866             # factor between one phase and two phases
    OHM = 0.076 * FOC
    NM_A = FOC * 9.549 / RPM_V
    IDLE = 1 / FOC          # A
    INERTIA = 2.2e-4        # kg m^2, estimate
    LIMIT, BRAKE, INPUT = 40, 10, 24    # A, the input is the current from the battery

    def __init__(self, id):
        self.id = id
        self.fault = 0
        self.duty = 0.0         # command
        self.rpm = 0.0
        self.current = 0.0
        self.real_duty = 0.0
        self.stopped = False
        self.has_speed = True
        self.cut = False
        self.cut_ms = 0
        self.pwm = 0.0          # throttle on the PWM
        self.age_ms = 0
        self.commands = 0

    def step(self, volts, wind):
        '''one millisecond'''
        self.age_ms += 1
        self.cut_ms = self.cut_ms + 1 if self.cut else 0
        if self.cut_ms > 120:
            # the script of the controller: 4 % with each pulse of 50 in 1 s
            self.duty += min(max(self.pwm - self.duty, -0.002), 0.002)
        elif self.age_ms > 500:
            self.duty = 0.0
        # V, the voltage that the motor makes
        emf = self.rpm / self.RPM_V
        if self.stopped or self.duty == 0:
            self.current = 0.0
        else:
            self.current = min(max((abs(self.duty) * volts - emf) / self.OHM, -self.BRAKE), self.LIMIT,
                               self.INPUT / self.FOC / max(self.real_duty, 0.05))
        # a controller that is off reports the voltage of the turning motor
        self.real_duty = (emf + self.current * self.OHM) / volts if volts > 0 else 0.0
        turns = self.rpm / 60
        advance = wind / 0.305
        # linear fits of the table of APC
        load = 1.225 * 0.305**5 / math.tau * turns * min(
            0.059 * turns + 0.042 * advance, 0.080 * turns, 0.190 * turns - 0.151 * advance)
        torque = (self.current - self.IDLE * min(self.rpm / 100, 1)) * self.NM_A - load
        self.rpm = max(self.rpm + torque / self.INERTIA * 9.549 / 1000, 0.0)

    def on_command(self, command, data):
        '''each command has one number'''
        value, = struct.unpack('>i', data[:4])
        self.pwm = 0.0 if command == SET_CURRENT else value / 1e5
        if not self.cut:
            self.duty = self.pwm
        self.age_ms = 0
        self.commands += 1

    def amps(self):
        '''current from the battery'''
        return self.FOC * self.current * self.real_duty

    def frames(self, ms, volts):
        '''frames of this millisecond'''
        if ms % 20 == self.id % 20 and not self.cut:
            erpm = round(self.POLE_PAIRS * self.rpm) if self.has_speed else 0
            yield STATUS, struct.pack('>ihh', erpm, round(10 * self.current), round(1000 * self.real_duty))
            yield STATUS_4, struct.pack('>hhhh', 415, 523, round(10 * self.amps()), 0)
            yield STATUS_5, struct.pack('>ihh', 0, round(10 * volts), 0)


class Winch(Motor):
    '''a motor controller with a reel. line is in m, positive is out'''
    COMMANDS = SET_RPM, SET_HANDBRAKE, CURRENT_LIMITS, SET_CURRENT
    TIMEOUT_MS = 1000       # setting of the controller: then it brakes
    NEWTON_FOR_AMP = 4
    PACK_LINE = 2.0
    WEIGHT, SEAT = 42, 134  # N, a pack on the line, and into its bay

    def __init__(self, id, steps):
        super().__init__(id)
        self.steps = steps
        self.line = 0.0
        self.speed = 0.0
        self.want = 0.0
        self.limit = 0.0
        self.top_speed = 0.0
        self.snag = None
        self.catch = None
        self.slip = 0.0         # line that is out and not in the tachometer
        self.free = False       # the last command was zero current

    def step(self, volts, wind):
        '''one millisecond'''
        self.age_ms += 1
        if self.age_ms > self.TIMEOUT_MS:
            self.want = 0.0
        self.speed += min(max(self.want - self.speed, -0.005), 0.005)
        line = self.line + self.speed / 1000
        stop = self.snag if self.snag is not None else -self.slip if self.catch is None else -self.slip - self.PACK_LINE
        force = self.limit * self.NEWTON_FOR_AMP
        if self.catch is not None and self.speed < 0 and force < self.WEIGHT:
            stop = self.line
        elif self.catch is not None and force < self.SEAT:
            stop = max(stop, 0.1 - self.slip - self.PACK_LINE)
        if self.speed < 0 and line < stop:
            line = max(stop, min(line, self.line))
            self.speed = 0.0
        self.line = line
        self.top_speed = max(self.top_speed, abs(self.speed))

    def seated(self):
        '''ID, serial number and charge of the pack that is in the bay now'''
        if self.catch is None or self.line > 0.05 - self.slip - self.PACK_LINE:
            return None
        pack, self.catch = self.catch, None
        self.snag = self.line       # the latches hold it
        return pack

    def on_command(self, command, data):
        '''each command has one number, the limits have two'''
        if command == CURRENT_LIMITS:
            self.limit = struct.unpack('>ii', data)[1] / 1000
            return
        value, = struct.unpack('>i', data)
        self.free = command == SET_CURRENT and value == 0
        self.want = value / self.steps / 10 if command == SET_RPM else 0.0
        self.age_ms = 0
        self.commands += 1

    def amps(self):
        '''current from the battery'''
        return 0.75 * abs(self.speed)

    def frames(self, ms, volts):
        '''frames of this millisecond'''
        if ms % 20 == self.id % 20:
            stalled = self.want != 0 and self.speed == 0
            amps = self.limit if stalled else 10
            yield STATUS, struct.pack('>ihh', round(self.speed * self.steps * 10), round(10 * amps), 0)
            yield STATUS_4, struct.pack('>hhhh', 300, 350, round(10 * self.amps()), 0)
            yield STATUS_5, struct.pack('>ihh', round(self.line * self.steps), round(10 * volts), 0)


def battery_info(volt, transfer):
    '''frames of one BatteryInfo: 4 cells, 40 Wh, half full'''
    data = struct.pack('<7e', 298.0, volt, 0.0, 0.0, 20.0, 40.0, 0.0)
    # no flags, health 100 %, charge 50 %, deviation 0 %
    data += (100 << 14 | 50 << 7).to_bytes(4, 'big')
    data += struct.pack('<BI', BACKUP_BATTERY, 0) + b'backup'
    data = struct.pack('<H', crc16(struct.pack('<Q', BATTERY_INFO_SIGNATURE) + data)) + data
    chunks = [data[i:i+7] for i in range(0, len(data), 7)]
    for i, chunk in enumerate(chunks):
        tail = 0x80 * (i == 0) | 0x40 * (i == len(chunks) - 1) | 0x20 * (i % 2) | transfer % 32
        yield chunk + bytes([tail])


class Bus:
    '''all nodes and the sockets'''
    def __init__(self, number):
        self.packs = {}
        self.motors = {}
        self.winch = None
        self.backup = None      # V
        self.volts = 56.0
        self.airspeed = 0.0     # m/s
        self.cut = False
        self.ms = None
        self.wrong = 0
        interface = os.environ.get('SITL_MULTICAST_IF_ADDR') or '0.0.0.0'
        port = int(os.environ.get('SITL_CAN_MCAST_PORT') or CAN_ADDRESS[1])
        self.can_address = (CAN_ADDRESS[0] % number, port)
        self.dronecan_address = (CAN_ADDRESS[0] % (number + 1), port)
        self.can_rx = self.listen(self.can_address, interface)
        state_port = int(os.environ.get('SITL_MCAST_STATE_PORT') or STATE_ADDRESS[1])
        self.state_rx = self.listen((STATE_ADDRESS[0], state_port), interface)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if interface != '0.0.0.0':
            self.tx.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(interface))
        self.tx.bind(('', 0))
        self.port = self.tx.getsockname()[1]

    @staticmethod
    def listen(address, interface):
        '''socket for a multicast address'''
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, 'SO_REUSEPORT'):
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        s.bind(address)
        s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, socket.inet_aton(address[0]) + socket.inet_aton(interface))
        s.setblocking(False)
        return s

    def send(self, command, id, data):
        '''one CAN frame'''
        if self.cut:
            return
        self.send_to(self.can_address, command << 8 | id, data)

    def send_to(self, address, eid, data):
        '''one CAN frame on one of the buses'''
        body = struct.pack('<HI', 0, EXTENDED | eid) + data
        self.tx.sendto(struct.pack('<HH', MAGIC, crc16(body)) + body, address)

    def receive(self):
        '''frames of the autopilot'''
        while True:
            try:
                packet, source = self.can_rx.recvfrom(100)
            except BlockingIOError:
                return
            if source[1] == self.port or self.cut:
                continue
            magic, crc, _, eid = struct.unpack('<HHHI', packet[:10])
            if magic != MAGIC or crc != crc16(packet[4:]) or not eid & EXTENDED:
                self.wrong += 1
                continue
            command, id, data = eid >> 8 & 0xFF, eid & 0xFF, packet[10:]
            node = self.controller(id)
            if command == RELEASE and id in self.packs:
                self.packs[id].on_release(data)
            elif node is None:
                continue
            elif command in node.COMMANDS:
                node.on_command(command, data)
            elif command == SHORT_BUFFER and data[1:] == ASK_FAULT:
                self.send(SHORT_BUFFER, data[0], bytes([id, 1]) + ASK_FAULT[1:] + bytes([node.fault]))

    def controller(self, id):
        '''the motor controller with this ID'''
        return self.winch if self.winch is not None and self.winch.id == id else self.motors.get(id)

    def step(self):
        '''one millisecond'''
        controllers = list(self.motors.values()) + [self.winch] * (self.winch is not None)
        nodes = list(self.packs.values()) + controllers
        amps = 2 + sum(m.amps() for m in controllers)
        for c in controllers:
            c.step(self.volts, self.airspeed)
        for p in self.packs.values():
            p.step()
        pack = self.winch.seated() if self.winch is not None else None
        if pack is not None:
            self.packs[pack[0]] = Pack(*pack)
        sharing = [p for p in self.packs.values() if p.state == SHARING]
        for p in self.packs.values():
            p.amps = amps / len(sharing) if p in sharing else 0
        for node in nodes:
            for command, data in node.frames(self.ms, self.volts):
                self.send(command, node.id, data)
        if self.backup is not None and self.ms % 500 == 0:
            for data in battery_info(self.backup, self.ms // 500):
                self.send_to(self.dronecan_address, 20 << 24 | BATTERY_INFO << 8 | BACKUP_NODE, data)

    def on_state(self):
        '''the simulation made a step. The answer lets it go on'''
        while True:
            try:
                packet, source = self.state_rx.recvfrom(2000)
            except BlockingIOError:
                return
            time_us, = struct.unpack('<Q', packet[:8])
            # struct sitl_fdm
            self.airspeed = max(struct.unpack_from('<d', packet, 176)[0], 0.0)
            ms = time_us // 1000
            if self.ms is None or not 0 <= ms - self.ms < 1000:
                self.ms = ms    # SITL started again
            self.receive()
            while self.ms < ms:
                self.ms += 1
                self.step()
            self.tx.sendto(struct.pack('<Q%uf' % CHANNELS, time_us, *[math.nan] * CHANNELS), source)

    def command(self, line):
        '''one line of the standard input'''
        name, *args = line.split()
        id = int(args[0]) if args and args[0].isdigit() else 0
        if name == 'pack':
            self.packs[id] = Pack(id, int(args[1]), *[float(a) for a in args[2:]])
        elif name == 'remove':
            self.packs.pop(id)
        elif name == 'set' and args[1] in ('soc', 'max', 'temp', 'board'):
            setattr(self.packs[id], args[1], float(args[2]))
        elif name == 'set' and args[1] in ('fault', 'deaf', 'stuck', 'mute', 'blind'):
            setattr(self.packs[id], args[1], args[2] != '0')
        elif name == 'volts':
            self.volts = float(args[0])
        elif name == 'cut':
            self.cut = args[0] != '0'
        elif name == 'motor-stop':
            self.motors[id].stopped = args[1] != '0'
        elif name == 'motor-cut':
            self.motors[id].cut = args[1] != '0'
        elif name == 'motor-speed':
            self.motors[id].has_speed = args[1] != '0'
        elif name == 'motor':
            self.motors[id] = Motor(id)
        elif name == 'motor-off':
            self.motors.pop(id)
        elif name == 'motor-fault':
            self.controller(id).fault = int(args[1])
        elif name == 'winch':
            self.winch = Winch(id, float(args[1]))
        elif name == 'winch-snag':
            self.winch.snag = None if args[0] == 'none' else float(args[0])
        elif name == 'winch-catch':
            self.winch.snag = None
            self.winch.catch = (id, int(args[1]), *[float(a) for a in args[2:]])
        elif name == 'winch-slip':
            self.winch.slip = float(args[0])
        elif name == 'winch-off':
            self.winch = None
        elif name == 'backup':
            self.backup = float(args[0])
        elif name == 'backup-off':
            self.backup = None
        elif name == 'status':
            print(json.dumps({
                'ms': self.ms,
                'airspeed': self.airspeed,
                'wrong': self.wrong,
                'packs': {p.id: p.__dict__ for p in self.packs.values()},
                'motors': {m.id: m.__dict__ for m in self.motors.values()},
                'winch': None if self.winch is None else self.winch.__dict__,
            }), flush=True)
        else:
            raise ValueError('unknown command: %s' % line)

    def run(self):
        '''until the standard input ends'''
        text = b''
        while True:
            ready, _, _ = select.select([self.can_rx, self.state_rx, sys.stdin], [], [])
            if sys.stdin in ready:
                new = os.read(sys.stdin.fileno(), 4096)
                if not new:
                    return
                *lines, text = (text + new).split(b'\n')
                for line in lines:
                    self.command(line.decode())
            self.receive()
            self.on_state()


class Process:
    '''the simulation as a child process, for a test'''
    def __init__(self, number=0):
        self.child = subprocess.Popen([sys.executable, os.path.abspath(__file__), '--bus', str(number)],
                                      stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def command(self, *words):
        '''see the text at the start of this file'''
        self.child.stdin.write(' '.join(str(w) for w in words) + '\n')
        self.child.stdin.flush()

    def status(self):
        '''state of all nodes'''
        self.command('status')
        return json.loads(self.child.stdout.readline())

    def close(self):
        '''the child stops when its input ends'''
        self.child.stdin.close()
        self.child.wait(timeout=10)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--bus', type=int, default=0, help='number of the CAN bus, from 0')
    Bus(parser.parse_args().bus).run()
