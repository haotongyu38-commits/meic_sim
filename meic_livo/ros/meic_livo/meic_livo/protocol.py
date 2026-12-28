"""MEIC v2, little-endian framed UART, no end delimiter."""
from binascii import crc_hqx
from collections import deque
from enum import IntEnum
import math
import secrets
from struct import Struct
from typing import NamedTuple

SOF = b"MEIC"
VERSION, CONTROL, STATUS = 2, 0x01, 0x81
HEADER, CRC = Struct("<BBHH"), Struct("<H")
PAYLOAD = {CONTROL: Struct("<IhhBB"), STATUS: Struct("<BBIiBHH")}
CONTROL_TOOL = 0x02  # opt-in simulation endpoint only
PAYLOAD[CONTROL_TOOL] = Struct("<IhhBBBBB")
ENABLE, BRAKE, REQUEST, EXECUTE, KEEP_HEADING, TERRAIN = 1, 2, 4, 8, 16, 32
READY, ESTOP, HOLDING, BRAKE_OK, LIFT_UP_OK, LIFT_DOWN_OK = 1, 2, 4, 8, 16, 32
IDLE, RUNNING, SUCCEEDED, FAILED = range(4)


class Flag(IntEnum):
    STOP = 0
    DRIVE = 1
    STAIRS = 2
    LEDGE = 3
    RAMP_UP = 4
    RAMP_DOWN = 5
    TURN_LEFT = 6
    TURN_RIGHT = 7
    ACQUIRE = 8
    PLACE = 9
    STAIRS_DOWN = 10
    LEDGE_DOWN = 11


TURNS = {Flag.TURN_LEFT, Flag.TURN_RIGHT}
DESCENTS = {Flag.STAIRS_DOWN, Flag.LEDGE_DOWN}
CLIMBS = {Flag.STAIRS, Flag.LEDGE} | DESCENTS
ACTIONS = CLIMBS | {Flag.ACQUIRE, Flag.PLACE}
RAMPS = {Flag.RAMP_UP, Flag.RAMP_DOWN}


def newer(a, b):
    return b is None or 0 < ((a-b) & 0xffff) < 0x8000


class Drive(NamedTuple):
    vx: float = 0.
    vy: float = 0.
    flag: Flag = Flag.STOP

    def wire(self, seq, task=0, running=False):
        flag = Flag(self.flag)
        moving = self.vx != 0 or self.vy != 0
        if (not math.isfinite(math.hypot(self.vx, self.vy))
                or (moving and flag not in RAMPS | CLIMBS | {Flag.DRIVE})
                or (flag in CLIMBS and (not 0 <= self.vx <= .16 or abs(self.vy) > .035))
                or (flag in RAMPS and (not 0 <= self.vx <= .36 or abs(self.vy) > .10))
                or max(abs(self.vx), abs(self.vy)) > 10.
                or (flag in ACTIONS) != (task != 0) or not 0 <= task <= 0xffffffff
                or (running and flag not in ACTIONS)
                or (moving and flag in ACTIONS and not running)):
            raise ValueError("Invalid MEIC action, velocity or task ID")
        bits = BRAKE if flag == Flag.STOP else ENABLE
        if flag in CLIMBS or flag in RAMPS:
            bits |= TERRAIN | KEEP_HEADING
        if flag == Flag.DRIVE:
            bits |= KEEP_HEADING
        if flag in ACTIONS:
            bits |= EXECUTE if running else REQUEST
        return encode(CONTROL, seq, task, round(self.vx*1000), round(self.vy*1000), flag, bits)


class Report(NamedTuple):
    bits: int
    status: int
    task: int
    remaining: int
    echo: int
    ack: int
    fault: int

    @property
    def healthy(self):
        return (not self.fault and self.status != FAILED and self.remaining != 0
                and bool(self.bits & BRAKE_OK) and not self.bits & ESTOP)


def encode(kind, seq, *values):
    payload = PAYLOAD[kind].pack(*values)
    body = HEADER.pack(VERSION, kind, len(payload), seq) + payload
    return SOF + body + CRC.pack(crc_hqx(body, 0xFFFF))


class Decoder:
    kind = STATUS

    def __init__(self):
        self.buffer = bytearray()
        self.errors = 0

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        prefix = len(SOF) + HEADER.size
        while len(self.buffer) >= len(SOF):
            offset = self.buffer.find(SOF)
            if offset < 0:
                # A read can end midway through the four-byte magic.
                del self.buffer[:-(len(SOF) - 1)]
                break
            del self.buffer[:offset]
            if len(self.buffer) < prefix:
                break
            version, kind, size, seq = HEADER.unpack_from(self.buffer, len(SOF))
            layout = PAYLOAD.get(kind)
            if version != VERSION or kind != self.kind or layout is None or size != layout.size:
                self.errors += 1
                del self.buffer[0]
                continue
            end = prefix + size
            total = end + CRC.size
            if len(self.buffer) < total:
                break
            expected, = CRC.unpack_from(self.buffer, end)
            if expected != crc_hqx(self.buffer[len(SOF):end], 0xFFFF):
                self.errors += 1
                del self.buffer[0]
                continue
            frames.append((kind, seq, layout.unpack_from(self.buffer, prefix)))
            del self.buffer[:total]
        return frames


class Command(NamedTuple):
    seq: int
    task: int
    drive: Drive
    bits: int


class CommandDecoder(Decoder):
    """Reference peer. Reject stale sequence numbers and inconsistent bit combinations."""
    kind = CONTROL

    def __init__(self):
        super().__init__()
        self.last = None

    def feed(self, data):
        out = []
        for _, seq, (task, x, y, flag, bits) in super().feed(data):
            try:
                drive = Drive(x/1000, y/1000, Flag(flag))
                valid = drive.wire(seq, task, bool(bits & EXECUTE))
                if not newer(seq, self.last) or valid != encode(CONTROL, seq, task, x, y, flag, bits):
                    raise ValueError("Invalid flags or sequence")
            except ValueError:
                self.errors += 1
                continue
            self.last = seq
            out.append(Command(seq, task, drive, bits))
        return out


class Link:
    """Host transaction state, shared by the physical UART and simulation."""
    def __init__(self, timeout):
        self.timeout = timeout
        self.seq = secrets.randbelow(65536)
        self.sent = deque(maxlen=32)
        self.last_ack = self.last_seq = None
        self.task, self.flag, self.running = 0, Flag.STOP, False

    def issue(self, drive, now, local_id=0):
        if drive.flag in ACTIONS:
            if not self.task:
                self.task = local_id or secrets.randbelow(0xffffffff)+1
                self.flag = drive.flag
            if self.flag != drive.flag or (local_id and self.task != local_id):
                raise ValueError("Action changed without STOP")
        else:
            if self.task and drive.flag != Flag.STOP:
                raise ValueError("Must stop before leaving discrete action")
            self.task, self.flag, self.running = 0, Flag.STOP, False
        data = drive.wire(self.seq, self.task, self.running)
        self.sent.append((self.seq, now, self.task, drive.flag, self.running))
        self.seq = (self.seq+1) & 0xffff
        return data

    def accept(self, seq, values, now):
        r = Report(*values)
        if not newer(seq, self.last_seq) or not newer(r.ack, self.last_ack):
            return None
        sent = next((v for v in reversed(self.sent) if v[0] == r.ack), None)
        if sent is None or not 0 <= now-sent[1] <= self.timeout:
            return None
        if r.bits & ~63 or r.status > FAILED or not -1 <= r.remaining <= 86400:
            raise ValueError("Malformed status")
        # A final reply may be in flight when STOP retires the previous task.
        # Never let that reply refresh the watchdog or arm a new transaction.
        if sent[2] and not self.task:
            return None
        if r.status == IDLE:
            if r.task or r.echo or self.running:
                raise ValueError("Unexpected idle")
        elif (not r.task or (r.task, r.echo) != (sent[2], sent[3])
              or (r.task, r.echo) != (self.task, self.flag)
              or (r.status == SUCCEEDED and not sent[4])):
            raise ValueError("Incorrect or premature acknowledgement")
        self.last_seq, self.last_ack = seq, r.ack
        if r.status == RUNNING and r.healthy and r.bits & READY:
            self.running = True
        return r
