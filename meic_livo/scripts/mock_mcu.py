#!/usr/bin/env python3
"""MEIC v2 pseudo-terminal peer. No actuator, physical lift or odometry."""
import argparse
import os
import select
import time
import tty

from meic_livo.protocol import (ACTIONS, BRAKE_OK, CLIMBS, EXECUTE, HOLDING, LIFT_DOWN_OK, LIFT_UP_OK,
                                READY, REQUEST, STATUS, CommandDecoder, Flag, encode, IDLE, RUNNING,
                                SUCCEEDED, FAILED)


class Bench:
    def __init__(self, holding=False):
        self.holding = holding
        self.status = IDLE
        self.task = self.echo = 0
        self.armed = self.moved = False
        self.done = set()
        self.last = None

    def expire(self):
        self.armed = False
        if self.status == RUNNING:
            self.status = FAILED

    def accept(self, cmd, ready, now):
        self.last = now
        flag = cmd.drive.flag
        if flag == Flag.STOP:
            self.task = self.echo = self.status = 0
            self.armed, self.moved = True, False
        elif not ready or (self.task and (self.task, self.echo) != (cmd.task, flag)):
            self.expire()
        elif flag in ACTIONS:
            if not self.task and self.armed and cmd.task not in self.done and cmd.bits & REQUEST:
                self.task, self.echo, self.status = cmd.task, flag, RUNNING
                self.done.add(cmd.task)
                self.start = now
                self.armed = False
            elif self.status == RUNNING and cmd.bits & EXECUTE:
                if flag in CLIMBS:
                    # Bench proxy only: wait for movement followed by zero speed.
                    if cmd.drive.vx > 0:
                        self.moved = True
                    elif self.moved and not cmd.drive.vy:
                        self.status = SUCCEEDED
                elif now-self.start >= .2:
                    self.holding = flag == Flag.ACQUIRE
                    self.status = SUCCEEDED

    def reply(self, seq, ack, ready):
        bits = BRAKE_OK | LIFT_UP_OK | LIFT_DOWN_OK | (READY if ready else 0) | (HOLDING if self.holding else 0)
        return encode(STATUS, seq, bits, self.status, self.task, -1, self.echo, ack, 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--holding", action="store_true")
    parser.add_argument("--ramp", "--terrain", action="store_true",
                        help="Report ready=0 during the first second, then ready=1")
    args = parser.parse_args()
    master, slave = os.openpty()
    tty.setraw(slave)
    print(os.ttyname(slave), flush=True)
    decoder, bench = CommandDecoder(), Bench(args.holding)
    sequence = next_status = 0
    first = previous = ack = None
    try:
        while True:
            readable, _, _ = select.select([master], [], [], .01)
            now = time.monotonic()
            if bench.last is not None and now-bench.last > .10:
                bench.expire()
                decoder, ack, bench.last = CommandDecoder(), None, None
            if readable:
                for cmd in decoder.feed(os.read(master, 2048)):
                    if first is None:
                        first = now
                    ready = not args.ramp or now-first >= 1.
                    if not bench.armed and not bench.task and cmd.drive.flag != Flag.STOP:
                        continue
                    bench.accept(cmd, ready, now)
                    ack = cmd.seq
                    if (cmd.task, cmd.drive.flag, cmd.bits) != previous:
                        previous = (cmd.task, cmd.drive.flag, cmd.bits)
                        print(f"id={cmd.task} {cmd.drive.flag.name} bits={cmd.bits:#04x}", flush=True)
            if ack is not None and now >= next_status:
                os.write(master, bench.reply(sequence, ack, not args.ramp or now-first >= 1.))
                sequence = (sequence+1) & 0xffff
                next_status = now+.05
                ack = None
    except KeyboardInterrupt:
        pass
    finally:
        os.close(master)
        os.close(slave)


if __name__ == "__main__":
    main()
