#!/usr/bin/env python3
# Copyright (c) 2026 Abram Daniels
# SPDX-License-Identifier: MIT
"""Show what both boards print, each line labelled with its board. Stop with Ctrl-C.

    python3 tools/serial_monitor.py

    MASTER: PULSE,M,42,...
    RECEIVER: PULSE,R,42,...

Starts once both boards are plugged in, then keeps going: a board that is unplugged or
restarted is picked up again by itself. Notes about the connection go to stderr, so
"python3 tools/serial_monitor.py > boards.log" saves only what the boards print.

Boards are told apart by the serial number on their sticker, not by their firmware. For
other boards, or if you flash the roles the other way round, use --master and --receiver.
Needs macOS and nothing beyond Python itself.
"""
import argparse
import errno
import fcntl
import glob
import os
import re
import select
import sys
import termios
import time

MASTER = "1057718923"
RECEIVER = "1057766784"
PORTS = "/dev/cu.usbmodem{:0>12}*"  # serial port
RESCAN_S = 0.5
IDLE_S = 0.5      # s
MAX_LINE = 4096
UNPRINTABLE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|[^\t -~\u00a0-\uffff]")


def note(text):
    print(f"-- {text}", file=sys.stderr, flush=True)


def open_port(path):
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        # A second reader would steal part of the text, so keep the port to ourselves.
        fcntl.ioctl(fd, termios.TIOCEXCL)
        mode = termios.tcgetattr(fd)
        mode[0] = mode[1] = mode[3] = 0
        mode[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        mode[4] = mode[5] = termios.B115200
        mode[6][termios.VMIN], mode[6][termios.VTIME] = 1, 0
        termios.tcsetattr(fd, termios.TCSANOW, mode)
    except BaseException:
        os.close(fd)
        raise
    return fd


class Port:
    def __init__(self, label, path):
        self.label, self.path = label, path
        self.fd = open_port(path)
        self.text, self.last = b"", time.monotonic()

    def show(self, line):
        line = UNPRINTABLE.sub("", line.decode("utf-8", "replace")).rstrip()
        if line:
            print(f"{self.label}: {line}", flush=True)

    def flush(self):
        self.show(self.text)
        self.text = b""

    def read(self):
        """Print the finished lines. False once the board is gone."""
        try:
            data = os.read(self.fd, 65536)
        except BlockingIOError:
            return True
        except OSError:
            return False
        *lines, self.text = (self.text + data).split(b"\n")
        for line in lines:
            self.show(line)
        if len(self.text) > MAX_LINE:
            self.flush()
        self.last = time.monotonic()
        return bool(data)

    def close(self):
        self.flush()
        os.close(self.fd)


def monitor(boards):
    ports, failed, status, started, next_scan = {}, {}, None, False, 0.0
    while True:
        now = time.monotonic()
        if now >= next_scan:
            next_scan = now + RESCAN_S
            found = {path: label for label, serial in boards.items()
                     for path in glob.glob(PORTS.format(serial))}
            for path in set(ports) - set(found):
                ports.pop(path).close()
            missing = [f"{label} ({serial})" for label, serial in boards.items()
                       if label not in found.values()]
            started = started or not missing
            if missing != status:
                status = missing
                note(f"waiting for {' and '.join(missing)}" if missing
                     else "both boards are plugged in, Ctrl-C stops")
            failed = {path: why for path, why in failed.items() if path in found}
            for path in sorted(set(found) - set(ports)) if started else ():
                try:
                    ports[path] = Port(found[path], path)
                    failed.pop(path, None)
                except (OSError, termios.error) as error:
                    why = ("another program is using it" if error.args[0] == errno.EBUSY
                           else error.args[-1])
                    if failed.get(path) != why:
                        failed[path] = why
                        note(f"cannot read {found[path]} on {path}: {why}")

        by_fd = {port.fd: port for port in ports.values()}
        for fd in select.select(list(by_fd), [], [], 0.1)[0]:
            if not by_fd[fd].read():
                ports.pop(by_fd[fd].path).close()
        for port in ports.values():
            if port.text and time.monotonic() - port.last > IDLE_S:
                port.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--master", default=MASTER, metavar="SERIAL",
                        help=f"serial number of the master board (default {MASTER})")
    parser.add_argument("--receiver", default=RECEIVER, metavar="SERIAL",
                        help=f"serial number of the receiver board (default {RECEIVER})")
    args = parser.parse_args()
    try:
        monitor({"MASTER": args.master, "RECEIVER": args.receiver})
    except KeyboardInterrupt:
        note("stopped")
    except BrokenPipeError:  # for example "| head"
        os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())


if __name__ == "__main__":
    main()
