#!/usr/bin/env python3
# Copyright (c) 2026 Abram Daniels
# SPDX-License-Identifier: MIT
"""Finds the best PID gains for src/phase_clock.c from a recording of the receiver.

    python3 tools/phase_pid_tune.py receiver.log

Record the receiver's console while it is locked, for ten minutes or longer. Each PSYNC
line holds the residual: how far a sweep's reading was from the prediction. From those and
the gains that were running, this rebuilds the readings as they would have been without any
corrections. It then replays them through other gains. Needs numpy.

The gains are chosen on one half of the recording and judged on the other half. If they
only help on the half they were chosen on, they fit the noise and are not worth using.
"""
import argparse
import re
import sys

import numpy as np

RUNNING = (0.6, 0.12, 0.0)  # GAIN_P, GAIN_I and GAIN_D in src/phase_clock.c
LINE = re.compile(r"PSYNC,([0-9a-f]{4}),2,([01]),\d+,-?\d+,\d+,(-?\d+),")
SKIP = 50  # Sweeps left out at the start, while the clock settles


def read_residuals(path):
    """[(sweep number, residual in ns or None)] from the last lock in the file."""
    with open(path, errors="replace") as log:
        text = log.read()
    text = text[max(text.rfind("LOCKED"), 0):]
    rows, last, number = [], None, 0
    for match in LINE.finditer(text):
        counter = int(match[1], 16)
        number += 0 if last is None else (counter - last) & 0xFFFF
        last = counter
        rows.append((number, int(match[3]) / 1000 if match[2] == "1" else None))
    return rows


class Pid:
    """The same sums as pid_update() in src/phase_clock.c, with time in sweeps."""

    def __init__(self, gains):
        self.p, self.i, self.d = gains
        self.offset = self.rate = 0.0
        self.last = self.last_number = None

    def predict(self, number):
        if self.last_number is not None:
            self.offset += self.rate * (number - self.last_number)
        self.consecutive = self.last_number == number - 1
        self.last_number = number
        return self.offset

    def correct(self, residual):
        change = residual - self.last if self.consecutive and self.last is not None else 0
        self.offset += self.p * residual + self.d * change
        self.rate += self.i * residual
        self.last = residual


def rebuild(rows, running):
    """The readings without the corrections that the receiver made."""
    pid, readings = Pid(running), []
    for number, residual in rows:
        expected = pid.predict(number)
        if residual is None:
            pid.last = None
            readings.append((number, None))
        else:
            readings.append((number, expected + residual))
            pid.correct(residual)
    return readings


def replay(readings, gains):
    """RMS prediction error in ns with these gains."""
    pid, residuals = Pid(gains), []
    for number, reading in readings:
        expected = pid.predict(number)
        if reading is None:
            pid.last = None
            continue
        residuals.append(reading - expected)
        pid.correct(residuals[-1])
    kept = np.array(residuals[SKIP:])
    return float(np.sqrt(np.mean(kept ** 2)))


def tune(readings, use_d):
    """Walks downhill from the running gains, in smaller and smaller steps."""
    gains = (*RUNNING[:2], 0.0)
    best = replay(readings, gains)
    steps = np.array([0.1, 0.04, 0.1 if use_d else 0.0])
    while steps.max() > 0.004:
        improved = False
        for axis in range(3):
            for sign in (1, -1):
                if not steps[axis]:
                    continue
                trial = list(gains)
                trial[axis] += sign * steps[axis]
                error = replay(readings, trial)
                if error < best:
                    gains, best, improved = tuple(trial), error, True
        if not improved:
            steps = steps / 2
    return gains


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("log", help="console log of the receiver")
    parser.add_argument("--running", nargs=3, type=float, default=RUNNING, metavar=("P", "I", "D"),
                        help="gains in the firmware that made the recording (default %(default)s)")
    args = parser.parse_args()

    rows = read_residuals(args.log)
    if len(rows) < 1000:
        sys.exit(f"Only {len(rows)} locked sweeps found. Record at least 1,000 (about 4 minutes).")
    readings = rebuild(rows, args.running)
    middle = len(readings) // 2
    halves = readings[:middle], readings[middle:]

    print(f"{len(rows):,} sweeps. RMS prediction error in ns, on the half not used for tuning:\n")
    print(f"{'':16}{'2nd half':>9}{'1st half':>9}   gains (P, I, D)")
    print(f"{'When recorded':16}{replay(halves[1], args.running):9.4f}"
          f"{replay(halves[0], args.running):9.4f}   {tuple(args.running)}")
    for name, use_d in (("Best PI", False), ("Best PID", True)):
        first, second = (tune(half, use_d) for half in halves)
        shown = ["(" + ", ".join(f"{g:.2f}" for g in gains) + ")" for gains in (first, second)]
        print(f"{name:16}{replay(halves[1], first):9.4f}{replay(halves[0], second):9.4f}"
              f"   {shown[0]} and {shown[1]}")


if __name__ == "__main__":
    main()
