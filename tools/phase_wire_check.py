#!/usr/bin/env python3
# Copyright (c) 2026 Abram Daniels
# SPDX-License-Identifier: MIT
"""How far apart are the two boards' pulses really? Needs jumper wires, no oscilloscope.

    python3 tools/phase_wire_check.py master.log receiver.log

Build both boards with CONFIG_PHASE_SYNC_WIRE_CHECK=y and connect P1.14 of each board to
P1.12 of the other, plus GND to GND. Use two signal wires of the same length.

Each board notes the timer tick in which the other's pulse arrives. A tick is 62.5 ns, but
the receiver also moves its pulse by 1 ns a second, so the tick changes at a definite
position. With "delay" for the wire and pins, and "tick" for the lower tick number:

    master:    position + error + delay = 62.5 * tick
    receiver: -position - error + delay = 62.5 * tick

The difference removes the delay, as in the two-way radio measurement.

One scan takes 140 s and resolves about 0.5 ns. Longer recordings list every scan. The scans
are shifted by fractions of 1 ns, so the average of eight or more resolves much more.
"""
import argparse
import re
import statistics
import sys

TICK_NS = 62.5
SCAN_PULSES = 140
# Not the receiver's early pulses, which are not locked yet
PULSE = re.compile(r"PULSE,([MR]),(\d+),(-?\d+),(-?\d+),(-?\d+)(?!.*rough)")


def read_log(path):
    with open(path, errors="replace") as log:
        text = log.read()
    # Only the last start: pulse numbers begin again after a restart
    found = PULSE.findall(text[max(text.rfind("*** Booting"), 0):])
    if not found:
        sys.exit(f"{path}: no pulses seen on P1.12. Check the wires and the build option.")
    return found[0][0], {int(n): (int(error) / 1000, int(tick)) for _, n, error, _, tick in found}


def changes(points):
    """Pulse positions in ns at which the captured tick changes, as remainders of a tick."""
    points = sorted(points)
    ticks = sorted({tick for _, tick in points})
    edges = []
    for low, high in zip(ticks, ticks[1:]):
        if high - low != 1:
            continue
        lows = [x for x, tick in points if tick == low]
        highs = [x for x, tick in points if tick == high]
        rising = statistics.mean(highs) > statistics.mean(lows)
        below, above = (lows, highs) if rising else (highs, lows)
        # The position that splits the two groups with the fewest exceptions
        places = sorted(below + above)
        cuts = [(a + b) / 2 for a, b in zip(places, places[1:])]
        wrong = [sum(x > c for x in below) + sum(x < c for x in above) for c in cuts]
        best = [c for c, w in zip(cuts, wrong) if w == min(wrong)]
        edges.append((statistics.mean(best), min(wrong), low, high))
    return edges


def pulse_error(logs, numbers):
    """Error in ns from these pulses, and the tick changes seen by each board."""
    # Only the receiver knows how far it moved its pulse.
    found = {role: changes([(logs["R"][n][0], logs[role][n][1]) for n in numbers]) for role in "MR"}
    if not found["M"] or not found["R"]:
        return None, found
    (at_m, _, tick_m, _), (at_r, _, tick_r, _) = found["M"][0], found["R"][0]
    return (TICK_NS * (tick_m - tick_r) - at_m - at_r) / 2, found


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("logs", nargs=2, metavar="LOG", help="console log of each board")
    logs = dict(read_log(path) for path in parser.parse_args().logs)
    if set(logs) != {"M", "R"}:
        sys.exit("Need one master log and one receiver log.")
    shared = sorted(logs["M"].keys() & logs["R"].keys())
    print(f"Pulses seen by both boards: {len(shared)}")

    error, found = pulse_error(logs, shared)
    for role, name in (("M", "Master"), ("R", "Receiver")):
        for place, wrong, low, high in found[role]:
            print(f"{name} sees tick {low} change to {high} at {place:+.2f} ns ({wrong} exceptions)")
    if error is None:
        sys.exit("No tick change seen yet. A full scan takes 140 s after the pulses start.")

    scans = []
    for start in range(shared[0], shared[-1], SCAN_PULSES):
        numbers = [n for n in shared if start <= n < start + SCAN_PULSES]
        one, _ = pulse_error(logs, numbers)
        if one is not None and len(numbers) > 0.9 * SCAN_PULSES:
            scans.append((start - shared[0], one))
    if len(scans) > 1:
        print("\nMinutes  Pulse error, ns")
        for seconds, one in scans:
            print(f"{seconds / 60:7.1f}  {one:+.2f}")
        error = statistics.mean(one for _, one in scans)
        print(f"Spread of the {len(scans)} scans: {statistics.stdev(one for _, one in scans):.2f} ns")
    print(f"\nPulse error: {error:+.2f} ns (positive: the receiver's pulse is late)")


if __name__ == "__main__":
    main()
