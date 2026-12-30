#!/usr/bin/env python3
# Copyright (c) 2026 Abram Daniels
# SPDX-License-Identifier: MIT
"""Does the Channel Sounding phase difference between two boards carry their clock offset?

    python3 tools/cs_phase_analyze.py initiator.log reflector.log

Reads the console logs of two boards built with roles/phase_log.conf. Needs numpy.

Each step gives two phases: the reflector's of the initiator's tone, and the
initiator's of the reply. Their SUM depends only on the path. Their DIFFERENCE
depends only on the two carriers. If the carriers follow the crystals, then for
channel k (MHz) and step n the difference in cycles is

    2 * f * (offset + rate * time)  =  c0 + c1*k + c2*n + c3*k*n

whatever the clocks do. This script searches c1, c2 and c3 for the best fit and
reports its coherence: 1 is a perfect fit. Even random phases score about 0.4
to 0.6 in such a wide search, so every score is compared with the same search
on random phases laid out over the same channels and steps.

A tidy pattern is not enough: c1 must also drift with the crystals. That can only
be seen from one sweep to the next, because inside a sweep the initiator shifts
its frequency to match the reflector's, which hides the drift.

If the logs also say when each sweep's last tone ended, on a timer that runs from
the radio's crystal, that time plus the phase gives the clock offset directly.
"""
import argparse
import re
import sys

import numpy as np

CONN_INTERVAL_S = 16 * 1.25e-3  # CS_PHASE_LOG_CONN_INTERVAL_UNITS
UNAVAILABLE = 0xC000
MIN_STEPS = 30
PASS = 0.7  # Coherence that counts as a real pattern
MAX_RATE_PPM = 50  # Largest crystal difference searched for
STEADY = 0.02  # Turns per sweep that count as no drift
MATCH = 0.05  # Largest error in turns per sweep; allows 0.12 ppm in the reported offset
TICK_NS = 62.5  # Timer in src/cs_step_time.c
TIMED_NS = 2  # A timer alone cannot do better than about 18 ns
TIME = re.compile(r"CSTIME,[IR],([0-9a-f]{4}),([0-9a-f]{2}),([0-9a-f]{8})")
CONFIG = re.compile(r"CSCFG,[IR],inline_pct=(\d+),t_ip2=(\d+),t_fcs=(\d+),t_pm=(\d+)")
LINE = re.compile(
    r"(CSLOG,([IR]),([0-9a-f]{4}),([0-9a-f]{2}),([0-9a-f]{4}),([0-9a-f]{4}),"
    r"([0-9a-f]{4}),([0-9a-f]{2}),([0-9a-f]{2}),([0-9a-f]*)),([0-9a-f]{4})")


def fletcher16(data):
    a = b = 0
    for byte in data:
        a = (a + byte) % 255
        b = (b + a) % 255
    return b << 8 | a


def signed(value, bits):
    value &= (1 << bits) - 1
    return value - (1 << bits) if value >> (bits - 1) else value


def read_log(path):
    """Return the longest unbroken run of sweeps as {(procedure, subevent): record}."""
    runs, ends, bad, last, step_s = [{}], [{}], 0, None, None
    with open(path, errors="replace") as log:
        for text in log:
            config = CONFIG.search(text)
            if config:
                inline, t_ip2, t_fcs, t_pm = map(int, config.groups())
                if inline:
                    sys.exit(f"{path}: Inline PCT Transfer is on, so the difference is lost.")
                # One antenna path: retune, then a tone and an extension slot each way
                # with 5 us ramp-down. No antenna switching time: two nRF54L15 boards
                # drifted 1.31 ppm * 127 us per step, which fits 130 us and not 170 us.
                step_s = (t_fcs + t_ip2 + 2 * (5 + 2 * t_pm)) * 1e-6
            end = TIME.search(text)
            if end:
                ends[-1][(int(end[1], 16), int(end[2], 16))] = int(end[3], 16)
            match = LINE.search(text)
            if not match:
                bad += "CSLOG," in text
                continue
            body, role, proc, sub, acl, comp, mode0, status, steps, data, check = match.groups()
            if fletcher16(body.encode()) != int(check, 16) or len(data) != 12 * int(steps, 16):
                bad += 1
                continue
            proc, acl = int(proc, 16), int(acl, 16)
            if last is None:
                full_proc, full_acl = proc, acl
            else:
                step = signed(proc - last[0], 16)
                if step < 0:  # The boards reconnected: counters start again.
                    runs.append({})
                    ends.append({})
                full_proc = last[2] + step
                full_acl = last[3] + ((acl - last[1]) & 0xFFFF)
            last = (proc, acl, full_proc, full_acl)
            phases = {}
            for at in range(0, len(data), 12):
                index, channel, i, q, quality = (
                    int(data[at + a:at + b], 16)
                    for a, b in ((0, 2), (2, 4), (4, 7), (7, 10), (10, 12)))
                iq = complex(signed(i, 12), signed(q, 12))
                if quality == 0 and iq:
                    phases[index] = (channel, iq / abs(iq))
            offset = next((v for v in (int(comp, 16), int(mode0, 16)) if v != UNAVAILABLE), None)
            runs[-1][(proc, int(sub, 16))] = {
                "role": role, "acl": full_acl, "order": full_proc, "status": int(status, 16),
                "ppm": None if offset is None else signed(offset, 15) / 100, "phases": phases}
    best = max(runs, key=len)
    for key, ticks in ends[runs.index(best)].items():
        if key in best:
            best[key]["end"] = ticks
    roles = {record["role"] for record in best.values()}
    if len(roles) != 1:
        sys.exit(f"{path}: no usable phase log lines found ({bad} damaged)")
    return best, roles.pop(), bad, step_s


def pair_sweeps(initiator, reflector):
    sweeps = []
    for key in initiator.keys() & reflector.keys():
        ours, theirs = initiator[key], reflector[key]
        steps = [n for n in sorted(ours["phases"].keys() & theirs["phases"].keys())
                 if ours["phases"][n][0] == theirs["phases"][n][0]]
        if ours["status"] or theirs["status"] or len(steps) < MIN_STEPS:
            continue
        a = np.array([ours["phases"][n][1] for n in steps])
        b = np.array([theirs["phases"][n][1] for n in steps])
        sweeps.append({
            "order": (ours["order"], key[1]), "time": ours["acl"] * CONN_INTERVAL_S,
            "ends": (ours.get("end"), theirs.get("end")),
            "ppm": ours["ppm"], "step": np.array(steps, float),
            "channel": np.array([ours["phases"][n][0] for n in steps], float),
            "sum": b * a, "difference": b * np.conj(a)})
    return sorted(sweeps, key=lambda s: s["order"])


def fit(phasors, k, n, step_s=None):
    """Best coherence over c1, c2 and c3, then c1 (at the first step) and c3."""
    use_steps = step_s is not None
    k0, n0 = k.mean(), n.mean()
    k, n = k - k0, n - n0
    spread = np.ptp(n) if use_steps else 0
    limit = 2 * MAX_RATE_PPM * step_s if use_steps else 0
    grid = np.arange(-limit, limit, 0.9 / (np.ptp(k) * spread)) if use_steps else [0.0]
    size_n = 1 if not use_steps else 96 if spread < 90 else 192
    rows = np.round(k - k.min()).astype(int)
    cols = np.round(n - n.min()).astype(int) if use_steps else np.zeros(len(k), int)
    best = (0.0,)
    for c3 in grid:
        plane = np.zeros((96, size_n), complex)
        np.add.at(plane, (rows, cols), phasors * np.exp(-2j * np.pi * c3 * k * n))
        power = np.abs(np.fft.fft2(plane))
        at = np.unravel_index(power.argmax(), power.shape)
        if power[at] > best[0]:
            best = (power[at], np.fft.fftfreq(96)[at[0]], np.fft.fftfreq(size_n)[at[1]], c3)
    columns = [np.ones_like(k), k] + ([n, k * n] if use_steps else [])
    design = np.stack(columns, axis=1)
    coeffs = np.array([0.0, *best[1:]])[:design.shape[1]]
    for _ in range(8):  # Refine: least squares on the small leftover phases.
        left = phasors * np.exp(-2j * np.pi * design @ coeffs)
        left *= np.exp(-1j * np.angle(left.sum()))
        coeffs[1:] += np.linalg.lstsq(design, np.angle(left) / (2 * np.pi), rcond=None)[0][1:]
    score = abs(np.mean(phasors * np.exp(-2j * np.pi * design @ coeffs)))
    # Slope against channel at the first step of the sweep, not its middle.
    twist = coeffs[3] if use_steps else 0.0
    return score, coeffs[1] - twist * n0, twist


def fit_between(phasors, k, first, second, twists):
    """As fit(), for the change of each channel's phase from one sweep to the next.

    The initiator's frequency correction leaves a slightly different error in each
    sweep, so each sweep gets its own coefficient for its step number.
    """
    k0, a0, b0 = k.mean(), first.mean(), second.mean()
    rows = np.round(k - k.min()).astype(int)
    cols = np.round(first - first.min()).astype(int)
    best = (0.0,)
    for twist in twists:
        level = phasors * np.exp(-2j * np.pi * twist * (k - k0) * (second - first))
        for rate in np.arange(-0.5, 0.5, 0.6 / np.ptp(second)):
            plane = np.zeros((96, 96), complex)
            np.add.at(plane, (rows, cols % 96), level * np.exp(-2j * np.pi * rate * (second - b0)))
            power = np.abs(np.fft.fft2(plane))
            at = np.unravel_index(power.argmax(), power.shape)
            if power[at] > best[0]:
                freq = np.fft.fftfreq(96)
                best = (power[at], freq[at[0]], freq[at[1]], rate, twist)
    design = np.stack([np.ones_like(k), k - k0, first - a0, second - b0,
                       (k - k0) * (second - first)], axis=1)
    coeffs = np.array([0.0, *best[1:]])
    for _ in range(8):
        left = phasors * np.exp(-2j * np.pi * design @ coeffs)
        left *= np.exp(-1j * np.angle(left.sum()))
        coeffs[1:4] += np.linalg.lstsq(design[:, :4], np.angle(left) / (2 * np.pi),
                                       rcond=None)[0][1:]
    return abs(np.mean(phasors * np.exp(-2j * np.pi * design @ coeffs))), coeffs[1]


def compare_sweeps(neighbours, step_s, rng):
    """Median coherence, best coherence of random phases, change of slope per pair."""
    real, null, changes = [], [], []
    for a, b in neighbours:
        k, i, j = np.intersect1d(a["channel"], b["channel"], return_indices=True)
        phasors = b["difference"][j] * np.conj(a["difference"][i])
        # Inside a sweep the carriers are either matched or drift at the reported rate.
        twist = 2 * (b["ppm"] or 0) * step_s
        args = k, a["step"][i], b["step"][j], (0.0, twist, -twist) if twist else (0.0,)
        score, change = fit_between(phasors, *args)
        real.append(score)
        changes.append(change)
        null.append(fit_between(np.exp(2j * np.pi * rng.random(len(k))), *args)[0])
    return float(np.median(real)), float(np.max(null)), np.array(changes)


def scored(cases, rng, **options):
    """Median coherence, best coherence of random phases, slopes and twists."""
    real, slopes, twists, null = [], [], [], []
    for phasors, k, n in cases:
        score, slope, twist = fit(phasors, k, n, **options)
        real.append(score)
        slopes.append(slope)
        twists.append(twist)
        noise = np.exp(2j * np.pi * rng.random(len(k)))
        null.append(fit(noise, k, n, **options)[0])
    return float(np.median(real)), float(np.max(null)), np.array(slopes), np.array(twists)


def turn(phasor):
    return float(np.angle(phasor)) / (2 * np.pi)


def clock_drift(neighbours, changes):
    """Compare the change of c1 between sweeps with the crystals' reported drift.

    c1 is 2 * offset in cycles per MHz, so it repeats every 0.5 us. At one sweep per
    0.2 s, crystals 0, 2.5, 5 or 7.5 ppm apart all look the same: no change at all.
    Returns turns per sweep (measured, expected) and which of the two it matches.
    The sign of the reported offset is not relied on.
    """
    pairs = [(2 * b["ppm"] * (b["time"] - a["time"]), change)
             for (a, b), change in zip(neighbours, changes) if b["ppm"] is not None]
    if not pairs:
        return None
    expected, seen = (np.exp(2j * np.pi * np.array(x)) for x in zip(*pairs))

    def matches(reference, limit):
        mean = np.mean(seen * np.conj(reference))
        return abs(mean) > PASS and abs(turn(mean)) < limit

    follows = next((sign for sign, ref in ((1, expected), (-1, np.conj(expected)))
                    if matches(ref, MATCH)), 0)
    return {"measured": turn(seen.mean()), "spread": abs(seen.mean()),
            "expected": turn(expected.mean()), "steady": matches(np.ones(len(seen)), STEADY),
            "follows": follows, "ppm": float(np.median([b["ppm"] for _, b in neighbours
                                                         if b["ppm"] is not None]))}


def offset_scatter(sweeps, slopes, ppm):
    """Scatter in ns of the offsets read from single sweeps, after removing drift."""
    times = np.array([s["time"] for s in sweeps]) - sweeps[0]["time"]
    readings = np.exp(2j * np.pi * slopes)  # slope = 2 * offset, in cycles per MHz
    rates = ppm + np.arange(-0.6, 0.6, 0.002)
    scores = np.abs(np.exp(-4j * np.pi * np.outer(rates, times)) @ readings)
    left = readings * np.exp(-4j * np.pi * rates[scores.argmax()] * times)
    left = np.angle(left * np.conj(left.mean())) / (4 * np.pi) * 1000
    return float(np.std(left - np.polyval(np.polyfit(times, left, 3), times)))


def timed_noise(sweeps, slopes, twists):
    """Noise in ns per sweep of the clock offset: from the timers alone, and with the phase.

    Uses second differences, which cancel a constant offset and drift. None without times.
    """
    rows = [(s["time"], (s["ends"][0] - s["ends"][1] + 2**31) % 2**32 - 2**31,
             (slope + twist * s["step"].max()) / 2 * 1000)
            for s, slope, twist in zip(sweeps, slopes, twists) if None not in s["ends"]]
    if len(rows) < 10:
        return None
    time, ticks, phase = np.array(rows).T
    coarse = ticks * TICK_NS
    trend = np.polyval(np.polyfit(time, coarse, 1), time)
    gaps = np.diff(time)
    even = np.isclose(gaps[1:], gaps[:-1])

    def noise(values):
        return float(np.std(np.diff(values, 2)[even]) / np.sqrt(6))

    combined = []
    for sign in (1, -1):  # The sign depends on the radio's I/Q convention.
        turns = np.exp(2j * np.pi * (coarse - trend + sign * phase) / 500)
        turns *= np.exp(-1j * np.angle(turns.sum()))
        combined.append(noise(np.angle(turns) * 500 / (2 * np.pi) + trend))
    return noise(coarse), min(combined)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("logs", nargs=2, metavar="LOG", help="console log of each board")
    parser.add_argument("--sweeps", type=int, default=40, help="sweeps to analyze (default 40)")
    args = parser.parse_args()

    loaded = [read_log(path) for path in args.logs]
    by_role = {role: log for log, role, _, _ in loaded}
    if set(by_role) != {"I", "R"}:
        sys.exit("Need one initiator log and one reflector log; both files have the same role.")
    sweeps = pair_sweeps(by_role["I"], by_role["R"])
    damaged = sum(bad for _, _, bad, _ in loaded)
    step_s = next((step for *_, step in loaded if step), 130e-6)
    print(f"Paired sweeps: {len(sweeps)} ({damaged} damaged lines skipped)")
    if len(sweeps) < 10:
        sys.exit("Too few paired sweeps. Start both captures before resetting the boards.")
    sweeps = sweeps[:args.sweeps]
    neighbours = list(zip(sweeps, sweeps[1:]))
    rng = np.random.default_rng(1)

    path, path_null, path_slope, _ = scored(
        [(s["sum"], s["channel"], s["step"]) for s in sweeps], rng)
    within, within_null, slopes, twists = scored(
        [(s["difference"], s["channel"], s["step"]) for s in sweeps], rng, step_s=step_s)
    repeat, repeat_null, changes = compare_sweeps(neighbours, step_s, rng)

    print(f"\n{'Coherence (1 = perfect)':38}{'measured':>9}{'random':>10}")
    print(f"{'Control: phase sum across channels':38}{path:9.2f}{path_null:10.2f}")
    print(f"{'Phase difference within a sweep':38}{within:9.2f}{within_null:10.2f}")
    print(f"{'Phase difference between sweeps':38}{repeat:9.2f}{repeat_null:10.2f}")

    def passed(score, null):
        return score > PASS and score > null + 0.1

    timed = timed_noise(sweeps, slopes, twists) if passed(within, within_null) else None
    if timed:
        print(f"\nClock offset, noise per sweep: {timed[0]:.1f} ns from the timers alone, "
              f"{timed[1]:.2f} ns with the phase")

    if not passed(path, path_null):
        verdict = ("INVALID. The phase sum should be clean on any good link. Check the cable, "
                   "attenuation and antennas, then repeat. Ignore the other scores.")
    elif timed and timed[1] < TIMED_NS:
        verdict = ("TIMED. Together with the recorded tone times, the phase gives a steady clock "
                   "offset. Fixed delays are not included, so it still needs calibrating.")
    elif passed(within, within_null) or passed(repeat, repeat_null):
        across_channels = passed(within, within_null)
        drift = clock_drift(neighbours, np.diff(slopes) if across_channels else changes)
        print(f"\nPath plus hardware delay: {-np.median(path_slope) / 2 * 1000:.1f} ns")
        if across_channels:
            print(f"Drift inside a sweep: {abs(np.median(twists)) / (2 * step_s):.2f} ppm "
                  "(0 if the initiator corrects its frequency)")
        if drift:
            print(f"Crystals differ by {abs(drift['ppm']):.2f} ppm, as reported by the radio")
            print(f"Change per sweep: {drift['measured']:+.2f} turns measured "
                  f"(consistency {drift['spread']:.2f}), +/-{abs(drift['expected']):.2f} expected")
        if not drift:
            verdict = "INCONCLUSIVE. There is a pattern, but no frequency offset was logged."
        elif abs(drift["expected"]) < STEADY + MATCH:
            verdict = ("INCONCLUSIVE. At this crystal difference, drift looks the same as no "
                       "drift. Warm one board by hand and repeat.")
        elif drift["steady"] or (across_channels and
                                 abs(np.exp(2j * np.pi * slopes).mean()) > PASS):
            if across_channels:
                start = np.exp(2j * np.pi * slopes)
                jump = np.angle(start * np.conj(start.mean())) / (4 * np.pi) * 1000
                print(f"Offset between the two sweep starts: {np.std(jump):.1f} ns scatter")
            verdict = ("NO CLOCK. The phase difference is orderly but does not drift with the "
                       "crystals from sweep to sweep. The radios restart their phases, so it "
                       "gives the offset between the two restarts, not between the clocks.")
        elif not drift["follows"]:
            verdict = ("INCONCLUSIVE. The phase difference is orderly but changes between sweeps "
                       "in a way this test does not expect. The initiator's frequency correction "
                       "may be the cause. Keep both logs for a closer look.")
        elif across_channels:
            print("Scatter of single-sweep offsets: "
                  f"{offset_scatter(sweeps, slopes, drift['follows'] * drift['ppm']):.2f} ns")
            verdict = ("YES. The phase difference carries the clock offset, and it follows the "
                       "crystal drift. Warm one board and repeat to rule out a coincidence.")
        else:
            verdict = ("CALIBRATE. The phases follow the clocks, but each channel adds its own "
                       "fixed phase. Measure those once per board pair and subtract them. Warm "
                       "one board and repeat to rule out a coincidence.")
    else:
        verdict = ("NO. The carriers start at random phases on each channel, so the phase "
                   "difference holds no clock offset. Use packet timestamps instead.")
    print(f"\n{verdict}")


if __name__ == "__main__":
    main()
