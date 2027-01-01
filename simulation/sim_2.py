# Copyright (c) 2026 Abram Daniels
# SPDX-License-Identifier: MIT
# Phase simulation 
# Credits: Abram Daniels, Oct 2026
#          Claude Code / Codex (lines 247 and below)

import matplotlib.pyplot as plt
import numpy as np
from types import SimpleNamespace as Struct

CS_BASE_FREQ = 2404 * 1_000_000 # 2404 MHz
C = 299_792_458 # wave speed

# helpful constants
MS = 1/1_000
US = 1/1_000_000
NS = 1/1_000_000_000
PS = 1/1_000_000_000_000

# variables
CLK_OFFSET = 50*NS # seconds
CLK_PPM = 3.0 # PPM difference between the two crystals
RADIO_DISTANCE = 5 # meters
DROPPED_READINGS = 5
TICK = 62.5*NS
FIXED_DELAY = 40000*NS

# protocol negotiated
STEP_TIME = 130*US # CS
SWEEP_TIME = 71 * STEP_TIME # first tone to last

# noise generator
rng = np.random.default_rng(67)

# board values
BASE_CODE = 45
CODE_PPM = 1.65 * (np.arange(64) - BASE_CODE) + rng.normal(0, 0.03, 64) # real values

def bluetooth_channels():
    # 2402 is BT channel base
    sweep_freqs = np.array(
    [2402 + c for c in range(2, 77) if c not in (23, 24, 25)]
    ) # MHz

    # CS scans in random order, which is helpful to us
    return rng.permutation(sweep_freqs * 1_000_000) # Hz

def clock_drift(ppm: float, n: int, step_time: float):
    # ppm: clock error in parts per million
    # n: values to output
    # step_time: seconds between measurements

    return np.arange(n) * step_time * ppm * 1e-6

def measure(freq, relative_clock_offset:float, distance:float, 
            noise_deg:float = 5):
    # freq: hz
    # relative_clock_offset: seconds
    # distance: meters
    # noise: stdev in degrees

    cycles = freq * relative_clock_offset
    # phase measurements only return phases from 0-360 degrees
    clock_offset_angle = cycles * 360

    travel_time = distance / C
    cycles = freq * travel_time
    distance_offset_angle = cycles * 360


    # noise
    sig = rng.normal(0, noise_deg, np.shape(freq))

    return (clock_offset_angle + distance_offset_angle + sig) % 360

def unwrap(raw_diffs, sweep_freqs):
    # np.unwrap but with prediction to account for the bluetooth frequency jumps
    clean_diffs = [raw_diffs[0]]

    i = 1
    k = 0
    for angle in raw_diffs[1:]:
        if i == 1: delta = 0
        else:
            delta = (clean_diffs[-1] - clean_diffs[0]) / (sweep_freqs[i-1] - sweep_freqs[0])
        predicted = clean_diffs[-1] + delta * (sweep_freqs[i] - sweep_freqs[i - 1])
        error = (angle + k) - predicted
        if error > 180:
            k -= 360 * round(error / 360) 
        elif error < -180:
            k += 360 * round(-error / 360)
        clean_diffs.append(angle + k)
        i += 1

    return clean_diffs

def angle_diff(master_reading, slave_reading):
    # subtracting the angles cancels out the distance and leaves 2 * clock_angle
    return (master_reading - slave_reading) % 360

def try_ppm(ppm, diffs, sweep_freqs, steps):
    # seconds * hz * deg
    ppm_drift = (steps * STEP_TIME * ppm * 1e-6 * 
                 sweep_freqs * 360 * 2) % 360
    hypothetical = diffs - ppm_drift

    # sort hypothetical by freq

    freq_sort_order = np.argsort(sweep_freqs)
    sorted_freqs = sweep_freqs[freq_sort_order]
    freq_sorted_hyp  = hypothetical[freq_sort_order]

    # start at the first pair that are 1 MHz apart
    # see line 71
    start = np.argmax(np.diff(sorted_freqs) == 1_000_000)
    sorted_freqs = sorted_freqs[start:]

    freq_sorted_hyp = freq_sorted_hyp[start:]

    clean_sorted_hyp = unwrap(freq_sorted_hyp, sorted_freqs)

    # error measurement
    
    slope, intercept = np.polyfit(sorted_freqs, clean_sorted_hyp, 1)
    y_pred = slope * sorted_freqs + intercept

    # predicted clock offset in ns
    clk_offset = ((slope / 360) / 2) / NS

    return np.std(clean_sorted_hyp - y_pred), clk_offset

#master_reading = measure(BT_BASE_FREQ, 10 * (1/1_000_000_000), 500, 5)
#slave_reading = measure(BT_BASE_FREQ, -10 * (1/1_000_000_000), 500, 5)

#print(master_reading, slave_reading, angle_diff(master_reading, slave_reading))

SWEEP_FREQS = bluetooth_channels()
steps = np.arange(len(SWEEP_FREQS))   # original position of each reading

offsets = CLK_OFFSET + clock_drift(CLK_PPM, len(SWEEP_FREQS), STEP_TIME)

# i should make these objects
angles_master = measure(SWEEP_FREQS, offsets, RADIO_DISTANCE)
angles_slave = measure(SWEEP_FREQS, -offsets, RADIO_DISTANCE)

# in respect to sweep frequencies
raw_diffs = angle_diff(angles_master, angles_slave) # cut out the distance

# drop readings
keep = np.sort(
    rng.permutation(len(steps))[:len(steps) - DROPPED_READINGS])
SWEEP_FREQS = SWEEP_FREQS[keep]
raw_diffs = raw_diffs[keep]
steps = steps[keep]

# remove the clock drift. raw_diffs are already sorted by time

best_error = np.inf 
ppm_guess = None
clock_offset_guess = None

for ppm_guess in np.arange(-5, 5, 0.002):
    error, clock_offset = try_ppm(ppm_guess, raw_diffs, 
                                  SWEEP_FREQS, steps)
    if error < best_error:  
        best_error = error
        best_guess = ppm_guess
        clock_offset_guess = clock_offset

print(best_guess, clock_offset_guess)  

# two boards should pulse at the same time, once a second
# the receiver measures how far its clock is off and bends its crystal until it's 0

LOST_SWEEPS = 0.02
BAD_SWEEPS = 0.01

real = Struct(ms=0, offset=1.234567*MS + CLK_OFFSET, ppm=CLK_PPM, master_starts=True)

def new_clock():
    # what the receiver believes
    return Struct(offset=0, ppm=0, delay=44937.4*NS, code=BASE_CODE, settings={}, trim=0,
                  ticks=0, swaps=0, good=0, pulsing=False, locked=False)

# time

def believed_ppm():
    if clock.locked:
        return clock.settings[clock.code] + clock.trim
    return clock.ppm

def drift(crystal_ppm, ppm):
    # simulate 1ms of drift
    real.offset += 1*MS * (real.ppm + crystal_ppm) * 1e-6
    clock.offset += 1*MS * ppm * 1e-6

def steer():
    # pretend this is the hardware duty cycle

    error = clock.offset - clock.ticks * TICK # how far off the next pulse is
    believed = [ppm + clock.trim for ppm in clock.settings.values()] 

    wanted = min(max(-error / MS / 1e-6, believed[0]), believed[-1])

    drift(np.interp(wanted, believed, [CODE_PPM[code] for code in clock.settings]), wanted)

def pulse():
    # a pulse can only be on a tick. before the lock take the closest one
    if not clock.locked:
        clock.ticks = round(clock.offset / TICK)

    off = (real.offset - clock.ticks * TICK) / NS
    
    print("pulse", real.ms // 1000, "| off by", round(off, 3),
          "| locked" if clock.good >= 10 else "| rough")
    
    if clock.good >= 10:
        pulse_errors.append(off)

def wait(ms, sweeping = False):
    for _ in range(ms):
        if clock.locked and not sweeping:
            steer()
        else:
            drift(CODE_PPM[clock.code], believed_ppm())
        real.ms += 1
        if real.ms % 1000 == 0 and clock.pulsing:
            pulse()

def robust_fit(rows, values):
    # like polyfit, but removes bad sweeps

    rows, values = np.array(rows), np.array(values)
    while True:
        x = np.linalg.lstsq(rows, values)[0]
        left = np.abs(values - np.dot(rows, x))

        # bad sweeps are off by half a tick, 62.5ns/2 
        if np.max(left) < 10*NS: 
            return x

        # print(np.argmax(left), np.max(left) / NS)

        rows = np.delete(rows, np.argmax(left), 0)
        values = np.delete(values, np.argmax(left))

# Measuring section ------------------------------------------
# The majority of the code in the measuring section is from either Codex or Claude Code, with edits made by me.

def sweep():
    # Simulates one full sweep: both boards measure each other's phase on every
    # channel. Returns only what the receiver could really know, not the true offset.

    # Occasionally a whole sweep is off by half a tick. robust_fit and
    # stay_locked have to notice these and ignore them.
    glitch = 31.25*NS if rng.random() < BAD_SWEEPS else 0
    freqs = bluetooth_channels()
    steps = np.arange(len(freqs))

    # The offset is measured relative to whoever starts, so swapping flips its sign.
    # The clocks also keep drifting during the sweep, so each tone sees its own offset.
    sign = 1 if real.master_starts else -1
    offsets = sign * (real.offset + clock_drift(real.ppm + CODE_PPM[clock.code],
                                                len(freqs), STEP_TIME))

    # The offset is split in two: the timers count whole ticks, and the phases
    # measure the remainder. The timers can be a tick off either way, but the phases
    # are relative to the same start, so that error cancels when they are added back.
    start = (round(offsets[0] / TICK) + rng.integers(-1, 2)) * TICK
    angles_first = measure(freqs, offsets - start + glitch, RADIO_DISTANCE)
    angles_second = measure(freqs, -(offsets - start + glitch), RADIO_DISTANCE)

    # The master sends its angles over Bluetooth as 1 byte each, which rounds them
    # to steps of 360/256 = 1.4 degrees. The receiver's own angles stay exact.
    if real.master_starts: angles_first = np.round(angles_first / 360 * 256) * 360 / 256
    else: angles_second = np.round(angles_second / 360 * 256) * 360 / 256

    # Drop a few random tones. Sorting the kept indexes keeps them in time order.
    keep = np.sort(
        rng.permutation(len(steps))[:len(steps) - DROPPED_READINGS])

    # ticks includes the fixed hardware delay, which find_delay has to work out.
    # time and expected both refer to the last tone, not the first.
    return Struct(diffs=angle_diff(angles_first, angles_second)[keep],
                  freqs=freqs[keep], steps=steps[keep], sign=sign,
                  ticks=round((start + FIXED_DELAY) / TICK),
                  time=real.ms*MS + SWEEP_TIME,
                  expected=clock.offset + SWEEP_TIME * believed_ppm() * 1e-6)

def read_sweep(sweep, span = 0.05):
    # Turns the raw angles of a sweep into a clock offset.
    # span is how far (in ppm) to search on each side of the believed drift.

    # Same search as the -5 to 5 ppm loop near the top of the file, but much
    # narrower because the drift is already roughly known.
    ppm = sweep.sign * believed_ppm()
    best_error = np.inf
    for ppm_guess in np.arange(ppm - span, ppm + span, 0.002):
        error, clock_offset = try_ppm(ppm_guess, sweep.diffs, sweep.freqs, sweep.steps)
        if error < best_error:
            # The right drift leaves the straightest line of phase against frequency
            best_error = error
            best_guess = ppm_guess
            clock_offset_guess = clock_offset

    # try_ppm gives the offset at the first tone. Add the drift over the sweep to
    # get the offset at the last tone, which is what sweep.expected refers to.
    offset = clock_offset_guess * NS + SWEEP_TIME * best_guess * 1e-6

    # raw: whole ticks plus the phase remainder, with the fixed delay still included
    # offset: delay removed and sign undone, so it no longer depends on who started
    # residual: how far the measurement is from what the receiver predicted
    sweep.raw = sweep.ticks * TICK + offset
    sweep.offset = sweep.sign * (sweep.raw - clock.delay)
    sweep.residual = sweep.offset - sweep.expected

    # Before the lock there is no filter yet, so take each measurement at face value.
    # After the lock, stay_locked decides how much of the residual to use.
    if not clock.locked:
        clock.offset += sweep.residual
        clock.ppm = sweep.sign * best_guess
        clock.pulsing = True
    return sweep

def sweeps(count):
    # Yields up to count sweeps, about 200 ms apart, advancing simulated time between them.
    for _ in range(count):
        # The crystal has to hold still during a sweep, so steering pauses.
        # Use the setting closest to zero drift to wander as little as possible.
        if clock.locked:
            drifts = {abs(ppm + clock.trim): code for code, ppm in clock.settings.items()}
            clock.code = drifts[min(drifts)]
        this_sweep = sweep()

        # Temperature slowly changes the crystals, modeled as a small random walk
        real.ppm += rng.normal(0, 0.0001)

        # 10 ms for the sweep itself, then 40 ms for the master's angles to arrive.
        # The receiver can steer again during those 40 ms, but has no result yet.
        wait(10, sweeping=True)
        wait(40)

        # A lost sweep still takes up its time, the receiver just never sees it
        if rng.random() > LOST_SWEEPS:
            yield this_sweep
        wait(150)

def connection(seconds):
    # Yields every sweep of one Bluetooth connection, swapping who starts along the way.
    # It is a generator, so simulated time only advances when the receiver
    # asks for the next sweep.
    end = real.ms + seconds * 1000
    real.master_starts = True

    # A long first run without swaps, so the receiver can get its drift close
    yield from sweeps(24)

    # Four swaps for find_delay. The long last run leaves time to finish
    # find_delay, measure the crystal settings and lock.
    counts = [9, 9, 9, 109]
    while counts or real.ms < end:
        # Once the list is used up, keep swapping every 25 sweeps. Those swaps are
        # timed to begin 5 ms after a pulse.
        if not counts:
            wait(1005 - real.ms % 1000)
        real.master_starts = not real.master_starts

        # No sweeps happen while the boards are swapping
        wait(rng.integers(400, 500))
        yield from sweeps(counts.pop(0) if counts else 25)

# The receiver. It runs in stages: find_drift, find_delay, find_settings, stay_locked.
# All four take sweeps from the same connection, so each continues where the last stopped.

def set_code(code):
    # Changes the crystal setting. Each code is worth roughly 1.65 ppm, but it varies,
    # so this is only an estimate until the next sweep measures the real drift.
    clock.ppm += 1.65 * (code - clock.code)
    clock.code = code

def find_drift(incoming):
    # First rough estimate of the drift, using only the timers. They are too coarse
    # for a good offset, but over most of a second a tick of error is under 0.1 ppm.
    first = next(incoming)
    for sweep in incoming:
        time = sweep.time - first.time

        # Ticks from before and after a swap can't be compared, so start over
        if sweep.sign != first.sign:
            first = sweep
        elif time >= 0.8:
            # drift = change in offset / time, converted to ppm
            clock.ppm = sweep.sign * (sweep.ticks - first.ticks) * TICK / time / 1e-6

            # Refine it with the phases, searching wide since the estimate is rough
            return read_sweep(sweep, 0.3)

def find_delay(incoming, first):
    # Separates the fixed hardware delay from the real clock offset.
    # One direction alone can't tell them apart, since both just add to the reading.
    # Swapping who starts flips the sign of everything except the delay:
    #     raw = +-(offset + drift * t + bend * t^2) + delay
    history = [first]
    signs = [first.sign]

    # Collect until there were at least 4 swaps and the last 8 sweeps share a direction
    while np.sum(np.diff(signs) != 0) < 4 or len(set(signs[-8:])) > 1:
        history.append(read_sweep(next(incoming)))
        signs.append(history[-1].sign)

    # One row per sweep, one column per unknown: offset, drift, bend, delay.
    # The bend allows for the drift itself changing slowly. Only the delay is kept.
    rows = [[s.sign, s.sign * s.time, s.sign * s.time * s.time, 1] for s in history]
    clock.delay = robust_fit(rows, [s.raw for s in history])[3]
    print("crystal | delay", clock.delay / NS)

def find_settings(incoming):
    # Measures the real drift of 4 neighboring crystal settings, aiming for 2 on each
    # side of zero. steer() blends between them, so it needs both directions.
    lowest = clock.code - 1 if clock.ppm <= 0 else clock.code - 2
    for code in range(lowest, lowest + 4):
        set_code(code)

        # set_code only guesses the new drift, so the first sweep searches wider
        history = [read_sweep(next(incoming), 0.3 if i == 0 else 0.05) for i in range(8)]

        # Fit offset = start + drift * time. The slope is the drift of this setting.
        x = robust_fit([[1, s.time] for s in history], [s.offset for s in history])
        clock.settings[code] = float(x[1] / 1e-6)

def pid(clock, r):
    # Corrects the receiver's beliefs using the residual r. Strictly this is a PI
    # controller, there is no D term.

    # P: fix part of the offset now. Using less than all of it averages out noise.
    clock.offset += 0.6 * r

    # I: a residual that keeps coming back means the drift is wrong too. Dividing by
    # the 200 ms between sweeps turns the offset error into a drift error, in ppm.
    clock.trim += 0.12 * r / (200*MS) / 1e-6

def fix_delay(clock, residual, sign):
    # Refines the delay using the first sweep after a swap. A wrong delay makes the
    # reading jump by 2 times its error, because the sign in front of it flips.
    # Returns the part of the residual this didn't explain, for the pid to handle.
    clock.swaps += 1

    # Trust each new swap less as the estimate improves, but never below 5% so it
    # can still follow slow changes. The / 2 undoes the doubling.
    share = max(1 / (clock.swaps + 5), 0.05) * residual / 2

    # The old offset was skewed by the wrong delay too, so both are corrected
    clock.delay += sign * share
    clock.offset += share
    return residual - 2 * share

def stay_locked(incoming):
    # The final stage: follows the master until the connection runs out of sweeps.

    # Fix which tick to pulse on. From here steer() bends the crystal to bring the
    # offset to this tick, instead of pulse() picking the nearest tick each time.
    clock.ticks = round(clock.offset / TICK)
    clock.locked = True
    print("locked | settings", clock.settings)

    sign = 1 if real.master_starts else -1
    for sweep in incoming:
        residual = read_sweep(sweep).residual

        # Only call it locked after 10 sweeps in a row within 1 ns.
        # Once it reaches 10 it stays there, even if a later sweep is worse.
        if clock.good < 10:
            clock.good = clock.good + 1 if abs(residual) < 1*NS else 0

        # Skip sweeps that are clearly wrong, like the half tick glitches
        if abs(residual) > 5*NS:
            continue

        # The first usable sweep after a swap also says something about the delay
        if sweep.sign != sign:
            sign = sweep.sign
            residual = fix_delay(clock, residual, sign)
            print("swapped | delay", clock.delay / NS)
        pid(clock, residual)

# end of measuring section ------------------------------------------

for seconds in [50, 35]:
    clock = new_clock()
    pulse_errors = [] # filled in by pulse(), in ns, only once locked
    incoming = connection(seconds)

    first = find_drift(incoming)

    # board's estimated belief of the ppm
    while abs(clock.ppm) > 1:
        set_code(clock.code - round(clock.ppm / 1.65))
        first = find_drift(incoming)

    find_delay(incoming, first)
    find_settings(incoming)
    stay_locked(incoming)

    #plt.plot(pulse_errors)
    #plt.show()
    print("PPS pulses are off by ", np.mean(np.abs(pulse_errors)), "ns on average. connection lost")

    clock = new_clock()
    wait(3000)
