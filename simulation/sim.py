# Copyright (c) 2026 Abram Daniels
# SPDX-License-Identifier: MIT
# Phase simulation 
# Authors: Abram Daniels, June 2026

import matplotlib.pyplot as plt
import numpy as np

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

# protocol negotiated
STEP_TIME = 130*US # CS

# noise generator
rng = np.random.default_rng(67)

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
