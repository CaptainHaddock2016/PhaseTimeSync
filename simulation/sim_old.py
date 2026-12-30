# Copyright (c) 2026 Abram Daniels
# SPDX-License-Identifier: MIT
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
CLK_OFFSET = 25*NS # seconds
CLK_PPM = 2
STEP_TIME = 130*US
RADIO_DISTANCE = 5 # meters

# noise generator
rng = np.random.default_rng(67)

def bluetooth_channels():
    # 2402 is BT channel base
    sweep_freqs = np.array(
        [2402 + c for c in range(2, 77) if c not in (23, 24, 25)]) # MHz
    return sweep_freqs * 1_000_000 # Hz

def measure(freq, relative_clock_offset:float, distance:float, noise_deg:float = 5):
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
    sig = rng.normal(0, noise_deg, size=np.shape(freq))

    return (clock_offset_angle + distance_offset_angle + sig) % 360

def angle_diff(master_reading, slave_reading):
    # subtracting the angles cancels out the distance and leaves 2 * clock_angle
    return (master_reading - slave_reading) % 360

def angle_sum(master_reading, slave_reading):
    # subtracting the angles cancels out the distance and leaves 2 * clock_angle
    return (master_reading + slave_reading) % 360

#master_reading = measure(BT_BASE_FREQ, 10 * (1/1_000_000_000), 500, 5)
#slave_reading = measure(BT_BASE_FREQ, -10 * (1/1_000_000_000), 500, 5)

#print(master_reading, slave_reading, angle_diff(master_reading, slave_reading))

SWEEP_FREQS = bluetooth_channels()

# i should make these objects
angles_master = measure(SWEEP_FREQS, CLK_OFFSET, RADIO_DISTANCE)
angles_slave = measure(SWEEP_FREQS, -CLK_OFFSET, RADIO_DISTANCE)

raw_diffs = angle_diff(angles_master, angles_slave) # cut out the distance

# Fit the line

# since the angle wraps around after 360 degrees we need to push them up
# into a line for linear regression

clean_diffs = [raw_diffs[0]]

# np.unwrap but with prediction to account for the bluetooth frequency jumps

i = 1
k = 0
for angle in raw_diffs[1:]:
    if i == 1: delta = 0
    else:
        delta = (clean_diffs[-1] - clean_diffs[0]) / (SWEEP_FREQS[i-1] - SWEEP_FREQS[0])
    predicted = clean_diffs[-1] + delta * (SWEEP_FREQS[i] - SWEEP_FREQS[i - 1])
    error = (angle + k) - predicted
    if error > 180:
        k -= 360 * round(error / 360) 
    elif error < -180:
        k += 360 * round(-error / 360)
    clean_diffs.append(angle + k)
    i += 1

# calculate the angle delta per Hz. deg/Hz
slope, intercept = np.polyfit(SWEEP_FREQS, clean_diffs, 1)

clock_offset = (slope / 360) / 2 # see line 46
print(clock_offset / NS)
