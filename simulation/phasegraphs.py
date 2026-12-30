# Copyright (c) 2026 Abram Daniels
# SPDX-License-Identifier: MIT
import matplotlib.pyplot as plt
import numpy as np

BT_BASE_FREQ = 2404 * 1_000_000 # 2404 MHz
CLK_OFFSET = 250 * (1/1_000_000) # 250 μs
C = 299_792_458 # wave speed

# helpful constants
MS = 1/1_000
US = 1/1_000_000
NS = 1/1_000_000_000
PS = 1/1_000_000_000_000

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

#master_reading = measure(BT_BASE_FREQ, 10 * (1/1_000_000_000), 50, 5)
#slave_reading = measure(BT_BASE_FREQ, -10 * (1/1_000_000_000), 50, 5)

#print(master_reading, slave_reading, master_reading-slave_reading)

fig, axes = plt.subplots(1, 3, figsize=(10, 4), sharex=True, sharey=True, layout="constrained")

# 72 channel sweep, 1 MHz steps
steps = np.arange(72)
#x = np.arange(BT_BASE_FREQ, 72_000_000 + BT_BASE_FREQ, 1_000_000)
x = bluetooth_channels()

# non-changing 72 channel sweep... ambiguous 
constant_x = np.full(72, BT_BASE_FREQ)
y_master = measure(constant_x, 20*NS, 5)
y_slave = measure(constant_x, -20*NS, 5)
y = angle_diff(y_master, y_slave)

axes[0].plot(steps, y, "o-")
axes[0].set(title="20 ns offset. No c. wave shifts", xlabel="Carrier Frequency", ylabel="Carrier wave phase")
axes[0].grid(alpha=0.25)

y_master = measure(x, 20*NS, 5)
y_slave = measure(x, -20*NS, 5)
y = angle_diff(y_master, y_slave)

axes[1].plot(steps, y, "o-")
axes[1].set(title="20 ns offset. 1 MHz c. wave shifts", xlabel="Carrier Frequency")
axes[1].grid(alpha=0.25)

y_master = measure(x, 50*NS, 5)
y_slave = measure(x, -50*NS, 5)
y = angle_diff(y_master, y_slave)

axes[2].plot(steps, y, "o-")
axes[2].set(title="50 ns offset. 1 MHz c. wave shifts", xlabel="Carrier Frequency")
axes[2].grid(alpha=0.25)

fig.suptitle("Simulated phase difference")
fig.savefig("sim_phase_difference.png", dpi=150)
plt.show()
