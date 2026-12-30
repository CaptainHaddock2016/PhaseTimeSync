# Copyright (c) 2026 Abram Daniels
# SPDX-License-Identifier: MIT
"""Simulated phase measurements: one frequency, then 10 MHz steps with two clock offsets."""
import matplotlib.pyplot as plt
import numpy as np

UNIT, UNIT_NAME = 1e-12, "ps"  # for microseconds: 1e-6, "µs"
NOISE_DEG = 1.0                # made-up measurement noise
START_MHZ = 2402

rng = np.random.default_rng(1)
shot = np.arange(1, 9)
same = np.full(8, START_MHZ)
steps = START_MHZ + 10 * np.arange(8)


def measure(freq_mhz, offset):
    """Phase difference in degrees, 0 to 360, with noise."""
    turns = 2 * freq_mhz * 1e6 * offset * UNIT
    return (turns * 360 + rng.normal(0, NOISE_DEG, len(freq_mhz))) % 360


panels = [
    (shot, same, 250, f"8 times on {START_MHZ} MHz\noffset 250 {UNIT_NAME}", "Measurement number"),
    (steps, steps, 250, f"10 MHz steps\noffset 250 {UNIT_NAME}", "Frequency (MHz)"),
    (steps, steps, 500, f"10 MHz steps\noffset 500 {UNIT_NAME}", "Frequency (MHz)"),
]

fig, axes = plt.subplots(1, 3, figsize=(12, 4), sharey=True, layout="constrained")
for ax, (x, freq, offset, title, xlabel) in zip(axes, panels):
    ax.plot(x, measure(freq, offset), "o-", color="#2a78d6", linewidth=1.5, markersize=7)
    ax.set(title=title, xlabel=xlabel, xticks=x)
    ax.tick_params(axis="x", rotation=45 if x is steps else 0)
    ax.grid(alpha=0.25)
    ax.spines[["top", "right"]].set_visible(False)
axes[0].set(ylabel="Phase difference (degrees)", ylim=(0, 360), yticks=range(0, 361, 45))
fig.suptitle("Simulated phase measurements")
fig.savefig("phase_demo.png", dpi=150)
plt.show()
