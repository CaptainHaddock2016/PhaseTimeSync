# PhaseTimeSync
PhaseTimeSync synchronizes the clocks of two off-the-shelf Bluetooth enabled boards to within a nanosecond, typically about 0.3 ns, with no wired connection. In does this by repurposing Channel Sounding, a Bluetooth 6.0 feature designed to measure distance, to measure time instead.

![Oscilloscope capture of both boards' pulses](measurements/VcloadCxmt_10x_safe_2026-12-22_1_161109.png)
*Pulse outputs from the two boards, 4 ns per division.*

## Results

| Metric (105 pulses) | Value |
|---|---|
| Mean offset | 327 ps |
| Standard deviation | 322 ps |
| Min / max | -433 ps / 1.183 ns |


Measured with a Rohde & Schwarz MXO 5 oscilloscope (5 GSa/s) using its channel-to-channel delay measurement on the two boards' pulse outputs, over 105 pulses for this particular run.

## Why I built it

This project was originally meant for syncing the reference clocks of nearby SDR receivers so they could work together into a single, phased array. At 458 ps RMS, the sync is good enough for
arrays up to roughly 200 MHz. Higher frequencies would need less jitter and additional calibration. 

## How it works

1. Every 200 ms, the initiator and reflector send each other unmodulated tones across the 2.4 GHz band, as defined by Bluetooth Channel Sounding. For each tone, the radio reports an I/Q sample, and its phase is atan2(Q, I). Each board also captures the end of its last tone on a 16 MHz hardware timer (62.5 ns ticks). This ties the radio's phase measurements to the timer that generates the output pulse. The capture must land on the correct tick, since an error of one tick would shift the result by 62.5 ns. On the Nordic nRF54L15, The timer and radio share a crystal, which keeps the capture consistent.
2. The master sends its phases and timestamp to the receiver, which subtracts the two boards' phases on each of the (72 ideally) channels. A clock offset Δt produces a phase difference of 2·f·Δt cycles, so it appears as a slope across frequency. The factor of 2 is a by-product of the difference, since the offset is measured with opposite signs at each end. The crystals' drift a must also be taken into account. The receiver tries many different values for crystal drift (in ppm), and for each one it subtracts the phase shift that the drift would have caused and finds the linear regression¹ error. The slope gives the time offset between the two radios, which is added to the difference between the boards' timestamps to get the full clock offset. With 1 MHz channel spacing, the slope would repeat every 500 ns, but the radios start within about 100 ns of each other because the reflector sets its timings based on the initiator's packets (Channel Sounding), so there is almost always only one valid answer.
3. Each result from step 2 contains the clock offset plus a fixed delay (travel time has already been cancelled out), which comes mostly from the radio hardware. To compensate, the boards swap the initiator and reflector roles. Swapping roles flips the sign of the clock offset, but the delay stays the same:
   - Master initiates: A = delay + offset
   - Receiver initiates: B = delay − offset

Delay = (A + B) / 2 and offset = (A − B) / 2. The boards swap roles four times at startup to measure the hardware delay, then every 25 sweeps (about 5 seconds) once locked, to keep correcting it. Note that this method only takes into account delay that is consistent between the two boards and does not account for any difference between delays.
4. Since the actual hardware timer is too coarse and we want drift to be compensated for, the receiver corrects its clock by tuning its 32 MHz internal crystal, which has 64 load capacitance settings. From tests, each step changes the crystal's frequency by about 1.65 ppm. This is too coarse to steer to match the master while keeping on only one fixed setting. To overcome this, a duty cycle is implemented where two neighboring settings share a millisecond to get the average ppm it needs to match the master's crystal. The receiver first measures its own drift at several settings, finds the optimal min and max values, then switches between two neighbors within each 1 ms slot. The time spent on each controls the average frequency (ppm) of the crystal, much like PWM. A PI controller compares each sweep's result with the predicted offset and corrects the offset and drift estimates. During a sweep, the crystal stays on one setting so that switching doesn't disturb the measurement. Because the crystal also drives the 16 MHz timer, tuning allows the timer's ticks to be adjusted by much less than its own period of 62.5 ns. The timer then drives the 1 PPS pin directly in hardware, so software paths don't add jitter.
¹The firmware uses a grid search for robustness

![Simulated phase difference](simulation/sim_phase_difference.png)
Simulated phase **difference** between two boards. At a single carrier frequency (left), the phase stays flat and is ambiguous. Stepping the carrier by 1 MHz at a time (middle, right) makes the phase climb, and the slope gives the offset: 50 ns of clock difference climbs 2.5x as fast as 20 ns. 

## Build and run

Needs two nRF54L15 with radio enabled (DKs work best) and nRF Connect SDK v3.3.1.

```bash
west build -d build-master -b nrf54l15dk/nrf54l15/cpuapp -- -DEXTRA_CONF_FILE="roles/master.conf;roles/phase_sync.conf"
west build -d build-receiver -b nrf54l15dk/nrf54l15/cpuapp -- -DEXTRA_CONF_FILE="roles/receiver.conf;roles/phase_sync.conf"
```

## Repo guide

- `src/phase_clock.c`: Offset estimation and crystal control
- `src/phase_sync.c`: Phase exchange and PPS demo
- `simulation/`: Original proof and simulations

## Credits

Built on Nordic Semiconductor's Bluetooth ISO time sync sample. Files
with a Nordic copyright header are theirs, some with my changes. This project's code
is MIT licensed, and Nordic's is under the license in `LICENSES/`.

Thanks to Nathan Dusciuc for his assistance with the oscilloscope measurements, including calibration, and to Daniel Engel for suggesting the use of a PI control loop over my rudimentary proportional-only controller to tune the crystal.
