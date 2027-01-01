# PhaseTimeSync
PhaseTimeSync synchronizes the clocks of two off-the-shelf Bluetooth enabled boards to within a nanosecond, typically about 0.3 ns, with no wired connection. It does this by repurposing Channel Sounding, a Bluetooth 6.0 feature designed to measure distance, to measure time instead.

![Oscilloscope capture of both boards' pulses](measurements/VcloadCxmt_10x_safe_2026-12-22_1_161109.png)
*Pulse outputs from the two boards, 4 ns per division.*

## Results

(measurements taken on 12-31-2026)

| Metric (828 pulses) | Value |
|---|---|
| Mean offset\* | 41 ps |
| Standard deviation | 359 ps |
| RMS | 361 ps |
| Min / max | -1.686 ns / 1.200 ns |

\*The mean offset is far lower than the RMS because most of the error is about equally positive and negative, which averages it out to zero over time. 

Measured with a Rohde & Schwarz MXO 5 oscilloscope (5 GSa/s) using its channel-to-channel delay measurement on the two boards' pulse outputs, over 828 pulses for this particular run.

## Why I built it

This project was originally meant for syncing the reference clocks of nearby SDR receivers so they could work together into a single, phased array. At 458 ps RMS, the sync is good enough for
arrays up to roughly 200 MHz. Higher frequencies would need less jitter and additional calibration. 

## How it works

```mermaid 
flowchart TD
    subgraph M["Master (reference)"]
        MC["32 MHz crystal<br/>free running"]
        MT["Hardware timer<br/>62.5 ns ticks"]
        MR["Radio<br/> 72~ tones"]
        MP["1 PPS output"]
        MC --> MT
        MC --> MR
        MT --> MP
    end

    subgraph R["Receiver (adjusts to match master)"]
        RR["Radio<br/>72~ tones"]
        RE["Offset estimator<br/>subtracts phases"]
        RPI["PI controller<br/>offset and drift"]
        RC["32 MHz crystal<br/>continuously tuned"]
        RT["Hardware timer<br/>62.5 ns ticks"]
        RP["1 PPS output"]
        RR --> RE
        RE --> RPI
        RPI --> RC
        RC -->|feedback| RR
        RC --> RT
        RT --> RP
    end

    O["Oscilloscope"]

    MR <-->|tones| RR
    MR -->|"phases and<br/>timestamp"| RE
    MP --> O
    RP --> O
```
Simplified overview

1. Every 200 ms, the initiator and reflector send each other unmodulated tones across the 2.4 GHz band, as defined by Bluetooth Channel Sounding. For each tone, the radio reports an I/Q sample, and its phase is atan2(Q, I). Each board also captures the end of its last tone on a 16 MHz hardware timer (62.5 ns ticks). This ties the radio's phase measurements to the timer that generates the output pulse. The capture must land on the correct tick, since an error of one tick would shift the result by 62.5 ns. On the Nordic nRF54L15, The timer and radio share a crystal, which keeps the capture consistent.
2. The master sends its phases and timestamp to the receiver, which subtracts the two boards' phases on each of the (72 ideally) channels. A clock offset Δt produces a phase difference of 2·f·Δt cycles, so it appears as a slope across frequency. The factor of 2 is a by-product of the difference, since the offset is measured with opposite signs at each end. The crystals' drift a must also be taken into account. The receiver tries many different values for crystal drift (in ppm), and for each one it subtracts the phase shift that the drift would have caused and finds the linear regression¹ error. The slope gives the time offset between the two radios, which is added to the difference between the boards' timestamps to get the full clock offset. With 1 MHz channel spacing, the slope would repeat every 500 ns, but the radios start within about 100 ns of each other because the reflector sets its timings based on the initiator's packets (Channel Sounding), so there is almost always only one valid answer.
3. Each result from step 2 contains the clock offset plus a fixed delay (travel time has already been cancelled out), which comes mostly from the radio hardware. To compensate, the boards swap the initiator and reflector roles. Swapping roles flips the sign of the clock offset, but the delay stays the same:
   - Master initiates: A = delay + offset
   - Receiver initiates: B = delay − offset

Delay = (A + B) / 2 and offset = (A − B) / 2. The boards swap roles four times at startup to measure the hardware delay, then every 25 sweeps (about 5 seconds) once locked, to keep correcting it. Note that this method only takes into account delay that is consistent between the two boards and does not account for any difference between delays (or mismatches between delays).

Ideally, this is the idea: 
|                                      | Travel time | Clock offset | Result   |
| ------------------------------------ | ----------- | ------------ | -------- |
| Add the readings (normal use)        | Doubles     | Cancels      | Distance |
| Subtract the readings (this project) | Cancels     | Doubles      | Time     |

4. Since the actual hardware timer is too coarse and we want drift to be compensated for, the receiver corrects its clock by tuning its 32 MHz internal crystal, which has 64 load capacitance settings. From tests, each step changes the crystal's frequency by about 1.65 ppm. This is too coarse to steer to match the master while keeping on only one fixed setting. To overcome this, a duty cycle is implemented where two neighboring settings share a millisecond to get the average ppm it needs to match the master's crystal. The receiver first measures its own drift at several settings, finds the optimal min and max values, then switches between two neighbors within each 1 ms slot. The time spent on each controls the average frequency (ppm) of the crystal, much like PWM. A PI controller compares each sweep's result with the predicted offset and corrects the offset and drift estimates. During a sweep, the crystal stays on one setting so that switching doesn't disturb the measurement. Because the crystal also drives the 16 MHz timer, tuning allows the timer's ticks to be adjusted by much less than its own period of 62.5 ns. The timer then drives the 1 PPS pin directly in hardware, so software paths don't add jitter.
¹The firmware uses a grid search for robustness

![Simulated phase difference](simulation/sim_phase_difference.png)
Simulated phase **difference** between two boards. At a single carrier frequency (left), the phase stays flat and is ambiguous. Stepping the carrier by 1 MHz at a time (middle, right) makes the phase climb, and the slope gives the offset: 50 ns of clock difference climbs 2.5x as fast as 20 ns. 

From simulations: 
<br>
![alt text](reference/image-2.png)

Hardware results compared with Simulations:
<br>
![alt text](reference/image-3.png)

The measured error is about 4x larger. There is an offset of about 361 ps (RMS), which comprises of errors that the control loop does not see. Possible causes:
(a) Different circuit delays on the 2 boards (intiator/reflector swaps can't cancel these, and the sims assume that the boards are identical)
(b) Scope Measurement setup, cable or probe differences. The pulse edge is slow so a small (50mV) diffrence could be in the range of 0.3ns. This is because the time delta is calculated by measuing the difference between each signal passing the voltage theshold. Any error (such as a slower rise time on one board's PPS output, or a discrepancy in voltage thresholds between scope channels) would shift the measured time delta: meaningfully contributing to that 360~ ps. (Both these causes, which would be generally constant, are yet to be verified)
The large standard deviation is likely because of more noise than the simulation models assume, plausibly even noise from the osciloscope itself.

Project highlights:
1. Bluetooth Channel Sounding, which is used for ranging, is being used here for measuring timing.
2. Tuning the crystal oscillator affects both the hardware timer and the radio's carrier wave. According to Nordic's documentation, the crystal's load capacitance is meant to be set once, before it starts. But in my tests, the load capacitance could still be changed while running, this allows it to be continuously tuned (via a PI control loop).
3. Accurate Bluetooth time syncing typically uses isochronous channels (ISO), where sync is acheived via packet timestamps (hardware timestamps) and are therefore good to a few microseconds (1-20 us typically). This project instead bypasses that by measuring the phase of Bluetooth Channel Sounding tones. A hardware timer captures when the tones end to the nearest 62.5 ns (to resolve the hardware timer's offset or "coarse" offset), and the phase measurements narrow the offset to well under a nanosecond (360~ ps RMS).
4. The simulation and firmware generally account for poor measurements and therefore tolerates lost sweeps, disruption, random noise, etc. Hardware delay common between the two boards are calculated by having the boards swap roles since it flips the signs of the clock offset* but not the delay. 
5. The full simulation of the protocol is in Python and can be run on any computer: see `simulation/`. (There are slight implementation differences between the simulation and the deployed firmware, such as a slightly more robust fitting method and protocol recovery methods). Note that the simulation is a little idealistic, it assumes that both boards have the same hardware delay and does not take into account clock jitter for example.
\* And any delay that differs between the two boards

Limitations: 
1. Sync probably looks the very best with the 1 PPS pulse. The crystal isn't being tuned during the sweep (it would interfere with the radio), so the clocks can drift during the sweep (the sweep is 10~ms each). The firmware aims for the smallest error when the pulse fires. 
2. Phase array use is currently untested. The drift between pulse wold need to be corrected or removed if the use is continuous. 
3. No corrections applied for board differences. This is a characterization and exercise that needs to be done to remove mismatched delays.
4. The current build supports only 1 Master and 1 Receiver
5. One of the first sweeps after each start is off by about 31 ns, which equals one cycle of the 32 MHz crystal. The firmware detects and discards it, but the cause isn't known.

Future work: 
1. Find the true source of the 360 ps jitter. Testing a single board's PPS output with both probes will isolate the scope's own biases. 
2. Test this in an anechoic chamber would rule out reflections and Wi-Fi interferance, which uses the same spectral band... but not scope (#1) or crystal jitter.
3. Run longer tests over hours, and across temperature, distance and interference.
4. Find why the 31 ns error happens after a first sweep. I suspect this has to do with the fact that one period of the 32 MHz crystal is 31.25 ns.
5. Deploy several receivers with one master, which was this project's original goal.
6. Move to a better board with a more stable crystal. Although, the specific set of features that nRF54L15 provides is critical for this project since much of the protocol assumes those features are available. 


## Build and run

Needs two nRF54L15 with radio enabled (DKs work best) and nRF Connect SDK v3.3.1.

Compile the firmware:

```bash
west build -d build-master -b nrf54l15dk/nrf54l15/cpuapp -- -DEXTRA_CONF_FILE="roles/master.conf;roles/phase_sync.conf"
west build -d build-receiver -b nrf54l15dk/nrf54l15/cpuapp -- -DEXTRA_CONF_FILE="roles/receiver.conf;roles/phase_sync.conf"
```

## Repo guide

- `src/phase_clock.c`: Offset estimation and crystal control
- `src/phase_sync.c`: Phase exchange and PPS demo
- `simulation/`: Original proof and simulations
- `measurements/`: Lab measurements

## Credits

Built on Nordic Semiconductor's Bluetooth ISO time sync sample. Files
with a Nordic copyright header are theirs, some with my changes. This project's code is MIT licensed, and Nordic's is under the license in `LICENSES/`.

Thanks to Nathan Dusciuc and Daniel Engel for their assistance with the measurements, including help with scope calibration. Specific thanks to Daniel Engel for suggesting the use of a PI control loop over my rudimentary proportional-only controller to tune the crystal.

AI use disclosure: 
GitHub CoPilot and Codex (OpenAI) were used extensively in the firmware port (`src/` and `tests/`), especially in the C implentations of Numpy methods used in the simulations.  ChatGPT (OpenAI), and Claude (Anthropic) were used in research, board tests (in `tools/`) and to help in further understanding specifics of signal theory and board documentation. Claude Code, Codex, and GitHub CoPilot were used in the newest simulation script to:
1. implement some of the new features that were required after board tests and 
2. verify that the role-swapping and last tone timestamping were plausible methods of measuring coarse offset and fixed (shared) delay.

Additionally, the flowchart above was formatted by Claude and the build commands were provided by Claude.