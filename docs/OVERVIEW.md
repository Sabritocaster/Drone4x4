# Drone4x4 — How it works

This document explains the idea behind Drone4x4 and how the pieces fit together. For build
instructions, commands and ordering details, see the [README](../README.md).

## The idea in one paragraph

Small drones are loud in a very particular way: each propeller blade chops the air at a steady
rate, which produces a strong tone (the *blade-pass frequency*, typically 70–420 Hz) plus a
comb of its harmonics. Drone4x4 listens with 16 microphones arranged in a 4×4 grid. Because the
microphones are a few centimetres apart, a sound from any given direction reaches each of them at
a slightly different time. By testing every possible direction and checking which one makes the
16 signals line up best, the system finds where the sound is coming from. It then checks whether
the sound from that direction has the harmonic "comb" of a propeller, and reports
*drone / no drone* together with azimuth and elevation.

## Signal chain

```
 Sound ─► 16 MEMS mics ─► ESP32-S3 ─────────► USB ─► Host computer (Python)
          (I2S, 24 bit)   capture + packing          beamforming → direction
                                                     harmonic test → drone?
                                                     tracker → smooth output
```

### 1. Microphones and the array

- 16 digital I2S MEMS microphones (TDK ICS-43434 on the main PCB, or INMP441 modules for the
  prototype and carrier boards).
- Laid out on a 4×4 grid with 40 mm pitch (120 mm total aperture).
- Pitch is a trade-off: half a wavelength at 4.3 kHz is 40 mm, so frequencies above that would
  create ambiguous "ghost" directions (spatial aliasing). The software therefore only uses
  800–4000 Hz. A wider pitch would sharpen the direction estimate but lower that ceiling.
- `hardware/array_geometry.json` maps each channel to its physical position; the host software
  reads it, so the same code works for every board variant.

### 2. Capturing 16 channels on an ESP32-S3

Each I2S data line carries two microphones (left and right slot), so 16 mics need 8 data lines.
A normal ESP32 I2S port can only read one or two lines, so the trick here is:

- **I2S0 only generates clocks**: BCLK at 1.024 MHz and WS (word select) at 16 kHz, shared by all mics.
- **The LCD_CAM peripheral** (meant for cameras) samples a parallel bus on an external clock. The
  8 data lines plus WS are wired to its inputs and latched on every BCLK edge, with DMA writing the
  result to memory.
- `firmware/src/decode.c` turns that raw bit stream back into 16 PCM channels (de-interleaving
  each bit position), converts 24-bit samples to 16-bit with adjustable gain, and packs them.
- Because every channel is latched on the same clock edge, the channels are perfectly
  synchronised — which is essential, since direction finding depends on microsecond-level delays.

Data rate: 16 channels × 16 kHz × 16 bit = 64 kB/s, sent over the S3's native USB port in packets
(`D4PK` magic, sequence number, sample rate, gain shift, resync and drop counters). The ESP32 does
no signal processing beyond this.

### 3. Direction finding (host, `host/drone4x4/dsp.py`)

The method is **steered response power (SRP)**, i.e. frequency-domain delay-and-sum beamforming:

1. Split each block of audio into short FFT frames for all 16 channels.
2. Scan a grid of candidate directions over the hemisphere (expressed as direction cosines *u, v*).
3. For each direction, phase-shift every channel by the delay a plane wave from that direction
   would have, then sum them.
4. Divide the power of the sum by the total channel power. This *coherence* is ~1 for a single
   distant source and ~1/16 for diffuse noise.
5. The peak of this map is the estimated direction; a weighted centroid around it refines it
   beyond the grid spacing.

Frequency bins that stand out sharply from their neighbours (tonal content) get extra weight, so
propeller tones dominate the map more than broadband wind or traffic noise.

The `(u, v)` result is converted to azimuth/elevation depending on how the board is mounted:
lying flat looking at the sky (`--mount up`, default) or standing upright facing the horizon
(`--mount front`).

### 4. Is it a drone? (`harmonic_score`)

Once a direction is chosen, the software steers the array to it and computes the spectrum of the
aligned sum. It then tries every candidate fundamental frequency *f0* between 70 and 420 Hz and
measures how much the bins at *f0, 2·f0, 3·f0 …* stick out above the local noise floor.

- Score ≈ 0–2 dB with no drone, typically > 6 dB with one.
- A detection requires both **harmonic score ≥ 5 dB** and **spatial contrast ≥ 2.4** (the sound
  really comes from one direction).

This is a hand-written rule, not a trained classifier. Other harmonic sources (motorcycles, lawn
mowers, generators) can trigger it; thresholds should be tuned with real recordings.

### 5. Tracking

A small tracker smooths the output:

- **M-of-N logic**: a target is reported as active only if it was detected in 3 of the last 5 blocks.
- **Exponential smoothing** of the direction, with a gate that resets the track on large jumps.

## What the system can and cannot tell you

| Can | Cannot |
|---|---|
| Direction (azimuth, elevation) of the loudest harmonic source | Distance — a single planar array only sees direction |
| Whether that source looks like a propeller | Reliably tell a drone from other engines |
| Fundamental (blade-pass) frequency | Separate two drones that are close in angle |

Getting a position requires either two arrays some 20–50 m apart (their direction rays are
intersected by `geometry.triangulate`) or an assumed altitude.

Angular resolution is coarse: the beam is ~60° wide at 2 kHz and ~30° at 4 kHz, but the peak
location is much more precise than the beam width — 2–5° error in simulation for a single source.

## Hardware variants

All variants share microphone positions and channel order, so firmware and software are the same
(the single-sided board only changes ESP32 pin assignments, selected with the `tekyuz` build).

1. **Prototype** — 16 INMP441 modules on a 3D-printed plate, wired with jumpers. Fastest way to
   validate the firmware on real hardware.
2. **INMP441 carrier board** (2-layer or single-sided for local etching) — the same modules
   soldered onto a PCB; no SMD assembly needed.
3. **Main PCB** — 16 ICS-43434 SMD microphones assembled at the factory; front side flat and
   component-free, ESP32-S3-DevKitC plugged in on the back.

The PCBs, schematics and 3D enclosure are all generated from Python scripts (`hardware/gen_*.py`,
`mechanical/gen_models.py`), so dimensions such as pitch or board size can be changed by editing
parameters and regenerating.

## Development without hardware

`host/drone4x4/sim.py` synthesises quadcopter-like sound (blade-pass harmonics per rotor plus
broadband noise), propagates it to each microphone with the correct fractional delays, and adds
noise or a second interfering source. `python3 host/live.py --sim` runs the full pipeline on a
virtual drone circling overhead, and `host/tests/test_host.py` checks direction accuracy and
detection on simulated data.

## Project status

Designed and verified in simulation and on the PC; **not yet verified on physical hardware**. See
the status table in the [README](../README.md#status-what-is-verified-and-what-is-not).
