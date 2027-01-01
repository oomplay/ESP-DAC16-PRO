# Phase D — Analog measurement procedure (NOT PERFORMED — equipment list)

No analog measurement has been made in this project (no audio analyser or
quality ADC available). This is the procedure to execute when equipment
arrives. Instrument limitations must be printed with every result.

## Equipment

- Audio analyser OR a 24-bit USB audio interface (≥192 kHz) driven by
  REW / ARTA / Room EQ Wizard loopback macros. Examples with adequate floor:
  RME ADI-2/UMC204HD class (ADC floor ≈ −110 dBFS unweighted, SINAD ≈ 100+ dB).
- **Instrument floor check FIRST**: connect the analyser output to its own
  input through the measurement attenuator and record SNR/THD+N/ENOB of the
  analyser itself. Every DUT number below is quoted next to this baseline —
  the DUT (8-bit DAC, expected analog SINAD well below 60 dB) must sit far
  above the instrument floor for the numbers to be meaningful.
- Resistive divider between the ESP32 DAC and the analyser input:
  DAC full scale = 3.3 V (≈ +10.4 dBV). Divider 10 kΩ / 4.7 kΩ (ratio 0.32)
  puts the −6 dBFS sine (≈ 0.52 Vrms ≈ −5.6 dBV) at ≈ −15.4 dBV at the
  analyser — comfortable headroom. Use metal-film, measure its actual ratio
  and record it.

## DUT configuration

- Firmware: ESP-DAC16-PRO, `resetstats`, then the mode under test.
- Repeat the full sweep for each mode: `r1`, `r16`, `r32` (× `n0/n1/n2`,
  `d0/d1`). Power the board from its normal USB supply, phone connected and
  streaming during the measurement (or note if paused).

## Measurements (target table from the mission)

| # | Measurement | Method | Target acceptance |
|---|---|---|---|
| 1 | Noise floor | idle (silence), 20 Hz–20 kHz band, A-weighted + unweighted, RMS | record |
| 2 | SNR | RMS(1 kHz, −6 dBFS) / RMS(idle noise floor, same bandwidth) | record |
| 3 | THD | analyser harmonic readout at 2f–10f, 1 kHz −6 dBFS | record |
| 4 | THD+N | analyser THD+N, 22 kHz bandwidth, 1 kHz −6 dBFS | record |
| 5 | SINAD | analyser SINAD (or THD+N re-derivation) | record |
| 6 | ENOB | (SINAD − 1.76)/6.02 — computed from #5 only | record |
| 7 | Frequency response | `w` log sweep 100 Hz–15 kHz captured at the analyser; extend with stepped sines 20 Hz–20 kHz | flat within the ZOH+filter model |
| 8 | Crosstalk | drive L only (`l1` with mask, or analyser channel routing), measure R at 1 kHz | record dB |
| 9 | DC offset | idle DC at the analyser (after coupling cap) | < 10 mV |

## Reporting rules (integrity)

- Every number is reported as `DUT value (instrument floor: X, divider: Y,
  bandwidth: Z, weighting: W)`.
- Digital benchmark numbers (`benchmark/`) are NEVER mixed into analog
  results; the two tables stay in separate files.
- ENOB is computed ONLY from a measured SINAD — never from the firmware's
  digital estimates.
- Raw analyser exports are saved next to the result file
  (`measurements/analog_raw_*.csv`).

## Predicted sanity envelope (from the digital estimates, NOT a claim)

The best digital in-band SINAD estimate is 63.5 dB (F) / 56.8 dB (D); analog
SINAD will come out LOWER (DAC linearity + analog noise + supply). If a
measured number comes out ABOVE the digital estimate, suspect the instrument
chain (divider mismatch, clipping, ground loop) before celebrating.
