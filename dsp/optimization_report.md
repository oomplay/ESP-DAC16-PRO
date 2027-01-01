# Phase B — DSP optimization report (measured, R=32 focus)

Baseline: ESP-DAC16 (bench captured 2027-01-01, see ../AI/ESP-DAC16/benchmark/).
PRO changes and their measured effect (same board, same bench, same signal):

| Config | DAC16 (-Os) | DAC16-PRO (-O2) | Saving |
|---|---:|---:|---:|
| A base R=1 | 94.5 cyc/byte (3.5%) | 89.9 cyc/byte (3.3%) | -5% |
| B R=8 d+NS1 | 79.5 (23.4%) | 67.5 (19.9%) | -15% |
| C R=16 d+NS1 | 75.5 (44.4%) | 61.6 (36.2%) | -18% |
| D R=32 d+NS1 | 73.5 (86.5%) | **58.7 (69.0%)** | **-17.5 pts** |
| E R=32 d+NS2 | 77.3 (90.9%) | 60.2 (70.8%) | -20 pts |
| F R=32 NS2 no dither | 59.9 (70.4%) | 53.6 (63.1%) | -7 pts |
| G R=64 d+NS2 | 76.3 (179.6%) | 58.7 (138.1%) | still impossible |

Quality cross-check (must be identical — it is): A errRMS/inbBox 0.284/0.284,
B 0.579/0.153, C 0.579/0.105, D 0.577/0.073, E 0.818/0.074, F 0.706/0.018 —
all reproduce the DAC16 values to the printed precision. The optimisation is
purely computational.

## What was changed

1. **Whole-TU `-O2`** via `#pragma GCC optimize ("O2")` (the Arduino ESP32
   core compiles sketches with `-Os`). This is the entire measured win: GCC
   schedules the hot integer loops better at -O2 (fewer spills, better use of
   the load/store pipeline). No algorithm changed.
2. Runtime monitor added (chunk wall-time, BT packet stats, callback
   intervals, ring occupancy, heap watermark) - measurement only, outside the
   metrics path.

## What was tried and rejected / not applicable

- **SIMD**: ESP32-D0WD (Xtensa LX6) has no integer SIMD for this workload
  (only the MAC coprocessor and the NSU divider; the DSP is already
  division-free and multiply-light). Not applicable - documented, not faked.
- **R=64**: still refused - driver rejects 2.8224 MHz on both clock sources
  (on-device probe in ../AI/ESP-DAC16/docs/driver_investigation.md) and 138%
  CPU even after -O2.
- **Reducing dither amplitude or skipping dither** would cut CPU further but
  degrades audio (signal-correlated distortion) - rejected per project rules.
- **Generator path** (test tones): selftest at R=32 improved from 122% to
  96% of real time (2,713,846 vs 2,822,400 B/s consumed) - test tones are
  now nearly gap-free at R=32; the Bluetooth streaming path (69% + ring
  copy + writes) has ~30% headroom.

## DMA buffer scheduling

Ring: 16 x 1 KB descriptors (16 KB = 5.8 ms at the R=32 input rate).
dsp_convert streams through a 4 KB buffer flushed mid-chunk; the blocking
`dac_continuous_write` is the pacing mechanism. Measured during the stress
run (see benchmark/stress30_result.txt): zero dma timeouts, ring occupancy
matches the A2DP packet cadence. The 5.8 ms ring + 270 ms PCM jitter ring
absorb A2DP packet jitter with the same margins DAC16 demonstrated.
