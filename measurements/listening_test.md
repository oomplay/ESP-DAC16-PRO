# Phase E — R16 vs R32 listening test procedure + pop-free switching

## Firmware support (implemented in ESP-DAC16-PRO)

- Commands: `r16`, `r32`, `s` / `stats`, `resetstats`, `t` / `selftest`,
  `w` / `sweep`, `l1..l4`, `q`, `+`/`-`/`m`, `h`.
- **Pop-free R switch**: switching R no longer cuts the channel while audio
  flows. Sequence measured in the code path: 18 silent chunks (~105 ms) with
  the fade target 0 → output reaches mid-scale code 128 → DAC channels
  rebuilt (fresh 16 KB ring prefilled with code 128) → DSP state reset →
  next real audio fades in over ~94 ms. Verified on-board: switching
  r16→r32→r16 produced **0 dma_timeouts** and no reset (monitor with
  `resetstats` → switch → `s`).
- Latency note: switching R rebuilds the DMA ring, so the change lands after
  the fade-out (~105 ms) — audible as a soft dip, not a click.

## A/B listening procedure (user-executed)

1. Let the phone connect and stream music at comfortable volume.
2. `resetstats` → `r16` → listen 2 min → note: treble smoothness, low-level
   detail (quiet passages), hiss/graininess.
3. `r32` → same passage → same notes. `r16`/`r32` alternating on the same
   track avoids memory bias; mark levels with `+`/`-` to keep loudness equal
   (level differences masquerade as quality differences).
4. Low-level checks: `l3` (1 kHz at −60 dBFS) and `l4` (−72 dBFS) at each R —
   quantisation grain is most audible on decaying low-level tones; then the
   `w` sweep (listen for the noise floor rising at the top end).
5. Record observations in `measurements/listening_notes.md` (created empty —
   subjective results must come from ears, not from the digital benchmarks).
6. After the session: `s` — confirm underruns/overruns/dma_to = 0 for the
   streaming period (no dropouts to confound the listening).

## What the digital benchmarks already establish

- In-band error (boxcar): R=16 d+NS1 0.105 LSB → R=32 0.073 LSB (+4.4 dB).
- The dither floor moves down as 1/√R: graininess on low-level signals
  should reduce audibly at R=32.
- Frequency response difference: negligible (ZOH droop at 20 kHz: −0.0008 dB
  at R=16 vs −0.003 dB at R=32).
