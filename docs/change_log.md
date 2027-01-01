# Change log — ESP-DAC16-PRO (every change recorded)

Base: copy of AI/ESP-DAC16/ESP-DAC16.ino (886 lines) -> ESP-DAC16-PRO.ino.
Originals ESP-A2DP / ESP-DAC12 never touched (md5 re-verified).

1. Device name "ESP32-DAC16" -> "ESP32-DAC16-PRO"; header rewritten to
   describe the PRO additions.
2. Added `#pragma GCC optimize ("O2")` (whole translation unit) - the only
   DSP-path change. Effect measured in dsp/optimization_report.md
   (R=32: 86.5% -> 69.0% CPU, all digital metrics reproduce exactly).
3. Includes: esp_cpu.h, esp_system.h.
4. Runtime monitor (Phase A): BT packet/byte counters; on_pcm callback
   interval min/avg/max; writer chunk wall-time avg/peak; ring occupancy
   now/max; free-heap watermark; uptime; reset-reason printed at boot and in
   stats (watchdog detector).
5. `resetstats` command + word aliases: `stats`, `selftest`, `sweep`.
6. Pop-free oversampling switch (Phase E): on a R/Fs change the writer first
   converts 18 silent chunks (~105 ms, fade target 0) at the CURRENT DMA
   rate, then rebuilds the channels (16 KB ring prefilled with code 128) and
   lets audio fade back in. Verified: switch r16<->r32 with 0 dma_timeouts.
7. benchmark/stress.py added (serial-driven Phase A harness, 30/60/120 min).
8. Known cosmetic harness bug in the first 30-min run: the chunk-wall regex
   double-counted '=' and logged -1; fixed in stress.py after the run
   (primary counters unaffected).
9. Phases 1–5 (2027-01-01/02, full record in dsp/optimization_report.md):
   branchless fixed-point ramp + registerized shaper (D 58.7 → 52.1,
   E 60.2 → 55.3 cyc/byte); cold-boot 150 ms DC bias ramp, volume smoothing,
   opt-in soft-clip headroom limiter (`hr`); 11-tap Kaiser β=3.0 2× half-band
   FIR (`f0`/`f1`, +26.8 dB image rejection @10 kHz); in-loop shaped dither,
   default shaped-NS2 (`n2`), opt-in 3rd-order FIR NTF (`n3`); DAC INL/DNL
   calibration feedback — 3-state `LUTMODE`, `ERR_CLAMP=1024`, DC probe
   commands (`c`/`cs`/`cx`) and LUT control (`lutd`/`lutdump`/`lutideal`);
   identity LUT is the shipped default. Real-chip analog INL measurement:
   NOT PERFORMED / UNTESTED.
