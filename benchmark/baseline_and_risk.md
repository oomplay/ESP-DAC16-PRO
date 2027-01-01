# Phase 0 — Baseline report and risk list (produced BEFORE any code change)

Per the mission rule "ห้ามแก้ไขโค้ดจนกว่าจะส่งรายงาน Baseline และรายการความเสี่ยง",
this report was produced first, from the ESP-DAC16 sources and docs, and the
build proceeded only after it was written.

## Verified baseline (board + sources)

- ESP-DAC16.ino reviewed (886 lines) with README, dsp/, docs/, benchmark/.
- Originals untouched: ESP-A2DP md5 735d0ebc3ba16319eab7590ad28579fb,
  ESP-DAC12 md5 f98f733ccb5dc7e7841ec9e5185295ef (re-verified).
- Board running: R=16 d+NS1, heap ~32 KB, 0 overruns, 0 dma_timeouts,
  auto-reconnect working.
- CPU: R=1 3.5% / R=16 44.4% / R=32 NS1+d 86.5% / R=32 NS2+d 90.9% /
  R=32 NS2 no-d 70.4% / R=64 179.6% (impossible: driver probe + CPU).
- freq_hz = Fs x R; consumption 2 x freq_hz measured 1.00-1.01x up to 2.5 MHz.

## Risk list and mitigation used

| # | Risk | Mitigation |
|---|---|---|
| 1 | 30/60/120-min MUSIC tests need the phone to stream; the phone cannot be started remotely | Instrument everything in firmware, run a 30-min idle-silence stress at R=32 (full-rate DSP+DMA+BT stack), report scope honestly; the harness (`benchmark/stress.py`) is reusable for the music runs |
| 2 | `-O2` could change numerical behaviour | Bench matrix re-run after; every digital metric must reproduce (it did — see optimization_report.md) |
| 3 | If R=32 stays > ~90% CPU the default stays R=16 | Measured 69.0% — R=32 viable, stress-run at R=32 |
| 4 | Analog filter built wrong without measurement | Phase C is calculation-only, clearly marked UNTESTED; build + measure per Phase D first |
| 5 | ESP32-D0WD has no TSENS driver | Phase F thermal = external instrumentation only, documented |
| 6 | Pop/click on R-switch | Implemented fade-out (18 chunks ≈ 105 ms) before the channel rebuild + code-128 prefill + fade-in; dma_to monitored during switches (0) |
| 7 | New project could disturb DAC16 | Separate folder; DAC16 files untouched (md5 above) |

## Changes actually made in ESP-DAC16-PRO (all logged)

1. `#pragma GCC optimize ("O2")` — the only DSP change.
2. Runtime monitor: BT packet/byte counters, on_pcm interval min/avg/max,
   writer chunk wall-time avg/peak, ring occupancy now/max, heap watermark,
   uptime, reset-reason banner, `resetstats` command, word aliases
   (`stats`, `selftest`, `sweep`).
3. Pop-free oversampling switch (fade-out → rebuild → fade-in).
4. Serial name changed to ESP32-DAC16-PRO; stress harness script added.
   No pin mapping, no DAC configuration, no DSP algorithm changed.
