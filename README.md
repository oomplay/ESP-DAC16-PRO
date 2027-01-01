# ESP-DAC16-PRO

Bluetooth A2DP → **ESP32 internal 8-bit DAC stereo output** with fixed-point
oversampling up to **R=32** (2× half-band FIR + branchless ramp), in-loop
**shaped TPDF dither** with noise shaping (orders 0–3), and a DAC INL/DNL
**calibration-feedback architecture** — instrumented, optimized (-O2) and
stress-tested.

> **Integrity note (read first).** The native DAC is 8-bit; oversampling and
> shaping reduce quantisation noise *in the digital domain* — this project
> does **not** claim 12/16-bit resolution, Hi-Res output, or any measured
> analog THD/SINAD/SNR. Digital benchmark numbers are not analog
> measurements. See [Known limitations](#known-limitations).

Derived from `ESP-DAC16` (which evolved `ESP-DAC12` and `ESP-A2DP`). Those
originals were never modified — md5 re-verified in
[`benchmark/baseline_and_risk.md`](benchmark/baseline_and_risk.md).

---

## Project overview

ESP-DAC16-PRO is a stability-instrumented, CPU-optimized successor of
ESP-DAC16. It receives stereo audio over Bluetooth A2DP, processes it
entirely in fixed-point integer math on one ESP32 task, and drives the two
internal 8-bit DACs (GPIO25 = Left, GPIO26 = Right) through the DAC
continuous-DMA driver in ALTER (true-stereo) mode.

Additions over ESP-DAC16:

- **Runtime stability instrumentation** — BT packet/byte counters, PCM
  callback-interval min/avg/max, chunk wall-time avg/peak, ring occupancy,
  free-heap watermark, uptime, reset-reason banner (watchdog detector),
  `resetstats`.
- **Whole-translation-unit `-O2`** — the only DSP-path change; algorithms
  untouched, every digital metric reproduces exactly.
- **Pop-free oversampling switching** — fade-out (~105 ms) → channel rebuild
  → fade-in (0 DMA timeouts observed).
- **Analog design/measurement package** — computed Sallen-Key reconstruction
  filter (calculated, not built) and a full analog-measurement procedure
  (not performed — no equipment).

## Phase 1–5 upgrade summary

All board-verified; details in [`dsp/optimization_report.md`](dsp/optimization_report.md):

1. **Branchless fixed-point accumulator** (Phase 1B) replaced the Bresenham
   ramp (statistical equivalence, R=1 bit-identical):
   **D: 58.7 → 52.1**, **E: 60.2 → 55.3 cyc/byte** (R=32, 44.1 kHz).
2. **Cold-boot 150 ms DC bias ramp** (code 0→128, pop-free power-on), Q16
   **volume smoothing** (kills volume-jump clicks) and an opt-in
   **soft-clip headroom limiter** (`hr`: −3/−6 dB/OFF; quadratic soft knee +
   1-pole gain rider, zero latency, default OFF for bench transparency).
3. **11-tap Kaiser β=3.0 2× half-band FIR** interpolation (`f0`/`f1`, default
   on): **+26.8 dB image rejection @10 kHz**, **+2.1 dB flatness @16 kHz**;
   bit-exact bypass for R<4; `fl` flatness/image probe.
4. **In-loop shaped dither** across all shaper orders (`w=v+fb; u=w+d;
   e=w−ro` — the dither is shaped by the NTF); default is now
   **Shaped-NS2 (`n2`)**; opt-in **3rd-order FIR NTF (`n3`)**,
   `fb = ((24531·(e1−e2)+4096)>>13)+e3`, 44.1 kHz real-time safe (78.9% CPU).
5. **Zero-spill 3-state `LUTMODE` INL/DNL calibration feedback** (Phase 5):
   the shaper's error reference reads a 512 B DRAM LUT (`ERR_CLAMP = 1024`).
   Synthetic ±2 LSB INL proof: **−97–98% THD** with a calibrated table,
   SINAD restored to the ideal-DAC baseline. Identity table by default
   (bit-exact classic behaviour). DC probe commands (`c<code>`, `cs<ms>`,
   `cx`) + LUT control (`lutd`, `lutdump`, `lutideal`) with a 3-LSB entry
   guard. **Real-chip analog INL measurement: NOT PERFORMED / UNTESTED.**

## Hardware requirements

| Item | Detail |
|---|---|
| Board | ESP32-D0WD / D0WD-V3 (plain ESP32 devboard with internal-DAC pins broken out) |
| DAC outputs | **GPIO25 → 10 µF → tip** (Left), **GPIO26 → 10 µF → ring** (Right), GND → sleeve |
| Input | **Line-in only** — the internal DAC cannot drive speakers or low-impedance headphones |
| Power | USB 5 V (board-regulated); no additional power hardware |
| Bluetooth | Any phone/PC with A2DP source support |

Wiring is identical to ESP-DAC16/ESP-DAC12 (unchanged baseline).

## Supported ESP32 chip

- **Tested on:** ESP32-D0WD-V3 (dual-core LX6, 240 MHz).
- The internal DAC peripheral (`esp_driver_dac`) exists only on classic
  ESP32 (D0WD/…); ESP32-S2/S3/C3 have **no internal DAC** and will not build
  this sketch.
- Driver findings (R=64 refusal) are specific to the tested configuration —
  esp_driver_dac **3.3.10** on ESP32-D0WD — and must not be generalized to
  every ESP32 configuration.

## Software requirements (versions used and verified)

| Component | Version |
|---|---|
| Arduino-ESP32 core | **3.3.10** (`esp32:esp32`) |
| ESP32-A2DP library (pschatzmann) | **1.8.12** |
| Arduino CLI (optional) | 1.6.1 |
| Toolchain default optimization | `-Os` (this is why the `-O2` pragma matters) |

## DSP architecture (100% fixed-point in the real-time path)

```
BT A2DP sink (core 0)
  → 48 KB PCM ring buffer (~270 ms jitter absorption)
  → writer task (core 1, pinned)
    → Q16 gain + anti-pop fade + volume smoothing (one Q32 product/frame)
    → opt-in soft-knee headroom limiter + gain rider (hr; default OFF)
    → clamp to int16 rails
    → 2× stage: 11-tap Kaiser β=3.0 half-band FIR (Q2.14 polyphase,
      branch B = exact passthrough; bit-exact bypass for R<4)
    → branchless fixed-point ramp ×R (1 add + 1 shift per sub-sample)
    → shaped TPDF dither: w = v + fb; u = w + d (one xorshift32 per
      sub-sample pair → 4 byte uniforms)
    → noise shaper (order 0/1/2/3-FIR, template-specialised, LUTMODE-
      selected realized-output reference, error clamp ±1024)
    → 8-bit quantise q = (u + 32896) >> 8, clamp 0..255
  → 4 KB streaming buffer → DAC DMA (16 × 1 KB ring, ALTER = true stereo)
  → GPIO25 / GPIO26
```

- Shaper order, metrics and LUT mode are **C++ template parameters** — no
  branch in the inner loop; the cycle-gated audio path contains no
  measurement code (the bench-metrics copies live in a separate `noinline`
  function so the gated body stays small).
- `always_inline` is forced because the Arduino build uses `-Os`.
- No floats, no dynamic allocation in the audio path; the sine test LUT
  (1024 × int16) is filled once at boot, the 256-entry identity DAC LUT as
  well.

## Oversampling (R)

- `R` = per-channel DAC conversion ratio: **freq_hz = Fs × R** (44.1 kHz ×
  32 = 1.4112 MHz). The driver consumes **2 × freq_hz** input bytes/s —
  measured at 1.00–1.01× from R=1 to 2.5 MHz (see
  [`docs/driver_investigation.md`](docs/driver_investigation.md)).
- Linear interpolation between PCM samples spreads the quantisation noise
  over the (much higher) conversion bandwidth instead of the audio band.
- R=1..32 selectable at runtime; R must be a power of two so all division
  is shift/mask (Bresenham accumulator bounded to ±R).
- **R=64 is unsupported on the tested configuration**: the driver refuses
  2.8224 MHz at both clock sources (DEFAULT: sclk/mclk ≤ 1.99; APLL: 180.6
  MHz > 125 MHz limit — proven on silicon via the `q` probe), and the DSP
  alone would need 121.1% of one core with -O2 (Phase 5 build; the driver refuses R=64 regardless).

## TPDF dither

Triangular-probability-density dither, ±1 LSB at the 8-bit quantiser: one
`xorshift32` draw per sub-sample pair yields 4 uniform bytes; LEFT consumes
bytes 0–1, RIGHT bytes 2–3, so channels stay statistically independent.
The draw must happen per *pair* (a per-frame draw correlates the dither
with the interpolation staircase and destroys the shaping benefit — found
and fixed during bring-up). Dither replaces quantisation distortion with a
low, stable noise floor.

## Noise shaping

In-loop shaped error-feedback modulators applied before the 8-bit quantiser
(`w = v + fb; u = w + d; e = w − ro` — the dither rides inside the NTF loop
so quantisation noise AND the dither are shaped out of the audio band):

| Order | Feedback `fb` | NTF | Command |
|---|---|---|---|
| 0 | — | (none) | `n0` |
| 1 | `e1` | (1−z⁻¹) | `n1` |
| 2 (**default**) | `2·e1 − e2` | (1−z⁻¹)² | `n2` |
| 3 (opt-in FIR) | `((24531·(e1−e2)+4096)>>13) + e3` | (1−z⁻¹)³-shaped | `n3` |

The leaky clamp bounds the shaper state at **±1024** (±4 LSB — sized for the
calibrated-LUT loop error; the ideal path never exceeds ±383). Host-replica
stability matrix: 85/85 configs bounded, latch guard recovers DC-rail
stickiness in 32 frames. With shaped dither the order-2 modulator is the
measured sweet spot at 44.1 kHz (SINAD 59.6 dB on the digital bench);
order 3 trades +8.7 dB of NTF for cycles and stays opt-in. Details:
[`dsp/dsp_design.md`](dsp/dsp_design.md),
[`dsp/optimization_report.md`](dsp/optimization_report.md).

## DMA architecture

- **DAC continuous mode, 16 × 1 KB DMA ring**, ALTER mode: even byte =
  CH0/GPIO25 (L), odd byte = CH1/GPIO26 (R) — true stereo, channels
  quantised in the same loop (sample-synchronous).
- The writer task produces 4 KB blocks into a streaming buffer; the
  blocking `dac_write` provides real-time pacing (the writer can never
  out-run the DMA drain).
- Changing R or Fs requires a **channel rebuild** (delete + re-create — the
  driver has no runtime reconfiguration). PRO performs it pop-free:
  fade-out ≈105 ms of silence at the current rate → rebuild with the 16 KB
  ring prefilled with code 128 (DC mid) → audio fades back in. Verified
  r16↔r32 on the board with **0 DMA timeouts**.

## CPU benchmarks (board-measured, ESP32-D0WD-V3 @240 MHz, one core)

Digital metrics A–G: full matrix in
[`benchmark/dac16pro_matrix_A-G.txt`](benchmark/dac16pro_matrix_A-G.txt).

| Config (44.1 kHz in) | ESP-DAC16 CPU | PRO Phase B (-O2) | PRO final (Phases 1–5) |
|---|---:|---:|---:|
| R=32 dither+NS1 (D) | 86.5% | 69.0% (58.7 cyc/B) | **61.2% (52.1 cyc/B)** |
| R=32 dither+NS2 (E) | 90.9% | 70.8% (60.2 cyc/B) | **65.0% (55.3 cyc/B)** |

Final A–H board matrix (two passes, reproducible to ±0.1–0.2 cyc/byte):
A 119.8, B 75.8, C 60.0, **D 52.1**, **E 55.3**, F 51.4, G 51.5 (R=64,
still not real-time), H 67.1 (opt-in `n3`, 78.9% CPU). Digital metrics are
bit-exact across every optimization phase (identity-LUT rows reproduce the
classic outputs to the printed precision) — optimization changed speed,
not output.

In-band (≤20 kHz) digital error improvement of R=32 over the R=1 baseline:
**+11.7 dB** with dither, **+23.9 dB** undithered (digital-domain benchmark
— **not** an analog measurement).

## DAC INL/DNL calibration feedback (Phase 5)

The noise shaper can take its error reference from a **realized-output LUT**
(`int16_t[256]`, 512 B DRAM) instead of the ideal `q<<8 − 32768` grid: chip
INL then enters the feedback loop and is shaped by the NTF exactly like the
dither. Shipped default = **identity table** (bit-exact classic behaviour).
A host-replica proof with a ±2 LSB INL model shows **−97–98% THD** and SINAD
restored to the ideal-DAC baseline with a calibrated table.

Workflow: probe the chip's 256 real levels with an **external** precision
meter (`c<code>` holds one DC code, `cs<ms>` sweeps 0–255, `cx` aborts — a
`[CAL] WARNING: disconnect speaker/amp` prints first), convert levels to PCM
units, load with `lutd<code> <pcm16>` (guard: |delta| ≤ 768 = 3 LSB),
inspect with `lutdump`, restore with `lutideal`.

**Limitation:** the ±2 LSB proof is digital-only (perfect-calibration upper
bound). **Real-chip analog INL measurement: NOT PERFORMED / UNTESTED.**

Every digital metric reproduces exactly after the -O2 change
(A 0.284/0.284, D 0.577/0.073, F 0.706/0.018) — optimization changed speed,
not output.

## Build instructions

```bash
# CLI
arduino-cli core install esp32:esp32          # 3.3.10
arduino-cli lib install ESP32-A2DP            # 1.8.12
arduino-cli compile --fqbn esp32:esp32:esp32 . --build-path /tmp/d16p_build
# expected: 1,140,484 B flash (87%), 56,356 B global RAM (17%)
```

Arduino IDE: select *ESP32 Dev Module*, install *ESP32-A2DP* via Library
Manager, open `ESP-DAC16-PRO.ino`, Verify.

## Flash instructions

```bash
arduino-cli upload --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 . \
  --build-path /tmp/d16p_build
```

Serial monitor **115200 baud**. On boot the firmware prints the reset
reason (watchdog detector) and its configuration; the Bluetooth name is
**ESP32-DAC16-PRO**.

## Serial commands

| Command | Action |
|---|---|
| `r1 r4 r8 r16 r32` | oversampling factor (pop-free switch); `r64` refused with probe evidence |
| `n0 n1 n2 n3` | noise-shaper order (default `n2` shaped; `n3` = opt-in FIR NTF) |
| `d0 d1` | TPDF dither off/on |
| `+` `-` `m` | local volume up / down / mute (Q16 gain, smoothed) |
| `f0 f1` | 2× half-band FIR off/on (default on); `fl` flatness/image probe |
| `hr` | headroom limiter cycle: −3 dB / −6 dB / OFF (default OFF) |
| `l0..l4` | test tones (0 dBFS burst, −6/−24/−60/−72 dBFS) |
| `w` / `sweep` | 20 Hz–20 kHz fixed-point sweep |
| `t` / `selftest` | CPU + digital metrics selftest |
| `b` | benchmark matrix A–H |
| `q` | DAC driver frequency probe |
| `c<code>` / `cs<ms>` / `cx` | DC calibration probe: hold code / sweep / abort (external meter) |
| `lutd<q> <pcm16>` / `lutdump` / `lutideal` | realized-output LUT control (identity default) |
| `s` / `stats` | runtime statistics (BT packets, callback intervals, chunk wall time, ring occupancy, heap watermark, uptime) |
| `resetstats` | zero the instrumentation counters |
| `x` | stop / idle |
| `h` | help |

Boot default: **R=16, dither + shaped NS2, half-band FIR on, identity LUT,
headroom OFF**. Use `r32` for maximum oversampling.

## Known limitations

1. The native hardware DAC resolution remains **8-bit** — oversampling and
   noise shaping reduce in-band quantisation noise; they do **not** raise
   the DAC's physical resolution.
2. Digital benchmark results are **not** analog measurements. No analog
   THD+N, SINAD or SNR has been measured with instruments (procedure ready
   in [`measurements/analog_procedure.md`](measurements/analog_procedure.md)
   — equipment not available).
3. The Sallen-Key Butterworth reconstruction filter in
   [`hardware/output_filter_design.md`](hardware/output_filter_design.md)
   is a **calculated design** (fc ≈ 39.4 kHz, TLV9062) — not built or
   tested.
4. The 30-minute stress test ran **without active music playback** (idle
   silence; DSP/DMA/BT stack at full R=32 rate). A continuous
   **music-streaming** endurance test (underruns frozen while chunks
   advance) is still pending — `benchmark/stress.py <minutes>` automates it
   when music plays.
5. **R=64 is unsupported on the tested configuration** (esp_driver_dac
   3.3.10 on ESP32-D0WD). This is evidence from this configuration, not a
   universal claim about all ESP32 variants.
6. The internal DAC is line-out only — it cannot drive speakers or
   low-impedance loads.
7. ESP32-D0WD has no internal temperature sensor; power/thermal claims
   require external instruments
   ([`docs/phase_F_power_thermal.md`](docs/phase_F_power_thermal.md)).
8. **Real-chip analog INL measurement: NOT PERFORMED / UNTESTED.** The
   Phase-5 calibration feedback is proven digitally (host replica, ±2 LSB
   INL model, perfect-calibration LUT = upper bound). The shipped default is
   the identity LUT; measuring the actual chip INL requires the DC probe
   commands (`c`/`cs`/`cx`) plus an external precision meter/voltmeter.

## Repository layout

| Path | Content |
|---|---|
| `ESP-DAC16-PRO.ino` | firmware (~1550 lines) |
| `benchmark/` | baseline+risk report, metric matrix, stress harness + 30-min result |
| `dsp/` | DSP design notes (inherited) + PRO optimization report |
| `docs/` | driver-frequency investigation, power/thermal findings, change log |
| `hardware/` | output filter analysis + computed Sallen-Key design |
| `measurements/` | analog measurement procedure, listening test plan + notes |

## License

Released under the MIT License — see [`LICENSE`](LICENSE).
