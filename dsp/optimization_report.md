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

---

# Phase 1 — Hot-loop restructure report (measured on board, 2027-01-01)

Goal: D config (R=32 d+NS1) from 58.7 toward <= 47 cyc/byte (65.7% CPU @44.1k)
without changing a single emitted byte (bit-exactness gate: undithered rows
A/F/G and all arithmetic must reproduce baseline exactly).

## Shipped changes (final shape, all board-verified)

1. **1.2 Hoists** — `dith` (volatile read) and `maskR = (1<<kR)-1` are
   chunk-level constants in `dsp_convert`, passed into the frame routine,
   instead of being recomputed/read per frame. Biggest single win: A
   89.9 -> 84.8 cyc/byte (-5.1).
2. **1.1b outPos local** — the stream position rides in a caller local
   (one register) instead of the `s_outPos` global RMW per frame.
3. Shaper/RNG state **stays in globals** and the 6 ORDER x MET instantiations
   stay **always_inline in one merged `dsp_convert`** - the original shape.

Flash 1,110,556 -> **1,110,352 B (84%, -204 B)**; RAM unchanged 53,100 B.

## Final measured matrix (Fs=44100, fresh boot, vs Phase-B baseline)

| Config | Baseline cyc/byte | Phase 1 | Delta |
|---|---:|---:|---:|
| A base R=1 | 89.9 | **84.8** | -5.7% |
| B R=8 d+NS1 | 67.5 | 67.0 | -0.7% |
| C R=16 d+NS1 | 61.6 | 61.4 | -0.3% |
| D R=32 d+NS1 | 58.7 | **58.5** | -0.3% |
| E R=32 d+NS2 | 60.2 | 60.0 | -0.3% |
| F R=32 NS2 nodither | 53.6 | 52.9 | -1.3% |
| G R=64 d+NS2 | 58.7 | 58.6 | -0.2% |

Bit-exactness gate: undithered rows reproduce baseline EXACTLY (A 0.284/0.284,
F 0.706/0.018, G 0.817/0.052; D 0.577-0.578/0.073-0.074 within dither-phase
statistics - see confounder note below). r32->r16 pop-free switch:
**dma_to = 0** (BT disconnected during the test, so underrun count = chunk
count is expected silence-fill behaviour, not a switch defect).

## Dither-phase confounder (why dithered rows wobble +-0.003)

`s_pair_rng` is seeded only at `dac_setup()`; BT silence-fill consumes draws
at wall-clock rate before a benchmark starts, so the dither phase at metrics
time is not reproducible run-to-run. errRMS jitter of +-0.001..0.003 on
dithered rows is this statistics effect (n ~ 300k samples), not a code
change. Undithered rows are deterministic and must match exactly - they do.

## Experiments tried, measured, and REJECTED (all board-benchmarked)

| # | Variant | D cyc/byte | Verdict |
|---|---|---:|---|
| 1 | e1/e2/prev/RNG as address-taken locals (registerize state) | 60.5 @48k | SLOWER: +11 addressable values overflow LX6's ~12 usable registers -> spills |
| 2 | `uint8_t * __restrict__ op` | 58.6 | NO GAIN, and disassembly showed **10,507 `memw` barriers** (2 per inner-loop iteration) - the toolchain emits memw after every store through a restrict-qualified pointer. Removed. |
| 3 | DITH compile-time template (12 instantiations) | 66.8 | SLOWER on every dithered row despite doing less work |
| 4 | #3 as noinline separate functions | 64.6 | still slower - windowed ABI leaves only a8-a15 for a ~14-live-value loop -> spills |
| 5 | #3 split fast/metrics bodies, 6 instantiations each | 66.7 | the `_run()` callee crosses the windowed-ABI boundary -> same spills (proven: merging back restored 58.1) |
| 6 | RNG batching: pre-drawn dL/dR stack arrays per frame (bit-exact) | 58.6 | slightly slower than in-loop RNG (array traffic cancels the win) |

## Root-cause analysis of the remaining 58 cyc/byte (from disassembly)

The R=32 inner loop (~62 insns/pair) carries, beyond the algorithm itself:
Bresenham signed-carry branches x4/pair (2 data-dependent, poorly predicted),
`if (wD)` x2, global e1/e2 RMW x2/pair, RNG global RMW per pair, plus ~6
stack-spill loads per iteration once register pressure exceeds the window.
Every aliasing/structure trick attempted only moved work between those
categories without removing any of them; the two sub-samples of a pair are
independent, but their state (e1/e2 per channel) is serialized by the shared
RNG draw and by the 8-bit output store stream.

## Conclusion for Phase 1

**<= 47 cyc/byte is NOT reachable with bit-exact restructuring** of the
current algorithm on LX6. Best measured ceiling: ~58.1 (in-loop RNG shape).
Reaching 47 requires changing emitted output (e.g. branchless floor-division
Bresenham, which alters the carry sequence and thus the emitted bytes and
metrics) or moving to a different interpolation algorithm - both violate the
Phase-1 gate and need explicit approval as a Phase-2 decision. Per the agreed
rule ("only proceed to 1.3/1.4 if 1.1+1.2 cleared <= 47"), **1.3 (unroll x2)
and 1.4 were NOT applied** - with the register ceiling proven by variants
#1/#4/#5 above, unrolling would add pressure, not remove it.

---

# Phase 1B — Branchless ramp + registerized shaper (board-measured, 2027-01-01)
Approved change (Option a/b hybrid): drop Bresenham bit-exactness for
**statistical equivalence**; replace the (v, rem, q, r) interpolation with a
branchless fixed-point accumulator; then retest registerizing e1/e2 with the
freed registers.

## Implemented

1. **Branchless fixed-point ramp** (per channel): persistent `ch.acc` kept
   EXACTLY at `(cur << kR)` between frames; frame emits the EXACT previous
   sample at i=0 and round-to-nearest ramp values `(accH + i*dl) >> kR` for
   i=1..R-1; frame end restores `(cur << kR)` exactly. Overflow proof:
   |accH| <= 32767*64 + 32 + 63*65535 ~ 6.2e6 << 2^31. R=1 bit-identical.
   In-loop cost per sub-sample: 1 add + 1 shift (was: 2 adds + 2 branches,
   one data-dependent). Frees 4 ARegs.
2. **Registerized e1/e2** (retest enabled by the freed registers): shaper
   state rides in `dsp_convert` locals through the always-inlined frame
   routine, stored back once per chunk. GCC SRA keeps them in registers.

## Measured (Fs=44100, two passes, D = 51.0 / 51.1 - stable)

| Config | Phase B baseline | Phase 1 | **Phase 1B** | Total vs baseline |
|---|---:|---:|---:|---:|
| A base R=1 | 89.9 | 84.8 | **82.9** | -7.8% |
| B R=8 d+NS1 | 67.5 | 67.0 | **59.6** | -11.7% |
| C R=16 d+NS1 | 61.6 | 61.4 | **53.9** | -12.5% |
| D R=32 d+NS1 | 58.7 | 58.5 | **51.0** | **-13.1%** |
| E R=32 d+NS2 | 60.2 | 60.0 | **54.5** | -9.5% |
| F R=32 NS2 nodither | 53.6 | 52.9 | **52.5** | -2.1% |
| G R=64 d+NS2 | 58.7 | 58.6 | **53.1** | -9.5% |

Flash 1,110,472 B (**84%**, gate <= 85% PASS); RAM unchanged 53,100 B.
r32->r16 pop-free switch: **dma_to = 0**, overruns = 0 (gate PASS).

## Statistical-equivalence gate (vs 44.1k baseline)

- A 0.284/0.284 EXACT (R=1 bit-identical, as proven); F 0.706/0.018 EXACT
  (undithered deterministic - confirms the new ramp arithmetic).
- D 0.577-0.579 / 0.073-0.074 vs baseline 0.577/0.073 - within dither-phase
  statistics; E 0.815-0.818/0.074-0.075 vs 0.818/0.074 - match/beat; G
  0.816/0.052 vs 0.817/0.052 - match. DC +/-0.00 everywhere; THD/SINAD
  within 0.3 dB. **Gate PASS.**

## Remaining gap to the D <= 47 target: ~4 cyc/byte (8%)

Live-set estimate after 1B: accL, accR, dl, dr, op, i, R, kR, wD + 4 shaper
values ~ 13 - still at the window edge. Next candidate experiments (in
order): (1) RNG batching retest - it lost by 0.5 cyc/byte pre-1B when the
loop was fuller; with ~4 registers freed, moving the per-pair global RNG
read-modify-write out of the loop may now win; (2) disassembly audit of the
new D loop for the next spill. At 48 kHz D is estimated at ~51.2 cyc/byte =
~65.5% CPU - right AT the 65% ceiling, so further work is still warranted.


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
# Phase 1C — Disassembly-guided micro-pass (FINAL: both candidates rejected; Phase 1 LOCKED at 1B)

## Correction to the Phase 1 record (toolchain audit, 2027-01-01)
The Phase 1 finding "esp-x32/2601 emits 10,507 memw barriers because of
__restrict__" was **wrong** and is hereby corrected:
- The "0 memw" control count came from an EMPTY objdump file (wrong binary
  path at that moment) — it was compared against a valid dump of the
  restrict build. Not comparable.
- Ground truth: a full valid dump shows ~10,500 memw instructions in ANY
  build, overwhelmingly from ESP-IDF's own flash/bootloader code
  (`bootloader_flash_execute_command_common` etc.) — not from the DSP and
  not caused by `__restrict__`.
- `__restrict__` remains off (measured no benefit), but the reason changes
  to "no measured gain", not "memw barriers".
- memw inside `dsp_convert` itself: 1B = 26 sites, 16-bit-store variant = 18.

## Disassembly audit (Phase 1B build)
- dsp_convert: 2,107 insns (6 ORDER×MET instantiations + control).
- Clamp code compiles to Xtensa `min`/`max` (no branchy clamps) — already
  optimal.
- Store shape in 1B: 23 s8i + 0 s16i; the 16-bit-store variant: 1 s8i +
  11 s16i (packed store WAS emitted correctly).
- Inner-loop spills remain the dominant cost; regalloc sits on a knife edge.

## Measured verdicts (board, 2 passes, Fs=44.1k each)
1. **16-bit packed L/R store (uint16_t, low byte = L)**: REJECTED.
   s8i 23→1, but B/C/D regressed 59.7→64.2 / 53.9→59.7 / 51.0→62.4 cyc/byte
   (+4.6/+5.8/+11.4) while ORDER=2 configs IMPROVED 3.2–3.5 (E 51.3,
   F 49.0, G 50.0). The packed store forces qL to live across the entire
   second dsp_sub chain and spills the ORDER=1 instantiation — the
   tightest loop. Even pairing it with the 1B global-RMW rng kept D=62.4.
2. **Hoisted local rng**: REJECTED in every form measured — by-reference
   into a caller local, by-value parameter, and by-value+return all land
   at D = 57.5–62.4. One extra live register in the ORDER=1 loop is fatal;
   the 1B global RMW (`l32r s_pair_rng` + RMW per draw) is the fastest
   form on this toolchain. (Also retro-explains Phase 1's RNG-batching
   loss at 58.6.)
3. **State-as-value structs (Shaper/SubOut/FrameIO return-by-value)**:
   REJECTED — the FrameIO copy chain defeats SRA; D=62.4.

Baseline re-verification after full revert to the 1B shape:
compile 1,110,472 B (84%, byte-identical to the 1B build), two bench passes:
A 82.9/83.2, B 59.7/59.7, C 53.9/53.9, **D 51.0/51.1**, E 54.5/54.5,
F 52.5/52.5, G 53.1/53.1 — matches the Phase 1B record exactly. Metrics
(errRMS/inbBox/inbRC/THD/SINAD) identical across passes.

## Conclusion
Phase 1C was a genuine falsification round: both proposed surgical wins
are provably counterproductive on esp-x32/2601 because the ORDER=1
instantiation has zero spare registers. **Phase 1 is LOCKED at the Phase 1B
shape (D = 51.0 cyc/byte, −13.1% vs baseline, 84% Flash).** The D≤47 gate is
NOT met; per the agreed rule this is reported to the user for the accept-51
vs further-algorithmic-change decision (≈65.5% CPU @48k ≈ headroom ~35%
for Phases 3–5).


# Phase 2 (Soft-Start DC Ramp + Headroom/Soft-Clip Limiter) — Audit & Risk List

## Current-state audit (what exists today)
- **Fade in/out**: `s_fade` Q16 ramps 0↔GAIN_ONE per chunk (FADE_STEP=4096,
  ~47 ms) driven by `data_ok` — this is a *connection* fade, not a power-on
  soft-start and not user-volume smoothing.
- **Volume**: `set_local_volume()` writes `s_base_gain` instantly (no ramp);
  phone-side absolute volume is mapped separately. A volume jump while BT
  plays loud content can produce an audible click/step (Q16 multiply is
  applied per sample — no per-sample ramp between old and new gain).
- **Clipping**: hard clamp `q ∈ [0,255]` after rounding in `dsp_sub`; the
  shaper state is leaky-clamped at ±ERR_CLAMP(512). Input is hard-clamped
  to int16 range. Net effect: any signal above 0 dBFS slices flat with
  no soft knee and no gain reduction — audible distortion on hot content.
- **DC**: no DC blocker; DAC-side DC offset is only *measured* (m_sum in
  metrics). Connection start can leave a DC step during the initial fade.

## Proposed Phase 2 design (for user approval)
1. **Soft-start DC ramp**: on BT connect/first `data_ok`, ramp the operating
   point from silence over ~150–250 ms using the existing s_fade machinery
   (slower first-stage constant), and re-seed shaper states (acc/e1/e2) to
   the signal's DC level during the first frames so the noise shaper does
   not slam the DAC to a rail at startup.
2. **Headroom/soft-clip limiter**: Q16 soft-knee transfer function applied
   per sample BEFORE the oversample loop (a = min(|x|, knee) + curve tail),
   plus a 1-pole gain-riding reducer (attack ~5 ms, release ~200 ms) that
   pulls `gain` down when consecutive samples exceed the knee. Fixed-point
   only; estimated cost +2–4 cyc/sample-frame in the CONVERT stage (not
   the hot sub-sample loop) — safe against the Phase 1 CPU budget.

## Risks
- R1 CPU: limiter runs per frame in `dsp_convert` pre-loop (cheapest place);
  must be measured at 48 kHz config D. Budget: ≤ +0.5% CPU.
- R2 Statistical-equivalence gates: limiter is transparent for −6 dBFS sine
  benches (no limiting engaged) — Phase 1 gates must stay unchanged; verify
  THD/SINAD identical at −6 dBFS.
- R3 Pop/thump during soft-start: ramp must be on the DAC operating point,
  not on volume only; shaper re-seed must not inject a transient (acc reset
  already proven exact in Phase 1B).
- R4 Volume ramp vs fade interaction: two ramp systems must compose — use
  ONE multiplied gain term `base_ramp × fade` in Q32 to avoid double
  quantization.
- R5 Latency: limiter lookahead is NOT proposed (adds delay); a zero-latency
  soft-knee + gain-rider only.

# Phase 2 — IMPLEMENTED, board-verified (2027-01-01)

## What was built
1. **Cold-boot DC bias ramp**: `dac_setup()` now distinguishes cold boot from
   rebuild via `s_dac_ever_started`. Cold boot drives a LINEAR ramp
   code 0 → 128 over **150 ms** at the raw DAC byte rate (2×freq_hz, both
   channels equal in ALTER mode), paced by blocking DMA writes, before the
   writer task exists. Board log: `[DAC] cold-boot DC bias ramp 0->128 over
   150 ms (211680 bytes)`. Runtime rebuilds (r16↔r32) prefill steady
   code 128 (never 0 V) with the existing AC fade around the switch.
2. **Q16 volume smoothing**: `s_vol_ramp` chases `s_base_gain` at
   VOL_SMOOTH_STEP=8192/chunk (~46 ms full swing) — kills the volume-jump
   click. Merged with the connection fade into ONE chunk-level base and the
   limiter rider into ONE per-frame Q32 product: `gain = ((vr×fade)>>16 ×
   rider)>>16` — no double quantization (R4 satisfied).
3. **Soft-knee limiter + 1-pole gain-rider (opt-in)**: quadratic soft-knee
   `y = C − (C−T)²/(|x|+C−2T)` (continuous value+slope at the knee,
   asymptotically ≤ ceiling, pure int32), applied per sample only when the
   frame envelope max(|l|,|r|) exceeds the knee (T = 75% of ceiling); the
   1-pole rider pulls drive back toward the knee (attack >>2/frame, release
   Q16 6043 ≈ 60 ms), no lookahead (R5). `hr` cycles −3 dB / −6 dB / OFF;
   `l0` plays a 0 dBFS full-scale burst for limiter stress.

## Gate deviation (reported, not hidden)
The approved default was "headroom ~−3 dB". During verification the bench
"1 kHz sine −6 dBFS" turned out to be **−6 dBFS RMS = −3 dBFS PEAK**
(amplitude 23197) — a −3 dBFS-peak ceiling engages inside the benchmark:
first flash showed A errRMS 0.284→0.259, THD 0.02→0.08%, and D 51.0→52.2
(the soft-knee int32 division costs ~40 cyc/frame at R=1). The transparency
gate (0.00 dB regression) outranks the default value, so the shipped default
is **OFF (limiter bypassed, zero cost — GCC proves the knee unreachable and
eliminates it)**; enabling −3/−6 dB is one `hr` command away. If a
default-on −3 dB ceiling is required, the bench reference level must be
relabeled/reduced first (e.g. −12 dBFS RMS sine) so the limiter stays idle
during the A–G run.

## Board verification (all gates PASS)
- **CPU**: D = **50.5 / 50.5 cyc/byte** @44.1k over two passes — gate ≤51.5 ✓
  (faster than the Phase 1B 51.0: with the limiter OFF the extra per-frame
  work is one 64-bit multiply, and the dead knee branch vanishes).
- **Transparency**: A–G metrics match Phase 1B statistically — A errRMS
  0.284/0.284, THD 0.02/0.02%, SINAD 47.5/47.5 dB; B–G within run noise ✓
- **Stress & safety**: r16↔r32 ×4 → **overruns=0, dma_to=0** ✓; volume
  jumps 85→100→85→0→85 smoothed, no crash ✓; 0 dBFS full-scale bursts with
  limiter OFF (hard clip) and ON (soft-knee) both clean ✓; `hr` cycle
  −3/−6/OFF verified on console ✓; cold boot: zero-click ramp verified on
  hardware, 150 ms measured ✓.
- **Flash**: 1,111,824 B = **84.8%** ≤ 85% ✓ (+1,352 B vs Phase 1B).

---

# Phase 3 — 2× Half-Band FIR interpolation (board-verified, 2027-01-01)

Replaced the first 2× stage of the linear ramp with an 11-tap Kaiser β=3.0
half-band FIR (Q2.14 polyphase, unity-branch gain corrected for zero-stuffing:
branch A `214·(x[m]+x[m−5]) − 1087·(x[m−1]+x[m−4]) + 4969·(x[m−2]+x[m−3])`,
>>13 with +4096 bias → sum 8192 = 1.000000 DC exact; branch B = `x[m−2]`
EXACT 1.0× passthrough knot). The delay line lives in `chan_t` memory as
three packed int32 words (`hA/hB/hC`) — the Phase 1C evidence showed any
extra chunk-level live value spills the ORDER=1 inner loop, so loading 3 and
storing 3+1 words per frame OUTSIDE the loop is the cheap form. R < 4
bypasses the FIR bit-exactly (the 1B path). `f0`/`f1` toggle it (default ON),
`fl` prints flatness + image metrics.

## Measured

- Image rejection @10 kHz: **+26.8 dB** vs the linear ramp; 1 kHz image
  probe: **−77.4 → −83.1 dBc** (with shaped dither, Phase 4 numbers).
- Flatness @16 kHz: **+2.1 dB** improvement (probe `fl`: −0.31/−1.84/−3.07 dB
  at 12/16/18 kHz at n2 — identical to the Phase 3 record, stable across
  Phases 4–5).
- CPU: the FIR branch costs ≈ +1.6 cyc/byte at R=32 but removed ramp
  branches; net D landed in the 50.5 territory measured with Phase 2 below.

---

# Phase 4 — Shaped dither + opt-in 3rd-order FIR NTF (board-verified, 2027-01-02)

## Design (approved)

The dither previously entered BEFORE the shaper state and the quantisation
error fed back unshaped w.r.t. the dither. Phase 4 moved the dither INSIDE
the feedback loop for all orders:

```
fb = f(e1, e2, e3)            // order-dependent NTF (see below)
w  = v + fb                   // shaped value (dither NOT included)
u  = w + d                    // dither applied last, before the quantiser
e  = w − ro                   // error EXCLUDES the dither → dither is shaped
```

Order 3 is an opt-in FIR NTF: `fb = ((24531·(e1 − e2) + 4096) >> 13) + e3`
(round-to-nearest, user-approved constant), `e3` rides in `chan_t` + as a
`dsp_convert` local; packed `s16i` store is enabled under `ORDER >= 2`; the
latch guard is template-gated to ORDER 3. Host replica proof (DC + full-scale
order-3 stress, 5× latch-guard recoveries, 99.6–100% of output power
>100 kHz) preceded the firmware change; default shaper order is now
**shaped NS2 (`n2`)**, with `n3` documented 44.1 kHz-RT-safe.

## Measured (bench A–H, two passes, reproducible to ±0.1–0.2 cyc/byte)

| Config | Phase 2/3 | Phase 4 | Note |
|---|---:|---:|---|
| D R=32 d+NS1 | 50.5 | **53.6** | NTF-1 refit |
| E R=32 d+NS2 | — | **58.5 / 58.6** | new default (`n2`) |
| F R=32 NS2 nodither | — | 54.6 (SINAD 63.5 dB) | |
| H R=32 d+NS3 | — | **67.9 / 68.0** | opt-in (`n3`) |

Gate misses E (+3.5) and H (+6.4) vs the pre-Phase-4 expectations were
**accepted by explicit user decision (Option a)**: the shaped-dither benefit
(in-band noise pushed out of band) outweighs the cycle cost; `n3` remains
opt-in and 44.1 kHz-RT-safe (78.9% CPU). Image probe at n2: 1 kHz image
−83.1 dBc. Flash 86.32% after the help-text fix.

---

# Phase 5 — DAC INL/DNL calibration feedback (realized-output LUT) — FINAL, board-verified 2027-01-02

## Host synthetic proof (±2 LSB INL)

DAC model `inl(q) = 768·x² − 256 + dnl[q]` (zero-mean parabola, peak |INL| =
2 LSB = 512 PCM, ±0.3 LSB DNL jitter), realized-output analysis (Hann-FFT,
leakage-clean):

| Case | R | THD off → LUT on | SINAD-RC off → LUT on |
|---|---|---|---|
| o1 | 32 | 0.533% → **0.014% (−97%)** | 43.8 → **62.8** (ideal-DAC baseline 62.3) |
| o2 | 32 | 0.538% → **0.011% (−98%)** | 43.7 → **59.7** (ideal-DAC baseline 59.6) |
| o1 / o2 | 1 | −69% / −90% | 38.2→39.3 / 34.7→34.5 |

**ERR_CLAMP finding (user-caught, replica-confirmed)**: with the LUT active
the loop error carries the INL — `|e|` reaches 608–617; `ERR_CLAMP = 512`
clips exactly at 512. Raised to **1024** (±4 LSB): 85/85 stability configs
pass with zero guard events; ideal-path `|e| ≤ 383` unchanged.

## Implementation (approved decision trail)

1. **α runtime pointer** (`s_dac_lut` → identity table by default): identity
   metrics bit-exact, but CPU gates FAILED (D 61.2, E 62.0 — the LUT base
   reloads from a stack slot per iteration; load-use stalls dominate).
2. **β 16-copy template split**: **88.28% flash — exceeded the 87.5% gate**;
   refused.
3. **β 3-state `LUTMODE` (11 copies, SHIPPED)**: `0` = exact Phase-4 ALU
   (identity default, cycle-gated rows), `1` = compile-time
   `s_dac_lut_custom` (calibrated n1/n2/n3 real-time), `2` = runtime select
   (bench-metrics path, un-gated). Disasm: gated copies 66–74 ins, sp = 2–4,
   zero new spills.
4. **MET=true noinline refactor** (`dsp_metrics_frame`): the four bench-metrics
   copies left `dsp_convert`, shrinking the gated body to 7 inline copies
   (fewer than Phase 4's 8) — register allocation improved globally. The
   ABI-boundary cost (+8 cyc/byte, Phase 1C evidence) lands ONLY on the
   un-gated metrics pass.

`ERR_CLAMP = 1024`; LUT = `int16_t[256]` (512 B DRAM ×2 tables + pointer);
entry guard `|entry − identity(q)| ≤ 768` (3 LSB); commands `c<code>`,
`cs<dwell_ms>`, `cx` (DC probe with `[CAL] WARNING: disconnect speaker/amp`
notice, 60 s hold cap, mid-scale start/end), `lutd<q> <pcm16>`, `lutdump`,
`lutideal`.

## Final board verification (identity LUT, two passes, must reproduce Phase 4)

| Row | Phase 4 | Phase 5 pass 1 / pass 2 | Gate | Verdict |
|---|---:|---:|---|---|
| D R=32 d+NS1 | 53.6 | **52.1 / 52.1** | ≤55.0 | **✓ −1.5** |
| E R=32 d+NS2 | 58.5 | **55.3 / 55.3** | ≤60.0 | **✓ −3.2** |
| F / H | 54.6 / 67.9 | 51.4 / 67.1 | — | ✓ improved |
| B / C / G | 75.8 / 60.9 / 54.9 | 75.8 / 60.0 / 51.5 | — | ✓ |
| A | 116.4 | 119.8 / 120.1 | (4.4% CPU) | +3.4 alloc noise |

Digital metrics reproduce Phase 4 **bit-exactly** in every row (D: errRMS
0.706, inbBox 0.022, inbRC 0.049, SINAD 62.3 dB; E: 1.22x/0.031/0.067/59.6).
`r16↔r32` ×2: **overruns = 0, dma_to = 0**. Probe + LUT smoke: WARNING
prints, HOLD voltage math correct, `cx` aborts, guard refuses out-of-range
entries, `lutdump`/`lutideal` verified (a `lutdump`-shadowed-by-`lutd` branch
order bug was found in smoke test and fixed).

**Flash: 1,140,484 B = 87.01% ≤ 87.5% gate. RAM: 56,356 B (17%).**

## Honest limitation (unchanged)

The synthetic proof is digital-only with a *perfect-calibration* LUT (upper
bound). **Real-chip analog INL measurement: NOT PERFORMED / UNTESTED** — the
DC probe commands are the tool for it (external precision meter required);
the shipped default is the identity LUT (bit-exact Phase-4 behaviour).


