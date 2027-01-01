# DSP design notes — ESP-DAC16-PRO

> Inherited from ESP-DAC16 (the DSP chain is identical in PRO; PRO adds
> whole-TU -O2 which does not change the algorithms). See
> dsp/optimization_report.md for the PRO-specific measured effects.


## Pipeline (per input frame, all fixed-point)

```
PCM (int16, stereo) 
  -> Q16 gain + anti-pop fade (int32, int64 mul only here, once per frame)
  -> clamp to int16 rails
  -> Bresenham linear interpolation xR  (shift/mask, no division)
  -> TPDF dither   (one xorshift per sub-sample PAIR -> 4 byte uniforms)
  -> noise shaper  (order 0/1/2, template-specialised, error clamp +-512)
  -> 8-bit quantise q = round((u+32768)/256), clamp 0..255
  -> ALTER interleave -> 4 KB streaming buffer -> dac_write (DMA-paced)
```

## Fixed-point details

| Step | Implementation | Overflow safety |
|---|---|---|
| gain | `((int64)base_gain * fade) >> 16` | Q16 x Q16 in int64 |
| interpolation | `ql = dl >> kR`, `rl = dl & ((1<<kR)-1)`; accumulator `rem` bounded to +-R | R is a power of two (1..64) so /R and %R are shift/mask — plain C `/` compiles to a slow divide; kR derived once per chunk |
| dither | xorshift32 per sub-sample pair; LEFT uses bytes 0-1, RIGHT bytes 2-3; `d = u1 - u2` (triangular, +-255, ~+-1 LSB) | statistically independent channels; bytes of a well-mixed word are uniform |
| shaper o1 | `u = v + d + e1` | e clamped +-512 -> u bounded |
| shaper o2 | `u = v + d + 2*e1 - e2` (NTF (1-z^-1)^2) | 2*e1-e2 in +-1536 -> u <= +-34.6k in int32 |
| quantiser | `q = (u + 32896) >> 8` clamped 0..255 | hard clip, no wraparound |
| shaper error | `e = u - (q*256 - 32768)`, clamp +-512 | leaky clamp: state bounded, no DC runaway; silence sits at code 128 exactly (measured DC err <= 0.01 LSB in every config) |

The shaper order and the metrics hook are C++ template parameters, so the
real-time inner loop has no branch on them and the CPU benchmark path
(metrics off) contains no measurement code at all. `always_inline` is forced
because the Arduino build uses -Os.

The BT streaming path uses no floats and no dynamic allocation; the sine LUT
(1024 x int16) is filled once in setup() with sinf() (boot time only). The
test generator is fixed-point too (Q16 phase, Q16 sweep ramp multiplier).

## Measured CPU cost (this board, see benchmark/)

| Config | cyc/byte | CPU at real-time rate |
|---|---:|---:|
| A base (R=1, no dither/NS) | 94.5 | 3.5% |
| B R=8 d+NS1 | 79.5 | 23.4% |
| C R=16 d+NS1 | 75.5 | 44.4% (DAC12: 80.7% -> 1.8x faster core) |
| D R=32 d+NS1 | 73.5 | 86.5% — real-time capable |
| E R=32 d+NS2 | 77.3 | 90.9% — real-time capable, tight |
| F R=32 NS2 no dither | 59.9 | 70.4% |
| G R=64 d+NS2 | 76.3 | 179.6% — impossible |

Key optimisations vs DAC12 (137 cyc/byte at R=16 -> 75.5): Bresenham instead
of per-sub-sample division, one RNG draw per pair instead of two, template
specialisation + forced inlining, streaming 4 KB output buffer instead of a
full-chunk buffer (also cuts static RAM from 16 KB to 4 KB).

Two measurement bugs were found and fixed during bring-up (both visible in the
serial logs): the CPU pass must DISCARD output bytes (writing them throttled
the loop to the DMA drain rate and masqueraded as DSP cost), and the dither
draw must happen per sub-sample pair (a per-frame draw correlates the dither
with the interpolation staircase and destroys the shaping benefit).

## Second-order noise shaping: measured verdict

The (1-z^-1)^2 error-feedback modulator is stable here (error clamp +-512,
quantiser never pins for |v| <= 23197 + dither + 1536 < 32512): DC error
0.00-0.01 LSB in all configs, no runaway in hours of idle.

But the MEASURED in-band numbers do not reward order 2:
- With dither (E vs D): boxcar in-band identical (dither floor dominates),
  RC@20kHz slightly WORSE (0.096 vs 0.093), total error 2x (0.815 vs 0.577).
- Undithered (F): best digital in-band SINAD (63.5 dB) — but its error is
  signal-correlated.
- Reason: order 2 pushes the quantisation noise up with slope +40 dB/dec
  (power). A one-pole RC reconstruction filter only falls -20 dB/dec, so the
  noise just above 20 kHz comes straight back into the measurement (and into
  any real amplifier). The theoretical brickwall advantage (~1/R^2.5 RMS vs
  ~1/R^1.5) requires a sharp multi-pole reconstruction filter, which the
  internal-DAC application does not have.

Recommendation kept in the default firmware: **dither + first-order NS**.
Order 2 stays available (`n2`) for experiments.
