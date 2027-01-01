# DAC driver frequency probe — captured from the board (2027-01-01)

> Inherited from ESP-DAC16: the driver-frequency findings apply to
> ESP-DAC16-PRO unchanged (same esp_driver_dac, same board). Re-confirmed
> on PRO by the `q` probe and the benchmark G row (138.1% CPU with -O2 at
> R=64, still far beyond real time).


Command `q`. The probe deletes the active DAC config, tries each candidate,
measures the sustained write rate with silence (inaudible), then restores the
normal configuration. Captured verbatim:

```
[PROBE] DAC frequency capability (silence output, BT keeps running)
E (39405) DAC_DMA: s_dac_dma_periph_set_clock(96): Frequency is too large, the mclk division is below minimum value 2
E (39417) dac_continuous: dac_continuous_new_channels(246): Failed to initialize DAC DMA peripheral
[PROBE] DEFAULT 2.8224 MHz (R64@44.1k)     -> REFUSED 258 (ESP_ERR_INVALID_ARG)
E (39437) rtc_clk: Expected frequency is too big
E (39437) clk_ctrl_os: periph_rtc_apll_freq_set(114): APLL coefficients calculate failed
E (39451) DAC_DMA: s_dac_dma_periph_set_clock(88): set APLL coefficients failed
E (39459) dac_continuous: dac_continuous_new_channels(246): Failed to initialize DAC DMA peripheral
[PROBE] APLL    2.8224 MHz (R64@44.1k)     -> REFUSED 258 (ESP_ERR_INVALID_ARG)
[PROBE] DEFAULT 2.5000 MHz (driver max )   -> OK, sustained 4999504 B/s (1.00x of 2xfreq=5000000)
[PROBE] DEFAULT 1.4112 MHz (R32@44.1k)     -> OK, sustained 2822577 B/s (1.00x of 2xfreq=2822400)
[PROBE] verdict: R=64 needs 2.8224 MHz -> see REFUSED lines above; R=32 (1.4112 MHz) is the practical power-of-2 ceiling.
```

## Interpretation

| Candidate | Result | Evidence |
|---|---|---|
| DEFAULT clk @ 2.8224 MHz | REFUSED (ESP_ERR_INVALID_ARG) | driver log: "mclk division is below minimum value 2" — the `sclk/mclk > 1.99` check with sclk = 160 MHz, mclk = 32 x freq |
| APLL clk @ 2.8224 MHz | REFUSED (ESP_ERR_INVALID_ARG) | rtc_clk log: "Expected frequency is too big" — driver derives expt = mclk x div (div>=2) = 180.6 MHz > CLK_LL_APLL_MAX_HZ (125 MHz) |
| DEFAULT @ 2.5 MHz | OK | 4,999,504 B/s sustained = 1.00x of the measured 2 x freq_hz law |
| DEFAULT @ 1.4112 MHz (R=32) | OK | 2,822,577 B/s sustained = 1.00x |

## Conclusion

R=64 (freq_hz = 2.8224 MHz at 44.1 kHz) is **impossible on ESP32-D0WD with
esp_driver_dac 3.3.10** at BOTH clock sources — proven on silicon, not
assumed. The DEFAULT clock tops out near 2.515 MHz (sclk/mclk > 1.99), the
APLL path needs an out-of-range 180.6 MHz. Even if a clock existed, the R=64
DSP cost is 179.6% of one core (benchmark G). The `r64` command therefore
refuses with this evidence and the benchmark measures G as DSP-only.

The measured input-byte law (consumption = 2 x freq_hz, i.e. freq_hz is the
per-channel conversion rate) held at 1.00x for 1.41 MHz and 2.5 MHz, and at
1.01x in the bench throughput test at 0.7056 MHz, and at 100.1% in the R=16
selftest (1,412,862 vs 1,411,200 B/s expected).
