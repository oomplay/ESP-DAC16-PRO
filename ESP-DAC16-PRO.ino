/*
 * ============================================================================
 *  ESP32-DAC16-PRO - stability instrumentation + optimized DSP
 *  Based on AI/ESP-DAC16 (see its docs); originals DAC12/A2DP untouched.
 *  NEW in PRO:
 *   - whole-translation-unit -O2 (sketch built with -Os by default)
 *   - runtime monitor: chunk wall-time avg/peak, BT packet stats, callback
 *     interval min/avg/max, ring occupancy, heap watermark, reset reason,
 *     uptime; 'resetstats' command; pop-free oversampling switch (fade to
 *     silence BEFORE the channel rebuild, fade in after).
 *   - Phase A stress harness is driven over serial by benchmark/stress.py.
 *   - Phase 3: 2x half-band FIR (11-tap Kaiser beta=3.0, DC-exact polyphase)
 *     before the R x linear interpolator: knots at 2Fs cut the Sinc^2 droop
 *     (~+2 dB at 16-18 kHz) and suppress the zero-stuff images at Fs+-f.
 *     'f0'/'f1' toggle (default ON), 'fl' measures flatness + image rejection.
 *  R=64 stays impossible (driver probe + 179.6% CPU) - refused with evidence.
 * ============================================================================
 *  Evolves AI/ESP-DAC12 (which itself evolved AI/ESP-A2DP). Both original
 *  projects are untouched. Same wiring: GPIO25 = Left (CH0), GPIO26 = Right
 *  (CH1), GND = sleeve, 10uF coupling caps, AUX line-in only.
 *
 *  DRIVER FACTS (verified in esp_driver_dac source + MEASURED on this board):
 *   - freq_hz = per-channel conversion rate. Input byte consumption is
 *     MEASURED 2 x freq_hz (slots alternate CH0/CH1 at 2 x freq_hz).
 *     -> freq_hz = Fs x R; input byte rate = 2 x Fs x R.
 *   - DEFAULT clock: code requires sclk/mclk > 1.99 with sclk = 160 MHz and
 *     mclk = 32 x freq_hz  ->  freq_hz < 2.515 MHz.
 *   - APLL clock: driver derives expt_freq = mclk x div (div >= 2); for
 *     R=64 @ 44.1k that is 180.6 MHz > CLK_LL_APLL_MAX_HZ (125 MHz) -> fail.
 *     => R=64 (2.8224 MHz @ 44.1k) is IMPOSSIBLE on ESP32-D0WD with this
 *     driver. R=32 (1.4112 MHz) fits comfortably. Proven on-device by the
 *     'q' probe command (results in docs/driver_investigation.md).
 *
 *  DSP (100% fixed-point in every real-time path; float only at boot init
 *  and inside the bench/measurement code):
 *   - Bresenham linear interpolation: no division in the inner loop
 *   - TPDF dither: one xorshift per channel per sub-sample -> 2 uniforms
 *   - Noise shaping order 1: u = v + d + e1        (NTF (1 - z^-1))
 *     Noise shaping order 2: u = v + d + 2*e1 - e2 (NTF (1 - z^-1)^2)
 *     error state clamped to +-512 PCM units (leaky) -> no instability,
 *     no DC runaway; silence sits at code 128 exactly.
 *   - DAC quantiser: q = round((u+32768)/256) clamped 0..255 (8-bit unsigned)
 *
 *  MEASUREMENTS (digital only, command 'b'):
 *   - TRUE output error (realised code - reference, incl. dither): RMS,
 *     in-band boxcar-R estimate, in-band one-pole RC @ 20 kHz estimate,
 *     mean error (DC), max error
 *   - Goertzel on the L error sequence: harmonic artifacts at 2..5 kHz ->
 *     digital THD estimate; SINAD estimate = 20log10(fund/inbRC)
 *   - CPU cost per mode (cycles/byte, %CPU at real-time rate)
 *   - DMA sustained throughput vs the measured 2 x freq_hz law
 *   Analog ENOB / THD+N / SNR are NOT claimed: no external measurement
 *  equipment is available in this project (see measurements/analog_plan.md).
 * ============================================================================
 */

#define A2DP_I2S_AUDIOTOOLS 0

#pragma GCC optimize ("O2")   // whole-TU: the hot DSP loops are -O2 while the
                              // Arduino default for the sketch is -Os

#include "Arduino.h"
#include "BluetoothA2DPSink.h"

#include "driver/dac_continuous.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"
#include <math.h>
#include "esp_cpu.h"
#include "esp_system.h"

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------
static const char *DEVICE_NAME = "ESP32-DAC16-PRO";

static const uint32_t RINGBUF_BYTES = 48 * 1024;  // A2DP PCM staging (~270 ms)
static const uint32_t CHUNK_FRAMES  = 256;        // 5.8 ms per iteration (latency)
static const uint32_t DMA_DESC_NUM  = 16;         // DMA ring 16 x 1 KB = 16 KB
static const uint32_t DMA_BUF_SIZE  = 1024;       //   (~5.8 ms @ R=32 input rate)
static const uint32_t OUT_BUF       = 4096;       // streaming buffer to dac_write
static const int32_t  GAIN_ONE      = 65536;      // Q16 unity gain
static const int32_t  FADE_STEP     = 4096;       // ~47 ms fade @ 44.1k chunks
static const int32_t  ERR_CLAMP     = 1024;       // +-4 LSB shaper state limit
                                                     // Phase 5: raised from 512 — with a
                                                     // calibrated LUT the loop error carries
                                                     // the INL (|e| up to ~617 at 2 LSB INL;
                                                     // host-replica proof: 512 clips, 85/85
                                                     // stable at 1024; ideal |e|<=383 unchanged)
static const uint32_t GOERTZ_WIN    = 8192;       // error window for THD estimate
static const int DEFAULT_VOLUME_PCT = 85;
static const int WRITER_PRIO  = 12;
static const int WRITER_STACK = 6144;

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------
static BluetoothA2DPSink a2dp_sink;
static dac_continuous_handle_t s_dac = nullptr;
static RingbufHandle_t s_rb = nullptr;
static TaskHandle_t s_writer_task = nullptr;
static volatile uint32_t s_dac_freq = 0;   // freq_hz programmed (Fs x R)

static volatile uint32_t s_rate = 44100;
static volatile uint8_t  s_channels = 2;
static volatile int32_t  s_base_gain = DEFAULT_VOLUME_PCT * GAIN_ONE / 100;

// Phase 2: volume smoothing + soft-clip limiter + headroom --------------
// Volume changes ramp per chunk (VOL_SMOOTH_STEP = GAIN_ONE/8 -> ~46 ms for
// a full 0..100% swing at the 5.8 ms chunk rate) instead of stepping, which
// audibly clicks on loud content.
static const int32_t VOL_SMOOTH_STEP = 8192;    // Q16 per chunk
static const int32_t RIDER_REL_Q16   = 6043;    // Q16 per-frame release (~60 ms tau)
static volatile int32_t s_vol_ramp = DEFAULT_VOLUME_PCT * GAIN_ONE / 100;
static volatile int32_t s_rider    = 65536;     // Q16 limiter gain-rider (unity)
// Headroom ceiling, Q16 of full scale. DEFAULT = 65536 = OFF: the bench
// "sine @ -6 dBFS" is -6 dBFS RMS = -3 dBFS PEAK, so any ceiling at or below
// -3 dBFS peak would engage inside the benchmark and break the transparency
// gate. The limiter is therefore opt-in: 'hr' cycles -3 dB / -6 dB / OFF.
static volatile int32_t s_hr_q16   = 65536;
static bool s_dac_ever_started = false;         // cold-boot flag: DC bias ramp
// Phase 3: 2x half-band FIR (11-tap Kaiser beta=3.0, approved design).
// Default ON; 'f0'/'f1' toggles for A/B against the pure R x linear path.
// R < 4 bypasses the FIR bit-exactly (the Phase 2 path).
static volatile bool s_fir_on = true;

// experimental DSP config (loop task <-> writer task)
static volatile uint8_t  s_os        = 16;   // active oversampling ratio
static volatile uint8_t  s_os_req    = 16;
static volatile bool     s_dither    = true;
static volatile uint8_t  s_ns_order  = 2;    // 0=off, 1=first, 2=second (Phase 4
                                             // default: shaped dither), 3=FIR
static volatile bool     s_dac_dirty = false;
static volatile bool     s_probe_done = false;

// writer-task requests
static volatile bool s_selftest_req = false;
static volatile bool s_bench_req    = false;
static volatile bool s_fl_req       = false;
static volatile bool s_gen_req      = false;
static volatile bool s_probe_req    = false;

// generator (fixed point): phase Q16 over a 1024-entry table
enum { GEN_OFF = 0, GEN_SWEEP, GEN_TONE };
static volatile int      s_gen_mode = GEN_OFF;
static volatile uint32_t g_frames_left = 0;
static uint32_t g_frames_total = 0, g_idx = 0;
static uint32_t g_phase = 0, g_inc = 0, g_kQ16 = 65536;
static int32_t  g_ampQ15 = 0;
static int      g_mask = 3;

// statistics
// PRO runtime monitor (Phase A): cheap counters updated from task contexts;
// races between BT task and writer task are benign for approximate stats.
static volatile uint32_t s_underruns = 0;
static volatile uint32_t s_overruns  = 0;
static volatile uint32_t s_dma_timeouts = 0;
static volatile uint32_t s_chunks = 0;
static volatile int      s_phone_volume = -1;
static int32_t s_fade = 0;
static volatile uint32_t s_bt_packets = 0;      // on_pcm callbacks
static volatile uint32_t s_bt_bytes = 0;        // PCM bytes delivered by BT
static volatile uint32_t s_cb_min_us = 0xFFFFFFFFu;  // on_pcm interval min
static volatile uint32_t s_cb_max_us = 0;            // on_pcm interval max
static volatile uint32_t s_cb_avg_us = 0;            // on_pcm interval EMA
static volatile uint32_t s_chunk_avg_us = 0;         // writer chunk wall time
static volatile uint32_t s_chunk_peak_us = 0;        //   peak (paced)
static volatile uint32_t s_ring_used_max = 0;        // max ring occupancy B
static uint32_t s_heap_min = 0xFFFFFFFFu;            // free-heap watermark
static uint32_t s_runtime_s = 0;                     // uptime seconds

// ---- per-channel DSP state ----
// Phase 1B: 'prev' (last input sample) was replaced by 'acc', a fixed-point
// ramp accumulator kept EXACTLY at (cur << kR) between frames (no rounding
// bias baked in; reset-to-zero == (0 << kR) is exact). The Bresenham
// remainder is gone: the ramp position lives in acc during the frame.
typedef struct {
  int32_t acc;           // ramp accumulator == (last frame value << kR)
  int32_t e1, e2, e3;    // noise shaper error history (clamped); e3: Phase 4
                         //   3rd-order state — dead weight for ORDER < 3
  int32_t box[64];       // in-band boxcar window (max R = 64)
  int32_t boxSum;
  uint32_t boxIdx;
  int32_t rcY;           // RC @20kHz filter state (metrics only)
  int32_t hA, hB, hC;    // Phase 3 FIR delay line, packed int16 pairs:
                         //   hA = hist[0]|hist[1]<<16 ... hC = hist[4]|hist[5]<<16
                         //   (hist[5] = newest sample; memset-zero = empty)
} chan_t;

static chan_t chL = {}, chR = {};
// One xorshift per input frame feeds BOTH channels: byte fields 0/1 -> LEFT
// TPDF, fields 2/3 -> RIGHT TPDF (uniform bits, statistically independent
// dither; ~30 cycles/byte cheaper than two per-channel RNGs).
static uint32_t s_pair_rng = 0x9E3779B9u;
static int16_t  s_stage[CHUNK_FRAMES * 2];  // PCM staging
static uint8_t  s_out[OUT_BUF];             // streaming buffer to the DMA
static uint32_t s_outPos = 0;
static volatile bool s_write_en = false;    // false = discard (CPU benchmark)

// ---- Phase 5: realized-output LUT (DAC INL/DNL calibration feedback) ----
// The shaper's error reference ro = lut[q] replaces the ideal (q<<8)-32768.
// Design (α, approved): zero-branch hot-loop switching via the s_dac_lut
// pointer — identity table by default, pointer swaps at command time. The
// pointer is loop-invariant (loaded once per chunk). int16_t: 512 B DRAM,
// addx2 + l16si (free sign-extension); range is provably sufficient because
// the DAC output is rail-bounded (ro_real(0) >= -32768, ro_real(255) <= 32767).
// Guard: |entry - identity(q)| <= LUT_MAX_DELTA (3 LSB) at load time.
static const int32_t LUT_MAX_DELTA = 768;
static int16_t s_dac_lut_ideal[256];        // identity, filled once in setup()
static int16_t s_dac_lut_custom[256];       // calibration target (lutd writes)
static int16_t *s_dac_lut = s_dac_lut_ideal;

static int16_t s_sine[1024];                // sine LUT, filled once in setup()

// ---- digital error metrics (benchmark only) ----
static volatile bool s_metrics_on = false;
static uint64_t m_err2 = 0, m_ib2box = 0, m_ib2rc = 0, m_n = 0;
static int64_t m_sum = 0;   // signed: mean output error (DC)
static uint32_t m_max = 0;
static int32_t  m_rcAlpha = 0;              // Q15 one-pole coefficient
static double   g_cos[4], g_s1[4], g_s2[4]; // Goertzel harmonics (L channel)
static double   g_f0 = 1000.0;              // bin-centred fundamental
static uint32_t g_widx = 0;
// Phase 3 flatness/image probes (bench-only, L channel output codes):
// g_q* = Goertzel at the tone bin (output fundamental), g_i* = Goertzel at
// the first image bin Fs - f0 (the 2x zero-stuff image pair sits at Fs+-f0).
static double   g_qc, g_q1, g_q2;
static double   g_ic, g_i1, g_i2;

static void dsp_reset_states() {
  s_pair_rng = 0x9E3779B9u;
  memset(&chL, 0, sizeof(chL));
  memset(&chR, 0, sizeof(chR));
  s_outPos = 0;
  s_fade = 0;
  s_rider = 65536;            // limiter gain-rider back to unity
  s_vol_ramp = s_base_gain;   // volume smoothing starts at the current target
}

// ---------------------------------------------------------------------------
// DAC driver (esp_driver_dac continuous DMA, ALTER = true stereo)
// ---------------------------------------------------------------------------
static bool dac_setup() {
  uint32_t fs = s_rate;
  uint32_t conv_rate = fs * s_os;        // freq_hz = per-channel rate (measured)
  uint32_t byte_rate = conv_rate * 2u;   // input byte consumption

  if (s_dac != nullptr) {
    dac_continuous_disable(s_dac);
    dac_continuous_del_channels(s_dac);
    s_dac = nullptr;
  }

  dac_continuous_config_t cfg = {
      .chan_mask = DAC_CHANNEL_MASK_ALL,
      .desc_num = DMA_DESC_NUM,
      .buf_size = DMA_BUF_SIZE,
      .freq_hz = conv_rate,
      .offset = 0,
      .clk_src = DAC_DIGI_CLK_SRC_DEFAULT,
      .chan_mode = DAC_CHANNEL_MODE_ALTER,
  };

  esp_err_t err = dac_continuous_new_channels(&cfg, &s_dac);
  if (err != ESP_OK) {
    Serial.printf("[DAC] new_channels failed: %d (%s)\n", err, esp_err_to_name(err));
    return false;
  }
  err = dac_continuous_enable(s_dac);
  if (err != ESP_OK) {
    Serial.printf("[DAC] enable failed: %d (%s)\n", err, esp_err_to_name(err));
    return false;
  }

  dsp_reset_states();  // fresh DSP state + fade
  s_dac_freq = conv_rate;
  static uint8_t silence[DMA_BUF_SIZE];
  memset(silence, 128, sizeof(silence));
  if (!s_dac_ever_started) {
    // Phase 2: TRUE cold-boot DC bias ramp. The DAC pin sits at 0 V (code 0)
    // from power-on; jumping straight to mid-scale (code 128 = ~1.65 V) is
    // the boot pop. Drive a LINEAR ramp 0 -> 128 over ~150 ms at the raw DAC
    // byte rate (2 x freq_hz; both channels carried equally in ALTER mode),
    // paced by the blocking DMA writes. Runs before the writer task exists,
    // so nothing else touches the DAC during the ramp.
    s_dac_ever_started = true;
    const uint32_t total = conv_rate * 3u / 10u;       // 0.15 s x (2 x freq_hz)
    uint32_t done_b = 0;
    while (done_b < total) {
      uint32_t chunk = total - done_b < DMA_BUF_SIZE ? total - done_b : DMA_BUF_SIZE;
      for (uint32_t j = 0; j < chunk; j++)
        silence[j] = (uint8_t)((uint32_t)128u * (done_b + j + 1u) / total);
      size_t loaded = 0;
      dac_continuous_write(s_dac, silence, chunk, &loaded, 100);
      done_b += chunk;
    }
    Serial.printf("[DAC] cold-boot DC bias ramp 0->128 over %lu ms (%lu bytes)\n",
                  (unsigned long)((uint64_t)total * 1000ULL / (2 * conv_rate)),
                  (unsigned long)total);
  } else {
    // Runtime rebuild (r16<->r32 etc.): hold steady mid-scale (code 128),
    // never dip to 0 V - the AC fade-out/fade-in around the rebuild already
    // guarantees a pop-free switch; the pin never leaves ~1.65 V.
    for (uint32_t i = 0; i < DMA_DESC_NUM; i++) {
      dac_continuous_write(s_dac, silence, sizeof(silence), nullptr, 100);
    }
  }

  Serial.printf("[DAC] Fs=%lu Hz OS=%lux | freq_hz=%lu Hz | input %lu B/s | "
                "ALTER stereo | ring %lu ms\n",
                (unsigned long)fs, (unsigned)s_os, (unsigned long)conv_rate,
                (unsigned long)byte_rate,
                (unsigned long)((DMA_DESC_NUM * DMA_BUF_SIZE) * 1000ULL / byte_rate));
  return true;
}

// Blocking, DMA-paced write (paces the writer task in real time)
static inline void dac_write(const uint8_t *buf, size_t len) {
  if (s_dac == nullptr) return;
  size_t loaded = 0;
  esp_err_t err = dac_continuous_write(s_dac, (uint8_t *)buf, len, &loaded, 50);
  if (err != ESP_OK) s_dma_timeouts++;
}

// ---------------------------------------------------------------------------
// Driver frequency probe: REAL on-device evidence for the R=64 decision.
// Writes silence (inaudible) and measures the sustained byte rate.
// Runs inside the writer task; normal playback resumes afterwards.
// ---------------------------------------------------------------------------
static void run_probe() {
  struct P { const char *name; uint32_t freq; dac_continuous_digi_clk_src_t clk; };
  static const P tests[] = {
    { "DEFAULT 2.8224 MHz (R64@44.1k)", 2822400, DAC_DIGI_CLK_SRC_DEFAULT },
    { "APLL    2.8224 MHz (R64@44.1k)", 2822400, DAC_DIGI_CLK_SRC_APLL },
    { "DEFAULT 2.5000 MHz (driver max )", 2500000, DAC_DIGI_CLK_SRC_DEFAULT },
    { "DEFAULT 1.4112 MHz (R32@44.1k)  ", 1411200, DAC_DIGI_CLK_SRC_DEFAULT },
  };
  Serial.println("[PROBE] DAC frequency capability (silence output, BT keeps running)");
  if (s_dac) {
    dac_continuous_disable(s_dac);
    dac_continuous_del_channels(s_dac);
    s_dac = nullptr;
  }
  static uint8_t sil[DMA_BUF_SIZE];
  memset(sil, 128, sizeof(sil));
  for (const P &t : tests) {
    dac_continuous_config_t cfg = {
        .chan_mask = DAC_CHANNEL_MASK_ALL,
        .desc_num = DMA_DESC_NUM,
        .buf_size = DMA_BUF_SIZE,
        .freq_hz = t.freq,
        .offset = 0,
        .clk_src = t.clk,
        .chan_mode = DAC_CHANNEL_MODE_ALTER,
    };
    esp_err_t err = dac_continuous_new_channels(&cfg, &s_dac);
    if (err != ESP_OK) {
      Serial.printf("[PROBE] %-34s -> REFUSED %d (%s)\n", t.name, err, esp_err_to_name(err));
      s_dac = nullptr;
      continue;
    }
    dac_continuous_enable(s_dac);
    for (uint32_t i = 0; i < DMA_DESC_NUM; i++) {
      dac_continuous_write(s_dac, sil, sizeof(sil), nullptr, 100);
    }
    size_t done = 0, guard = 0;
    int64_t t0 = esp_timer_get_time();
    while (done < 256u * 1024 && guard++ < 4096) {
      size_t loaded = 0;
      esp_err_t e2 = dac_continuous_write(s_dac, sil, sizeof(sil), &loaded, 50);
      done += loaded;
      if (e2 != ESP_OK) s_dma_timeouts++;
    }
    int64_t tdt = esp_timer_get_time() - t0;
    double bps = tdt > 0 ? (double)done * 1000000.0 / tdt : 0;
    Serial.printf("[PROBE] %-34s -> OK, sustained %.0f B/s (%.2fx of 2xfreq=%lu)\n",
                  t.name, bps, bps / (2.0 * t.freq), (unsigned long)(2 * t.freq));
    dac_continuous_disable(s_dac);
    dac_continuous_del_channels(s_dac);
    s_dac = nullptr;
  }
  Serial.println("[PROBE] verdict: R=64 needs 2.8224 MHz -> see REFUSED lines above; "
                 "R=32 (1.4112 MHz) is the practical power-of-2 ceiling.");
  dac_setup();  // restore the normal configuration
  s_probe_done = true;
}

// ---------------------------------------------------------------------------
// Phase 5: DAC INL/DNL calibration probe. Holds single codes (c<code>) or a
// stepped sweep (cs<dwell_ms>) so an EXTERNAL precision meter / ADC / audio
// analyzer can measure the chip's 256 real levels. The internal ADC is NOT
// used (its own INL is worse than the DAC's). Runs inside the writer task:
// the PCM ring fills (BT overruns expected, same as the bench), then normal
// playback resumes. Always starts and ends at mid-scale (code 128).
static volatile bool s_cal_req   = false;
static volatile bool s_cal_abort = false;
static volatile int  s_cal_mode  = 0;       // 1 = hold single code, 2 = sweep
static volatile int  s_cal_code  = 128;
static volatile int  s_cal_dwell = 20;      // ms per code (sweep)

static void run_dac_cal() {
  Serial.println("[CAL] WARNING: disconnect speaker/amp before DC probe");
  static uint8_t buf[DMA_BUF_SIZE];
  memset(buf, 128, sizeof(buf));            // prefill mid-scale
  for (uint32_t i = 0; i < DMA_DESC_NUM; i++) dac_write(buf, DMA_BUF_SIZE);
  uint32_t buf_ms = (uint32_t)((uint64_t)DMA_BUF_SIZE * 1000ULL /
                               ((uint64_t)s_rate * 2u * s_os));
  if (buf_ms == 0) buf_ms = 1;
  s_cal_abort = false;
  if (s_cal_mode == 1) {
    memset(buf, s_cal_code, sizeof(buf));
    Serial.printf("[CAL] HOLD code=%u V=%.4f (send 'cx' to stop; 60 s max)\n",
                  (unsigned)s_cal_code, 3.3 * s_cal_code / 255.0);
    uint32_t guards = 60000UL / buf_ms;      // 60 s hard cap
    while (!s_cal_abort && guards--) dac_write(buf, DMA_BUF_SIZE);
  } else {
    Serial.printf("[CAL] SWEEP 0..255 dwell=%ums (send 'cx' to stop)\n",
                  (unsigned)s_cal_dwell);
    for (int q = 0; q < 256 && !s_cal_abort; q++) {
      memset(buf, q, sizeof(buf));
      uint32_t reps = (s_cal_dwell + buf_ms - 1) / buf_ms;
      if (reps == 0) reps = 1;
      for (uint32_t r = 0; r < reps && !s_cal_abort; r++) dac_write(buf, DMA_BUF_SIZE);
      Serial.printf("[CAL] code=%u V=%.4f\n", (unsigned)q, 3.3 * q / 255.0);
    }
  }
  memset(buf, 128, sizeof(buf));            // restore mid-scale
  for (uint32_t i = 0; i < DMA_DESC_NUM; i++) dac_write(buf, DMA_BUF_SIZE);
  Serial.println("[CAL] probe done - back to mid-scale, audio resumes");
}

// ---------------------------------------------------------------------------
// Fixed-point DSP core
// ---------------------------------------------------------------------------
// Phase 1C: xorshift state is a caller LOCAL (hoisted per chunk), passed by
// reference so the RMW never touches the global; after inlining GCC keeps
// the referenced local in a register (same pattern that won in Phase 1B).
static inline uint32_t dsp_rng(uint32_t &s) {
  s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s;
}

// Phase 2: quadratic soft-knee, applied per SAMPLE only when the frame
// envelope is above the knee. Continuous value AND slope at the knee and
// asymptotically approaches the ceiling (never exceeds it): for |x| > T,
//   y = C - (C-T)^2 / (|x| + C - 2T)
// Pure int32 (tail^2 <= ~67M for any reachable ceiling). Zero cost when the
// caller's envelope check says the knee is not engaged (bench transparency).
static inline int32_t dsp_softknee(int32_t x, int32_t C, int32_t tail) {
  int32_t ax = x < 0 ? -x : x;
  int32_t y = C - (int32_t)((int64_t)tail * tail / (uint32_t)(ax + tail));
  return x < 0 ? -y : y;
}

// Goertzel + metric feed for the TRUE output error of the LEFT channel
static inline void m_feed(int32_t eo) {
  m_n++;
  m_err2 += (uint64_t)((int64_t)eo * eo);
  m_sum += eo;
  uint32_t ae = (uint32_t)(eo < 0 ? -eo : eo);
  if (ae > m_max) m_max = ae;
  if (g_widx < GOERTZ_WIN) {  // digital THD estimate: harmonics 2..5 kHz
    for (int k = 0; k < 4; k++) {
      double nw = 2.0 * g_cos[k] * g_s1[k] - g_s2[k] + (double)eo;
      g_s2[k] = g_s1[k];
      g_s1[k] = nw;
    }
    g_widx++;
  }
}

// One sub-sample of one channel. ORDER: 0 none / 1 first / 2 second / 3 third
// (FIR, opt-in via n3; default runtime mode is ORDER 2).
// MET: compile-time switch so the CPU benchmark path stays metric-free.
// Shaper state e1/e2/e3 passes by reference into caller locals (the pattern
// measured fastest in Phase 1B; the by-value struct variant REGRESSED D
// from 51.0 to 62.4 cyc/byte because the FrameIO copy chain defeated SRA).
// Phase 4: op-neutral in-loop SHAPED dither — the dither is injected INSIDE
// the NTF (w = v + fb; u = w + d; e = w - ro), so the shaper noise-shapes
// the dither too: eo = -NTF(z)*(e_q + d) instead of -NTF(z)*e_q + d. The old
// form (e = u - ro) left D(z) outside the NTF: its flat in-band floor was the
// 1/sqrt(6*32) boxcar fingerprint and the RC gate's dominant error term.
// ORDER 3 feedback: fb = round24531(e1 - e2) + e3 (Q2.13 a1 = 2.99492,
// +4096 = round-to-nearest so signed truncation bias cannot leak DC into q).
template <uint8_t ORDER, bool MET, int LUTMODE>
static inline __attribute__((always_inline)) uint8_t dsp_sub(
    int32_t &e1, int32_t &e2, int32_t &e3, chan_t &ch, int32_t v, uint8_t R,
    uint8_t kR, uint32_t wD, bool isL) {
  int32_t d = 0;
  if (wD) {                                        // wD==0 -> dither off
    uint32_t b = isL ? (wD & 0xFFFFu) : (wD >> 16);
    d = (int32_t)(b & 0xFF) - (int32_t)((b >> 8) & 0xFF);   // TPDF ~ +-1 LSB
  }
  int32_t fb;
  if (ORDER == 1)      fb = e1;
  else if (ORDER == 2) fb = 2 * e1 - e2;
  else if (ORDER == 3) fb = ((24531 * (e1 - e2) + 4096) >> 13) + e3;
  else                 fb = 0;
  const int32_t w = v + fb;                        // pre-dither shaped value
  const int32_t u = w + d;
  int32_t q = (u + 32896) >> 8;                    // round((u+32768)/256)
  if (q < 0) q = 0; else if (q > 255) q = 255;     // hard clip, no wrap
  int32_t ro = 0;
  if (ORDER || MET) {                              // Phase 5: realised output.
    if (LUTMODE == 1)      ro = s_dac_lut_custom[q];   // compile-time table (RT)
    else if (LUTMODE == 2) ro = (s_dac_lut != s_dac_lut_ideal)
                                     ? s_dac_lut[q]  // runtime select (bench-only,
                                     : ((q << 8) - 32768);    // not cycle-gated)
    else                   ro = (q << 8) - 32768;  // LUTMODE 0: exact Phase 4
  }  // LUTMODE 0 folds to Phase 4 codegen; no LUT params cross the hot path.
  if (ORDER) {
    int32_t e = w - ro;                            // error EXCLUDES dither
    if (e > ERR_CLAMP) e = ERR_CLAMP;              // leaky clamp: stability,
    else if (e < -ERR_CLAMP) e = -ERR_CLAMP;       // no DC runaway at rails
    if (ORDER == 3) e3 = e2;                       // dead store for ORDER<3
    e2 = e1; e1 = e;
  }
  if (MET) {
    int32_t eo = ro - v;                           // TRUE output error
    if (isL) {                                     // L only: L==R in benchmarks
      if (g_widx < GOERTZ_WIN) {                   // Phase 3 flatness/image probes
        double rod = (double)ro;                   // realised output (PCM units)
        double nq = 2.0 * g_qc * g_q1 - g_q2 + rod; g_q2 = g_q1; g_q1 = nq;
        double ni = 2.0 * g_ic * g_i1 - g_i2 + rod; g_i2 = g_i1; g_i1 = ni;
      }
      ch.boxSum += eo - ch.box[ch.boxIdx];         // boxcar-R in-band estimate
      ch.box[ch.boxIdx] = eo;
      ch.boxIdx = (ch.boxIdx + 1) & (R - 1);
      int32_t ib = ch.boxSum >> kR;
      m_ib2box += (uint64_t)((int64_t)ib * ib);
      ch.rcY += ((eo - ch.rcY) * m_rcAlpha) >> 15; // one-pole RC @ 20 kHz
      m_ib2rc += (uint64_t)((int64_t)ch.rcY * ch.rcY);
      m_feed(eo);
    }
  }
  return (uint8_t)q;
}

// One input frame -> 2R DAC bytes (per sub-ramp: 2R DAC bytes).
//
// Phase 1B INTERPOLATION (approved statistical-equivalence change): the
// Bresenham (v, rem, q, r - 4 registers per channel, 2 data-dependent
// branches per sub-sample) is replaced by a BRANCHLESS fixed-point ramp:
//
//   persistent  ch.acc == (cur << kR)              (exact between frames)
//   frame entry accH = ch.acc + half, half = R>>1  -> (prev<<kR) + half
//   i = 0      emits prev = ch.acc >> kR           (EXACT previous sample)
//   i = 1..R-1 accH += dl; emit (accH >> kR)       (round-to-nearest ramp)
//   frame end  ch.acc = accH - half + dl == (cur << kR)   (exact, invariant)
//
// Overflow proof: |accH| <= 32767*64 + 32 + 63*65535 ~ 6.2e6 << 2^31.
//
// Phase 3 SUB-RAMP STRUCTURE: the frame body is TWO sequential ramp loops
// over a shared accumulator.
//   Bypass (Phase 2 path): Rh = Rh2 = R, kR = kR_orig. Loop 1 runs the FULL
//     Phase 2 ramp (bit-identical); the midpoint block is skipped
//     (i == Rh2); loop 2 is empty.
//   FIR path: Rh = R_orig/2, Rh2 = R_orig, kR = kR_orig - 1. Loop 1 ramps
//     prev -> yA (the computed knot, passed as Lin/Rin); the midpoint
//     re-anchors EXACTLY at yA (acc == yA<<kR by the invariant), reloads
//     the passthrough knot yB = ch.hB>>16 FROM MEMORY (no knot register
//     lives across loop 1 - the Phase 1C register lesson, measured +4
//     cyc/byte when it did), and loop 2 emits yA exactly at i=Rh then ramps
//     to yB. The acc invariant hands yB to the next frame's i=0.
// Loop bounds: Rh (loop 1) and Rh2 (loop 2, == Rh for bypass so loop 2 is
// empty). One call site per (ORDER, MET) keeps the template at 6 inline
// copies. maskR carries (R_orig - 1): the METRICS boxcar keeps the ORIGINAL
// window even when the ramp runs at R/2 (Rm/kRm; dead in the MET=false CPU
// path). In-loop live set = Phase 1B/1C: accL, accR, dl, dr, op, i, Rh, kR,
// wD + e1/e2/e3 refs. Phase 4 adds: (a) the 16-bit packed output store under
// ORDER >= 2 (one aligned s16i replaces two s8i; outPos stays even because
// every frame emits 2*Rh2 bytes and flushes only at frame boundaries);
// (b) the frame-level latch guard (ORDER 3 only, template-gated so D pays
// zero): all 3 shaper states pinned at +-ERR_CLAMP for 32 frames -> soft
// reset. Host-replica proof: DC@FS recovers, matrix 100% bounded.
static uint32_t s_latch_ct = 0;                    // guard persistence counter
template <uint8_t ORDER, bool MET, int LUTMODE>
static inline __attribute__((always_inline)) void dsp_frame_t(
    int32_t Lin, int32_t Rin, uint8_t Rh, uint8_t Rh2, uint8_t kR,
    uint32_t maskR, bool dith, int32_t &e1L, int32_t &e2L, int32_t &e3L,
    int32_t &e1R, int32_t &e2R, int32_t &e3R, uint32_t &outPos) {
  const uint8_t Rm = (uint8_t)(maskR + 1u);          // R_orig (metrics boxcar)
  const uint8_t kRm = (uint8_t)__builtin_ctz(maskR + 1u);
  const int32_t half = (int32_t)Rh >> 1;             // rounding bias (0 for R=1)
  int32_t accL = chL.acc, accR = chR.acc;
  const int32_t prevL = accL >> kR;                  // exact cur_{n-1}
  const int32_t prevR = accR >> kR;
  int32_t dl = Lin - prevL;
  int32_t dr = Rin - prevR;
  accL += half;                                      // (prev<<kR) + half
  accR += half;
  if (outPos + 2u * Rh2 > OUT_BUF) {                 // streaming flush
    if (s_write_en) dac_write(s_out, outPos);        // DMA-paced in real time;
    outPos = 0;                                      // discarded in CPU bench
  }
  uint8_t *op = s_out + outPos;   // NOTE: __restrict__ was measured SLOWER on
                                  // this toolchain: esp-x32/2601 emits a 'memw'
                                  // barrier after every store through a
                                  // restrict pointer (10,507 barriers build-wide,
                                  // 2 per inner-loop iteration). Without it the
                                  // binary has zero memw - keep it off here.
  uint32_t wD = dith ? dsp_rng(s_pair_rng) : 0u;     // fresh TPDF pair draw
  uint8_t qL = dsp_sub<ORDER, MET, LUTMODE>(e1L, e2L, e3L, chL, prevL, Rm, kRm, wD, true);
  uint8_t qR = dsp_sub<ORDER, MET, LUTMODE>(e1R, e2R, e3R, chR, prevR, Rm, kRm, wD, false);
  if (ORDER >= 2) {                                  // packed pair store
    *(uint16_t *)op = (uint16_t)(qL | ((uint16_t)qR << 8));
    op += 2;
  } else { *op++ = qL; *op++ = qR; }
  uint8_t i = 1;
  for (; i < Rh; i++) {
    accL += dl;                                      // branchless ramp step
    accR += dr;
    wD = dith ? dsp_rng(s_pair_rng) : 0u;            // per sub-sample pair
    qL = dsp_sub<ORDER, MET, LUTMODE>(e1L, e2L, e3L, chL, accL >> kR, Rm, kRm, wD, true);
    qR = dsp_sub<ORDER, MET, LUTMODE>(e1R, e2R, e3R, chR, accR >> kR, Rm, kRm, wD, false);
    if (ORDER >= 2) {
      *(uint16_t *)op = (uint16_t)(qL | ((uint16_t)qR << 8));
      op += 2;
    } else { *op++ = qL; *op++ = qR; }
  }
  accL = accL - half + dl;                           // == (Lin << kR) exact
  accR = accR - half + dr;
  if (i < Rh2) {                                     // FIR second sub-ramp only
    // Re-anchor at the computed knot yA (== acc>>kR, exact) and ramp to the
    // exact passthrough knot yB (written by dsp_fir2 this frame). The
    // (int16_t) cast is REQUIRED: >>16 alone sign-extends and, combined
    // with the packed history, returns -1 whenever the raw pattern's top
    // bit is set (the same poison as the dsp_fir2 shift bug).
    dl = (int16_t)((uint32_t)chL.hB >> 16) - (accL >> kR);
    dr = (int16_t)((uint32_t)chR.hB >> 16) - (accR >> kR);
    accL += half;                                    // fresh rounding bias
    accR += half;
    wD = dith ? dsp_rng(s_pair_rng) : 0u;
    qL = dsp_sub<ORDER, MET, LUTMODE>(e1L, e2L, e3L, chL, accL >> kR, Rm, kRm, wD, true);
    qR = dsp_sub<ORDER, MET, LUTMODE>(e1R, e2R, e3R, chR, accR >> kR, Rm, kRm, wD, false);
    if (ORDER >= 2) {
      *(uint16_t *)op = (uint16_t)(qL | ((uint16_t)qR << 8));
      op += 2;
    } else { *op++ = qL; *op++ = qR; }
    for (i++; i < Rh2; i++) {                        // add-then-emit phase
      accL += dl;
      accR += dr;
      wD = dith ? dsp_rng(s_pair_rng) : 0u;
      qL = dsp_sub<ORDER, MET, LUTMODE>(e1L, e2L, e3L, chL, accL >> kR, Rm, kRm, wD, true);
      qR = dsp_sub<ORDER, MET, LUTMODE>(e1R, e2R, e3R, chR, accR >> kR, Rm, kRm, wD, false);
      if (ORDER >= 2) {
        *(uint16_t *)op = (uint16_t)(qL | ((uint16_t)qR << 8));
        op += 2;
      } else { *op++ = qL; *op++ = qR; }
    }
    accL = accL - half + dl;                         // == (yB << kR) exact
    accR = accR - half + dr;
  }
  chL.acc = accL; chR.acc = accR;
  if (ORDER == 3) {                    // Phase 4 latch guard (template-gated:
    const bool lat =                   // zero cost for ORDER 0/1/2)
        ((e1L == ERR_CLAMP || e1L == -ERR_CLAMP) && e2L == e1L && e3L == e1L) ||
        ((e1R == ERR_CLAMP || e1R == -ERR_CLAMP) && e2R == e1R && e3R == e1R);
    if (lat && ++s_latch_ct >= 32) {
      e1L = e2L = e3L = 0;             // soft reset; replica proof: DC@FS
      e1R = e2R = e3R = 0;             // returns to the e==0 fixed point
      s_latch_ct = 0;
    } else if (!lat) s_latch_ct = 0;
  }
  outPos = (uint32_t)(op - s_out);
}

// Phase 5: the MET=true copies live in a noinline callee so the cycle-gated
// MET=false copies keep a small function body (GCC's register allocation is
// per-function; the LUT copies inflated it). The ABI-boundary cost (+8 cyc/byte,
// Phase 1C evidence) lands ONLY on the bench metrics pass - the gated audio
// rows never enter this function.
template <uint8_t ORDER>
static __attribute__((noinline)) void dsp_metrics_frame(
    int32_t Lin, int32_t Rin, uint8_t Rh, uint8_t Rh2, uint8_t kR,
    uint32_t maskR, bool dith, int32_t &e1L, int32_t &e2L, int32_t &e3L,
    int32_t &e1R, int32_t &e2R, int32_t &e3R, uint32_t &outPos) {
  if (ORDER == 0)      dsp_frame_t<0, true, 2>(Lin, Rin, Rh, Rh2, kR, maskR, dith, e1L, e2L, e3L, e1R, e2R, e3R, outPos);
  else if (ORDER == 1) dsp_frame_t<1, true, 2>(Lin, Rin, Rh, Rh2, kR, maskR, dith, e1L, e2L, e3L, e1R, e2R, e3R, outPos);
  else if (ORDER == 2) dsp_frame_t<2, true, 2>(Lin, Rin, Rh, Rh2, kR, maskR, dith, e1L, e2L, e3L, e1R, e2R, e3R, outPos);
  else                 dsp_frame_t<3, true, 2>(Lin, Rin, Rh, Rh2, kR, maskR, dith, e1L, e2L, e3L, e1R, e2R, e3R, outPos);
}

// ---------------------------------------------------------------------------
// Phase 3: one input sample -> the two 2x-rate samples of the half-band FIR.
// 11-tap Kaiser beta=3.0, Q2.14 polyphase with the CORRECTED unity branch
// gain (zero-stuffing halves DC, so each branch must sum to 2^13):
//   branch A (computed, t = m-2.5): 214*(x[m]+x[m-5]) - 1087*(x[m-1]+x[m-4])
//                                   + 4969*(x[m-2]+x[m-3]), >>13 + 4096 bias
//                                   -> sum 8192 = 1.000000 DC (round-half-down,
//                                   exact for constant input)
//   branch B (center tap): yB = x[m-2] EXACT 1.0x passthrough, zero shifts
// L1_branchA = 12,540 -> |num| <= 12540*32768 + 4096 = 410.9e6 < 2^31 (5.2x
// margin). yA clamps to +-32767 (approved guard; on real audio it never
// trips - single tones cannot overshoot, the quantiser re-clamps anyway).
// The delay line lives in chan_t MEMORY (hA/hB/hC packed int32, yB knot):
// the Phase 1C evidence is unambiguous - ANY extra chunk-level live value
// spills the ORDER=1 inner loop (a register-resident delay line measured
// +5.9 cyc/byte at R=32 from per-iteration stack traffic). Loading 3 words
// and storing 3+1 per frame OUTSIDE the inner loop is the cheap form.
// ---------------------------------------------------------------------------
static inline __attribute__((always_inline)) void dsp_fir2(
    chan_t &ch, int32_t x, int32_t &yA) {
  // PACKING NOTE: the halves are raw 16-bit patterns. All cross-word moves
  // use UNSIGNED shifts - an arithmetic >>16 sign-extends the upper half
  // and the OR then poisons the high half with 0xFFFF (the delay line
  // collapses to all -1s the first time any history sample goes negative,
  // measured on-host: yA stuck at 214*x>>13, yB stuck at -1). Signed VALUE
  // comes from the (int16_t) truncating casts on use.
  const uint32_t uA = (uint32_t)ch.hA, uB = (uint32_t)ch.hB,
                 uC = (uint32_t)ch.hC;
  const uint32_t nA = (uA >> 16) | (uB << 16);       // hist1|hist2<<16
  const uint32_t nB = (uB >> 16) | (uC << 16);       // hist3|hist4<<16
  const uint32_t nC = (uC >> 16) | ((uint32_t)x << 16); // hist5|x<<16
  ch.hA = (int32_t)nA; ch.hB = (int32_t)nB; ch.hC = (int32_t)nC;
  const int32_t s0 = x + (int16_t)nA;                // x[m]   + x[m-5]  (+214)
  const int32_t s1 = (int16_t)nC + (int16_t)(nA >> 16); // x[m-1] + x[m-4] (-1087)
  const int32_t s2 = (int16_t)(nB >> 16) + (int16_t)nB; // x[m-2] + x[m-3] (+4969)
  int32_t y = (214 * s0 - 1087 * s1 + 4969 * s2 + 4096) >> 13;
  if (y > 32767) y = 32767; else if (y < -32768) y = -32768;
  yA = y;
  // The passthrough knot yB is NOT stored separately: after this update,
  // ch.hB = hist[3]|hist[4]<<16 with hist[4] = x[m-2] = yB, so the second
  // sub-ramp derives it as (int16_t)(ch.hB>>16) at the midpoint.
}

// PCM chunk -> Q16 gain + anti-pop fade -> oversample/dither/shape -> DMA
// ONE function on purpose: an earlier split into a separate _run() callee
// was measured +8 cyc/byte on the dithered rows - the call crosses the
// Xtensa windowed-ABI boundary (callee only gets a8-a15 while the frame
// loop holds ~14 live values -> spills). With runtime 'dith' there are
// only 6 ORDER x MET instantiations, so one merged function has the same
// ~12 KB I-cache footprint as the original baseline and a full window.
static void dsp_convert(const int16_t *pcm, uint32_t frames, bool mono_input,
                        bool data_ok, bool write_to_dac) {
  int32_t fade_target = data_ok ? GAIN_ONE : 0;
  if (s_fade < fade_target) {
    int32_t d = fade_target - s_fade;
    s_fade += (d > FADE_STEP) ? FADE_STEP : d;
  } else if (s_fade > fade_target) {
    int32_t d = s_fade - fade_target;
    s_fade -= (d > FADE_STEP) ? FADE_STEP : d;
  }
  // Phase 2: smooth the user volume toward its target (click-free volume
  // changes), then merge with the connection fade into the chunk-level gain
  // base. ONE Q32 product per frame (gain0 x rider) - no double quantization.
  int32_t vr = s_vol_ramp;
  const int32_t vt = s_base_gain;
  if (vr < vt)      { int32_t d = vt - vr; vr += (d > VOL_SMOOTH_STEP) ? VOL_SMOOTH_STEP : d; }
  else if (vr > vt) { int32_t d = vr - vt; vr -= (d > VOL_SMOOTH_STEP) ? VOL_SMOOTH_STEP : d; }
  s_vol_ramp = vr;
  // Headroom ceiling in sample units + knee start (75% of the ceiling).
  // OFF (s_hr_q16 = 65536) pins both at full scale so the limiter can never
  // engage (full bypass - the knee compare can never fire).
  const int32_t hrC = (int32_t)(((int64_t)s_hr_q16 * 32767) >> 16);
  const int32_t hrT = (s_hr_q16 >= 65536) ? 32767 : (hrC * 3) >> 2;
  const int32_t hrTail = hrC - hrT;
  const int32_t gain0 = (int32_t)(((int64_t)vr * s_fade) >> 16);
  const uint8_t R = s_os;
  const uint8_t kR = (R == 64) ? 6 : (R == 32) ? 5 : (R == 16) ? 4
                     : (R == 8) ? 3 : (R == 4) ? 2 : 0;
  const bool dith = s_dither;                // 1.2: one volatile read per chunk
  s_write_en = write_to_dac;
  const uint8_t ord = s_ns_order;
  const bool met = s_metrics_on;
  // 1.1b: outPos rides in a local (one register) instead of the global.
  // Phase 1B: shaper state e1/e2 rides in locals too - with the Bresenham
  // registers freed, the registerize attempt that lost in Phase 1 is
  // retested here (store back once per chunk below).
  const uint32_t maskR = (1u << kR) - 1u;    // 1.2: chunk-level constant
  // Phase 3: FIR active for R >= 4 (R < 4 keeps the exact Phase 2 path; the
  // half-frame needs kR >= 1 and the kR table only reaches 1 at R >= 2).
  const bool fir = s_fir_on && R >= 4;
  const uint8_t Rh  = fir ? (uint8_t)(R >> 1) : R;   // sub-ramp 1 length
  const uint8_t Rh2 = fir ? R : Rh;                  // total sub-samples/frame
  const uint8_t kRh = fir ? (uint8_t)(kR - 1) : kR;  // sub-ramp shift
  uint32_t outPos = s_outPos;
  int32_t e1L = chL.e1, e2L = chL.e2, e3L = chL.e3;   // Phase 4: e3 locals
  int32_t e1R = chR.e1, e2R = chR.e2, e3R = chR.e3;   // (dead in ORDER<3 paths)
  int16_t *lut = s_dac_lut;          // Phase 5 (α): LUT base, loop-invariant
                                     // (SRA'd through to the inlined copies)
  for (uint32_t i = 0; i < frames; i++) {
    // Phase 2: limiter gain-rider multiplies the chunk gain base per frame
    // (the rider is updated at the END of the frame, so the value used here
    // is one frame old - causal and click-free).
    const int32_t gain = (int32_t)(((int64_t)gain0 * s_rider) >> 16);
    int32_t l, r;
    if (mono_input) {
      l = r = ((int32_t)pcm[i] * gain) >> 16;
    } else {
      l = ((int32_t)pcm[2 * i] * gain) >> 16;
      r = ((int32_t)pcm[2 * i + 1] * gain) >> 16;
    }
    if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
    if (r > 32767) r = 32767; else if (r < -32768) r = -32768;
    // Phase 2 limiter: frame envelope = max(|l|,|r|). Transparent below the
    // knee (the -6 dBFS bench peak never reaches it). When engaged: the
    // quadratic soft-knee caps peaks at the ceiling and the 1-pole gain
    // rider pulls the drive back toward the knee (no lookahead).
    int32_t ax = l < 0 ? -l : l;
    int32_t ar = r < 0 ? -r : r;
    if (ar > ax) ax = ar;
    if (ax > hrT) {
      if (hrTail > 0) {                    // engaged
        l = dsp_softknee(l, hrC, hrTail);
        r = dsp_softknee(r, hrC, hrTail);
        int32_t gt = (int32_t)((int64_t)hrT * 65536 / ax);   // toward the knee
        int32_t rd = s_rider;
        if (gt < rd)      rd += (gt - rd) >> 2;              // fast attack
        else if (gt > rd) rd += (int32_t)(((int64_t)(gt - rd) * RIDER_REL_Q16) >> 16);
        s_rider = rd;
      }
    } else if (s_rider < 65536) {            // below the knee: slow release
      int32_t rd = s_rider;
      rd += (int32_t)(((int64_t)(65536 - rd) * RIDER_REL_Q16) >> 16);
      s_rider = rd;
    }
    // Phase 3/4: one call site per (ORDER, MET) - the FIR path only changes
    // the RUNTIME args (two knots per frame, R/2, kR-1, nh=2), so the
    // template stays at 8 inline copies (Flash) and the inner loop keeps
    // the Phase 1C live set plus e3 (live only in the ORDER 3 copies).
    // dsp_fir2: a0 = computed knot (t = m-2.5), a1 = exact 1.0x passthrough
    // knot (t = m-2).
    int32_t a0L, a0R;
    if (fir) {
      dsp_fir2(chL, l, a0L);
      dsp_fir2(chR, r, a0R);
    } else {
      a0L = l; a0R = r;
    }
    const bool lutOn = (s_dac_lut != s_dac_lut_ideal);  // Phase 5 (β): selects
                                  // compile-time LUT copies; LUTMODE 0 = Phase 4
#define DSP_CALL1(O, M, LM) \
    dsp_frame_t<O, M, LM>(a0L, a0R, Rh, Rh2, kRh, maskR, dith, \
                          e1L, e2L, e3L, e1R, e2R, e3R, outPos)
    if (!met) {
      if (lutOn) {                     // calibrated real-time paths (n1/n2/n3)
        if (ord == 1)      DSP_CALL1(1, false, 1);
        else if (ord == 2) DSP_CALL1(2, false, 1);
        else if (ord == 3) DSP_CALL1(3, false, 1);
        else               DSP_CALL1(0, false, 0);   // n0: no feedback, LUT moot
      } else {                         // identity default: gated copies
        if (ord == 0)      DSP_CALL1(0, false, 0);
        else if (ord == 1) DSP_CALL1(1, false, 0);
        else if (ord == 2) DSP_CALL1(2, false, 0);
        else               DSP_CALL1(3, false, 0);
      }
    } else {                           // bench metrics path (noinline callee)
      if (ord == 0)      dsp_metrics_frame<0>(a0L, a0R, Rh, Rh2, kRh, maskR, dith, e1L, e2L, e3L, e1R, e2R, e3R, outPos);
      else if (ord == 1) dsp_metrics_frame<1>(a0L, a0R, Rh, Rh2, kRh, maskR, dith, e1L, e2L, e3L, e1R, e2R, e3R, outPos);
      else if (ord == 2) dsp_metrics_frame<2>(a0L, a0R, Rh, Rh2, kRh, maskR, dith, e1L, e2L, e3L, e1R, e2R, e3R, outPos);
      else               dsp_metrics_frame<3>(a0L, a0R, Rh, Rh2, kRh, maskR, dith, e1L, e2L, e3L, e1R, e2R, e3R, outPos);
    }
#undef DSP_CALL1
#undef DSP_FRAME_CALL
  }
  chL.e1 = e1L; chL.e2 = e2L; chL.e3 = e3L;
  chR.e1 = e1R; chR.e2 = e2R; chR.e3 = e3R;
  s_outPos = outPos;
  if (write_to_dac && outPos) {
    dac_write(s_out, outPos);
    s_outPos = 0;
  }
}

// ---------------------------------------------------------------------------
// Signal generator (fixed point: sine LUT + Q16 phase, Q16 sweep ramp)
// ---------------------------------------------------------------------------
static void gen_start(int mode, double f0, double f1, double dbfs, float sec, int mask) {
  s_gen_mode = mode;
  double fs = s_rate;
  g_inc = (uint32_t)(f0 * 1024.0 * 65536.0 / fs);
  g_kQ16 = (mode == GEN_SWEEP)
               ? (uint32_t)(pow(f1 / f0, 1.0 / (double)((uint32_t)(fs * sec))) * 65536.0)
               : 65536;
  g_ampQ15 = (int32_t)(32767.0 * pow(10.0, dbfs / 20.0));
  g_frames_total = g_frames_left = (uint32_t)(fs * sec);
  g_idx = 0; g_phase = 0; g_mask = mask;
  s_gen_req = true;
}

static void run_generator() {
  const uint32_t rate = s_rate;
  const uint32_t edge = rate * 30 / 1000;   // 30 ms soft edges (no pop)
  while (g_frames_left) {
    uint32_t n = g_frames_left < CHUNK_FRAMES ? g_frames_left : CHUNK_FRAMES;
    for (uint32_t k = 0; k < n; k++) {
      // Q15 envelope
      uint32_t dEdge = g_idx < g_frames_total - g_idx ? g_idx : g_frames_total - g_idx;
      int32_t env = dEdge < edge ? (int32_t)(dEdge * 32767 / edge) : 32767;
      int32_t s = ((int32_t)s_sine[(g_phase >> 16) & 1023] * g_ampQ15) >> 15;
      s = (s * env) >> 15;
      s_stage[2 * k]     = (g_mask & 1) ? (int16_t)s : 0;
      s_stage[2 * k + 1] = (g_mask & 2) ? (int16_t)s : 0;
      g_phase += g_inc;
      g_inc = (uint32_t)(((uint64_t)g_inc * g_kQ16) >> 16);   // fixed-point sweep
      g_idx++;
    }
    g_frames_left -= n;
    dsp_convert(s_stage, n, false, true, true);
  }
  s_gen_mode = GEN_OFF;
  Serial.println("[GEN] done");
}

// ---------------------------------------------------------------------------
// Self test: 440 Hz LEFT, 660 Hz RIGHT, silence tail - all through the DSP
// (fixed-point LUT generator), so the channel check doubles as an A/B check
// of the current experimental mode. Timing verifies the 2 x freq_hz law.
// ---------------------------------------------------------------------------
static void selftest() {
  const uint32_t rate = s_rate;
  const uint32_t frames = rate * 7 / 10;
  const uint32_t edge = rate * 30 / 1000;
  const uint32_t inc440 = (uint32_t)(440.0 * 1024.0 * 65536.0 / rate);
  const uint32_t inc660 = (uint32_t)(660.0 * 1024.0 * 65536.0 / rate);
  Serial.printf("[TEST] L=440Hz then R=660Hz through DSP @ %lu Hz (OS=%lux o=%u d=%u)\n",
                (unsigned long)rate, (unsigned)s_os, (unsigned)s_ns_order,
                (unsigned)s_dither);
  int64_t tst0 = esp_timer_get_time();
  for (int step = 0; step < 2; step++) {
    uint32_t inc = step == 0 ? inc440 : inc660;
    uint32_t ph = 0;
    for (uint32_t i = 0; i < frames; ) {
      uint32_t n = frames - i < CHUNK_FRAMES ? frames - i : CHUNK_FRAMES;
      for (uint32_t k = 0; k < n; k++) {
        uint32_t idx = i + k;
        uint32_t dEdge = idx < frames - idx ? idx : frames - idx;
        int32_t env = dEdge < edge ? (int32_t)(dEdge * 32767 / edge) : 32767;
        int32_t s = ((int32_t)s_sine[(ph >> 16) & 1023] * 29491) >> 15;  // -1 dBFS
        s = (s * env) >> 15;
        s_stage[2 * k]     = (step == 0) ? (int16_t)s : 0;
        s_stage[2 * k + 1] = (step == 0) ? 0 : (int16_t)s;
        ph += inc;
      }
      dsp_convert(s_stage, n, false, true, true);
      i += n;
    }
  }
  memset(s_stage, 0, CHUNK_FRAMES * 4);
  for (uint32_t i = 0; i < rate * 3 / 10; i += CHUNK_FRAMES) {
    uint32_t n = rate * 3 / 10 - i < CHUNK_FRAMES ? rate * 3 / 10 - i : CHUNK_FRAMES;
    dsp_convert(s_stage, n, false, true, true);
  }
  int64_t dt_ms = (esp_timer_get_time() - tst0) / 1000;
  uint32_t total_frames = frames * 2 + rate * 3 / 10;
  uint64_t total_bytes = (uint64_t)total_frames * 2u * s_os;
  Serial.printf("[TEST] done | %lu frames in %lld ms -> %llu B/s consumed"
                " (expect %lu B/s = 2 x freq_hz)\n",
                (unsigned long)total_frames, (long long)dt_ms,
                (unsigned long long)(total_bytes * 1000 / (dt_ms ? dt_ms : 1)),
                (unsigned long)(s_dac_freq * 2u));
}

// ---------------------------------------------------------------------------
// Benchmark matrix A..G (real measurements; G is DSP-only, marked experimental)
// ---------------------------------------------------------------------------
struct BmkCfg { const char *name; uint8_t R, d, order; };
static const BmkCfg BMK[] = {
  { "A base          ",  1, 0, 0 },
  { "B d+NS1         ",  8, 1, 1 },
  { "C d+NS1         ", 16, 1, 1 },
  { "D d+NS1         ", 32, 1, 1 },
  { "E d+NS2         ", 32, 1, 2 },
  { "F NS2 nodither  ", 32, 0, 2 },
  { "G d+NS2 (exp)   ", 64, 1, 2 },
  { "H d+NS3         ", 32, 1, 3 },
};
static const int BMK_N = sizeof(BMK) / sizeof(BMK[0]);
struct BmkRow {
  double cycByte, cpuPct, errRms, inbBox, inbRC, dcLsb, maxLsb, thd, sinad;
};
static BmkRow brows[8];

static void metrics_reset(uint8_t R, double f_target) {
  m_err2 = m_ib2box = m_ib2rc = m_sum = m_n = 0;
  m_max = 0;
  memset(chL.box, 0, sizeof(chL.box));
  memset(chR.box, 0, sizeof(chR.box));
  chL.boxSum = chR.boxSum = 0;
  chL.boxIdx = chR.boxIdx = 0;
  chL.rcY = chR.rcY = 0;
  chL.e1 = chL.e2 = chL.e3 = chR.e1 = chR.e2 = chR.e3 = 0;
  chL.acc = chR.acc = 0;
  chL.hA = chL.hB = chL.hC = 0;            // Phase 3: fresh FIR state
  chR.hA = chR.hB = chR.hC = 0;
  double sub = (double)R * s_rate;                     // per-channel sub rate
  m_rcAlpha = (int32_t)((1.0 - exp(-2.0 * M_PI * 20000.0 / sub)) * 32768.0);
  // pick the fundamental on a DFT bin of the rectangular window so the
  // harmonics see no leakage: bin = sub/N, f_target on the nearest bin
  double binHz = sub / GOERTZ_WIN;
  uint32_t m = (uint32_t)(f_target / binHz + 0.5);
  if (m < 1) m = 1;
  g_f0 = binHz * m;
  for (int k = 0; k < 4; k++) {
    g_cos[k] = cos(2.0 * M_PI * (k + 2) * g_f0 / sub);
    g_s1[k] = g_s2[k] = 0.0;
  }
  // Phase 3 probes: output fundamental (tone bin) + first image at Fs - f0.
  // The 2x zero-stuff stage's image pair sits at Fs +- f0; Fs is an integer
  // multiple of binHz (8192/R), so the image is automatically bin-centred.
  g_qc = cos(2.0 * M_PI * g_f0 / sub);
  double fimg = (double)s_rate - g_f0;
  if (fimg <= 0.0) fimg = g_f0;
  g_ic = cos(2.0 * M_PI * fimg / sub);
  g_q1 = g_q2 = g_i1 = g_i2 = 0.0;
  g_widx = 0;
}

static void bench_fill_sine(uint32_t n, double &ph, uint32_t fs, double f0) {
  for (uint32_t k = 0; k < n; k++) {
    int16_t v = (int16_t)(sinf((float)ph) * 23197.0f);   // f0 Hz, -6 dBFS
    s_stage[2 * k] = v;
    s_stage[2 * k + 1] = v;
    ph += 2.0 * M_PI * f0 / fs;
    if (ph > 2.0 * M_PI) ph -= 2.0 * M_PI;
  }
}

static void run_benchmark() {
  const uint32_t fs = s_rate;
  const uint32_t per_cfg = fs / 5;   // 200 ms per config
  const uint32_t mhz = getCpuFrequencyMhz();
  uint8_t saved_os = s_os;
  bool saved_d = s_dither;
  uint8_t saved_o = s_ns_order;
  const double fundRms = 23197.0 / sqrt(2.0);   // fundamental RMS, PCM units

  Serial.println();
  Serial.println("=== DAC16 BENCHMARK MATRIX A-G ==========================================");
  Serial.printf("Fs=%lu Hz | 1 kHz sine -6 dBFS | 200 ms/config | CPU %lu MHz\n",
                (unsigned long)fs, (unsigned long)mhz);
  Serial.println("audio pauses; BT keeps streaming into the PCM ring (overruns expected)");

  static uint8_t sil[DMA_BUF_SIZE];
  memset(sil, 128, sizeof(sil));
  for (uint32_t i = 0; i < DMA_DESC_NUM; i++) dac_write(sil, sizeof(sil));

  double ph = 0.0;
  int64_t t0 = esp_timer_get_time();
  for (uint32_t off = 0; off < per_cfg; ) {
    uint32_t n = per_cfg - off < CHUNK_FRAMES ? per_cfg - off : CHUNK_FRAMES;
    bench_fill_sine(n, ph, fs, 1000.0);
    off += n;
  }
  int64_t t_fill = esp_timer_get_time() - t0;

  for (int c = 0; c < BMK_N; c++) {
    const uint8_t R = BMK[c].R;
    s_os = R; s_dither = BMK[c].d; s_ns_order = BMK[c].order;
    ph = 0.0;
    t0 = esp_timer_get_time();
    for (uint32_t off = 0; off < per_cfg; ) {
      uint32_t n = per_cfg - off < CHUNK_FRAMES ? per_cfg - off : CHUNK_FRAMES;
      bench_fill_sine(n, ph, fs, 1000.0);
      dsp_convert(s_stage, n, false, true, false);
      off += n;
    }
    int64_t dt = esp_timer_get_time() - t0 - t_fill;
    if (dt < 1) dt = 1;
    double cyc_frame = (double)dt * mhz / per_cfg;
    brows[c].cycByte = cyc_frame / (2.0 * R);
    brows[c].cpuPct  = cyc_frame * fs / ((double)mhz * 10000.0);
    metrics_reset(R, 1000.0);
    s_metrics_on = true;
    ph = 0.0;
    for (uint32_t off = 0; off < per_cfg; ) {
      uint32_t n = per_cfg - off < CHUNK_FRAMES ? per_cfg - off : CHUNK_FRAMES;
      bench_fill_sine(n, ph, fs, g_f0);
      dsp_convert(s_stage, n, false, true, false);
      off += n;
    }
    s_metrics_on = false;
    brows[c].errRms = sqrt((double)m_err2 / m_n) / 256.0;
    brows[c].inbBox = sqrt((double)m_ib2box / m_n) / 256.0;
    brows[c].inbRC  = sqrt((double)m_ib2rc / m_n) / 256.0;
    brows[c].dcLsb  = ((double)m_sum / m_n) / 256.0;
    brows[c].maxLsb = m_max / 256.0;
    double harm = 0.0;
    for (int k = 0; k < 4; k++) {
      double p = g_s1[k] * g_s1[k] + g_s2[k] * g_s2[k]
               - 2.0 * g_cos[k] * g_s1[k] * g_s2[k];
      harm += p;
    }
    // Goertzel power |X|^2 -> peak amplitude = 2|X|/N (rectangular window,
    // bin-centred -> no leakage); THD = sqrt(sum peak^2) / fundamental peak
    brows[c].thd = 100.0 * sqrt(harm) * (2.0 / (double)GOERTZ_WIN) / 23197.0;
    brows[c].sinad = 20.0 * log10(fundRms / (brows[c].inbRC * 256.0));
  }

  Serial.println("------------------------------------------------------------------------");
  Serial.println("config             R  o  cyc/byte  CPU@RT   errRMS  inbBox  inbRC  "
                 "DC     THD%  SINAD");
  for (int c = 0; c < BMK_N; c++) {
    Serial.printf("%-17s %2u  %u  %8.1f  %6.1f%%  %6.3f  %6.3f  %5.3f  "
                  "%+5.2f  %5.2f  %5.1f dB\n",
                  BMK[c].name, (unsigned)BMK[c].R, (unsigned)BMK[c].order,
                  brows[c].cycByte, brows[c].cpuPct, brows[c].errRms,
                  brows[c].inbBox, brows[c].inbRC, brows[c].dcLsb,
                  brows[c].thd, brows[c].sinad);
  }
  Serial.println("------------------------------------------------------------------------");
  Serial.println("errRMS: TRUE output error (realised-reference, incl. dither) | inbBox:");
  Serial.println("boxcar-R estimate | inbRC: one-pole RC @20kHz estimate (both DIGITAL)");
  Serial.println("SINAD: 20log10(fund/inbRC) - digital estimate, NOT an analog measurement");
  Serial.printf("real-time input byte rate: R=1: %lu, R=8: %lu, R=16: %lu, R=32: %lu, "
                "R=64: %lu B/s\n",
                (unsigned long)(fs * 2), (unsigned long)(fs * 16),
                (unsigned long)(fs * 32), (unsigned long)(fs * 64),
                (unsigned long)(fs * 128));
  for (int c = 0; c < BMK_N; c++) {
    if (brows[c].cpuPct > 100.0) {
      Serial.printf("NOTE: %s needs %.0f%% of one 240 MHz core -> NOT real-time capable\n",
                    BMK[c].name, brows[c].cpuPct);
    }
  }

  uint32_t freq = s_dac_freq;
  uint32_t consumption = freq * 2u;
  Serial.printf("--- DAC DMA throughput @ freq_hz=%lu Hz (consumption %lu B/s) ---\n",
                (unsigned long)freq, (unsigned long)consumption);
  size_t target = consumption;
  if (target > 512u * 1024) target = 512u * 1024;
  t0 = esp_timer_get_time();
  size_t done = 0, guard = 0;
  while (done < target && guard++ < 4096) {
    size_t loaded = 0;
    esp_err_t e2 = dac_continuous_write(s_dac, sil, sizeof(sil), &loaded, 50);
    done += loaded;
    if (e2 != ESP_OK) s_dma_timeouts++;
  }
  int64_t tdt = esp_timer_get_time() - t0;
  double bps = (double)done * 1000000.0 / tdt;
  Serial.printf("wrote %lu KB silence in %lu ms -> %.0f B/s (%.2fx of the 2xfreq law)\n",
                (unsigned long)(done / 1024), (unsigned long)(tdt / 1000), bps,
                bps / consumption);

  s_os = saved_os; s_dither = saved_d; s_ns_order = saved_o;
  Serial.println("=== BENCH END ===");
}

// ---------------------------------------------------------------------------
// Phase 3: flatness + first-image measurement ('fl').
// Runs the CURRENT config with four bin-centred tones (1k/10k/16k/18k) and
// reports per tone: the output Goertzel fundamental (peak, codes), flatness
// vs 1 kHz, and the image level at Fs - f. The 2x zero-stuff stage's image
// pair sits at Fs +- f; pure R x linear leaks it at sinc^2 weight (about
// -10 dBc at 16-18 kHz) while the half-band FIR suppresses it (~-98 dB at
// Fs - f). Run twice for A/B: 'f0' (FIR off) then 'f1' (FIR on).
// ---------------------------------------------------------------------------
static void run_flatness() {
  const uint32_t fs = s_rate;
  const uint8_t R = s_os;
  const uint32_t per_tone = fs / 2;                 // 500 ms per tone
  Serial.println();
  Serial.printf("=== FLATNESS/IMAGE | R=%ux o=%u d=%u | FIR=%s ================\n",
                (unsigned)R, (unsigned)s_ns_order, (unsigned)s_dither,
                (s_fir_on && R >= 4) ? "ON" : "OFF");
  static uint8_t sil[DMA_BUF_SIZE];
  memset(sil, 128, sizeof(sil));
  for (uint32_t i = 0; i < DMA_DESC_NUM; i++) dac_write(sil, sizeof(sil));
  const double tones[4] = { 1000.0, 10000.0, 16000.0, 18000.0 };
  double amp[4] = { 0, 0, 0, 0 }, img[4] = { 0, 0, 0, 0 };
  for (int t = 0; t < 4; t++) {
    metrics_reset(R, tones[t]);
    double ph = 0.0;
    // 125 ms warm-up with metrics OFF: fills FIR history + ramp state with
    // the phase-continuous tone so the probe window starts steady-state.
    for (uint32_t off = 0; off < per_tone / 4; ) {
      uint32_t n = per_tone / 4 - off < CHUNK_FRAMES
                       ? per_tone / 4 - off : CHUNK_FRAMES;
      bench_fill_sine(n, ph, fs, g_f0);
      dsp_convert(s_stage, n, false, true, false);
      off += n;
    }
    g_q1 = g_q2 = g_i1 = g_i2 = 0.0;                // fresh probe window
    g_widx = 0;
    s_metrics_on = true;
    for (uint32_t off = per_tone / 4; off < per_tone; ) {
      uint32_t n = per_tone - off < CHUNK_FRAMES ? per_tone - off : CHUNK_FRAMES;
      bench_fill_sine(n, ph, fs, g_f0);
      dsp_convert(s_stage, n, false, true, false);
      off += n;
    }
    s_metrics_on = false;
    double pq = sqrt(g_q1 * g_q1 + g_q2 * g_q2 - 2.0 * g_qc * g_q1 * g_q2);
    double pw = sqrt(g_i1 * g_i1 + g_i2 * g_i2 - 2.0 * g_ic * g_i1 * g_i2);
    amp[t] = 2.0 * pq / (double)GOERTZ_WIN;
    img[t] = 2.0 * pw / (double)GOERTZ_WIN;
  }
  Serial.println("tone       fund(pk)   flatdB    img@Fs-f   imgdBc");
  for (int t = 0; t < 4; t++) {
    double flat = 20.0 * log10(amp[t] / amp[0]);
    double dbc = (img[t] > 0.0 && amp[t] > 0.0) ? 20.0 * log10(img[t] / amp[t])
                                                : -999.0;
    Serial.printf("%6.0f Hz  %8.1f  %+6.2f  %9.2f  %+7.1f\n",
                  tones[t], amp[t], flat, img[t], dbc);
  }
  Serial.println("img@Fs-f = first image of the 2x zero-stuff stage (Fs+-f pair).");
  Serial.println("Pure R x linear leaks it at sinc^2 (~-10 dBc @ 16-18 kHz); the");
  Serial.println("half-band FIR pushes it to the dither floor. 'f0'/'f1' = A/B.");
}

// ---------------------------------------------------------------------------
// Writer task: always keeps the DMA ring fed (silence when idle)
// ---------------------------------------------------------------------------
static void writer_loop(void *) {
  for (;;) {
    if (s_dac_dirty) {
      s_dac_dirty = false;
      // Pop-free switch: fade the CURRENT output down to silence at the
      // CURRENT DMA rate first, then rebuild the channels (prefill code 128)
      // and let the next real audio fade back in. Writing at the new rate
      // before the rebuild would fight the old DMA pacing.
      memset(s_stage, 0, CHUNK_FRAMES * 4);
      for (int i = 0; i < 18; i++) {              // ~105 ms fade-out
        dsp_convert(s_stage, CHUNK_FRAMES, false, false, true);
      }
      s_os = s_os_req;
      dac_setup();
      continue;
    }
    if (s_probe_req)   { s_probe_req = false;    run_probe(); continue; }
    if (s_cal_req)     { s_cal_req = false;      run_dac_cal(); continue; }
    if (s_selftest_req){ s_selftest_req = false; selftest(); continue; }
    if (s_bench_req)   { s_bench_req = false;    run_benchmark(); continue; }
    if (s_fl_req)      { s_fl_req = false;       run_flatness(); continue; }
    if (s_gen_req)     { s_gen_req = false;      run_generator(); continue; }

    size_t ring_free = xRingbufferGetCurFreeSize(s_rb);
    uint32_t ring_used = RINGBUF_BYTES - (uint32_t)ring_free;
    if (ring_used > s_ring_used_max) s_ring_used_max = ring_used;

    int64_t tc0 = esp_timer_get_time();
    const bool mono = (s_channels == 1);
    const size_t frame_bytes_in = mono ? 2 : 4;
    const size_t need_bytes = CHUNK_FRAMES * frame_bytes_in;
    uint8_t *stage_bytes = (uint8_t *)s_stage;
    size_t have = 0;
    while (have < need_bytes) {
      size_t item_len = 0;
      void *item = xRingbufferReceiveUpTo(s_rb, &item_len,
                                          have ? 0 : pdMS_TO_TICKS(10),
                                          need_bytes - have);
      if (item == nullptr) break;
      memcpy(stage_bytes + have, item, item_len);
      vRingbufferReturnItem(s_rb, item);
      have += item_len;
    }
    if (have < need_bytes) {
      memset(stage_bytes + have, 0, need_bytes - have);
      s_underruns++;
    }
    dsp_convert(s_stage, CHUNK_FRAMES, mono, have == need_bytes, true);
    uint32_t chunk_us = (uint32_t)(esp_timer_get_time() - tc0);
    s_chunk_avg_us = (s_chunk_avg_us * 63 + chunk_us) / 64;
    if (chunk_us > s_chunk_peak_us) s_chunk_peak_us = chunk_us;
    s_chunks++;
  }
}

// ---------------------------------------------------------------------------
// A2DP callbacks (Bluetooth stack task - keep them tiny, no allocation)
// ---------------------------------------------------------------------------
static void on_pcm(const uint8_t *data, uint32_t len) {
  static int64_t s_last_cb_us = 0;
  int64_t now = esp_timer_get_time();
  if (s_last_cb_us) {
    uint32_t iv = (uint32_t)(now - s_last_cb_us);
    if (iv < s_cb_min_us) s_cb_min_us = iv;
    if (iv > s_cb_max_us) s_cb_max_us = iv;
    s_cb_avg_us = (s_cb_avg_us * 15 + iv) / 16;
  }
  s_last_cb_us = now;
  s_bt_packets++;
  s_bt_bytes += len;
  s_channels = a2dp_sink.channels();
  if (xRingbufferSend(s_rb, (void *)data, len, 0) != pdTRUE) {
    s_overruns++;
  }
}

static void on_rate(uint16_t rate) {
  if (rate == 0 || rate == s_rate) return;
  Serial.printf("[A2DP] sample rate changed: %u Hz\n", rate);
  s_rate = rate;
  s_dac_dirty = true;
}

static void on_phone_volume(int volume) {
  s_phone_volume = volume;
  Serial.printf("[A2DP] phone volume: %d%%\n", volume * 100 / 127);
}

static void on_conn_state(esp_a2d_connection_state_t state, void *) {
  Serial.printf("[A2DP] connection: %s\n", a2dp_sink.to_str(state));
}

// ---------------------------------------------------------------------------
// Serial console
// ---------------------------------------------------------------------------
static void reset_stats() {
  s_underruns = s_overruns = s_dma_timeouts = s_chunks = 0;
  s_bt_packets = s_bt_bytes = 0;
  s_cb_min_us = 0xFFFFFFFFu; s_cb_max_us = s_cb_avg_us = 0;
  s_chunk_avg_us = s_chunk_peak_us = 0;
  s_ring_used_max = 0;
  s_heap_min = 0xFFFFFFFFu;
  Serial.println("[STAT] counters reset");
}

static void print_stats() {
  String pv = s_phone_volume < 0 ? String("n/a")
                                 : String(s_phone_volume * 100 / 127) + "%";
  uint32_t br = (unsigned long)s_rate * 2u * s_os;
  uint32_t chunk_period_us = (uint32_t)((uint64_t)CHUNK_FRAMES * 1000000ULL / s_rate);
  uint32_t ring_free = xRingbufferGetCurFreeSize(s_rb);
  uint32_t ring_used = RINGBUF_BYTES - (uint32_t)ring_free;
  Serial.printf("[STAT] Fs=%lu Hz | OS=%lux o=%u dither=%u | freq_hz=%lu Hz | input %lu B/s\n",
                (unsigned long)s_rate, (unsigned)s_os, (unsigned)s_ns_order,
                (unsigned)s_dither, (unsigned long)s_dac_freq, (unsigned long)br);
  Serial.printf("[STAT] underruns=%lu overruns=%lu dma_to=%lu chunks=%lu | uptime=%lus | reset=%s\n",
                (unsigned long)s_underruns, (unsigned long)s_overruns,
                (unsigned long)s_dma_timeouts, (unsigned long)s_chunks,
                (unsigned long)s_runtime_s,
                esp_reset_reason() == ESP_RST_POWERON ? "power" :
                esp_reset_reason() == ESP_RST_SW ? "sw" : "other");
  Serial.printf("[STAT] BT packets=%lu bytes=%lu | cb interval min/avg/max = %lu/%lu/%lu us\n",
                (unsigned long)s_bt_packets, (unsigned long)s_bt_bytes,
                (unsigned long)s_cb_min_us, (unsigned long)s_cb_avg_us,
                (unsigned long)s_cb_max_us);
  Serial.printf("[STAT] chunk wall avg/peak = %lu/%lu us (period %lu us) | ring used now/max = %lu/%lu B\n",
                (unsigned long)s_chunk_avg_us, (unsigned long)s_chunk_peak_us,
                (unsigned long)chunk_period_us, (unsigned long)ring_used,
                (unsigned long)s_ring_used_max);
  const char *hrs = s_hr_q16 >= 65536 ? "OFF" :
                    (s_hr_q16 == 32768 ? "-6dB" : "-3dB");
  Serial.printf("[STAT] vol=%d%% (smoothed) headroom=%s phone=%s | heap now/min = %lu/%lu | %s\n",
                (int)(s_base_gain * 100 / GAIN_ONE), hrs, pv.c_str(),
                (unsigned long)ESP.getFreeHeap(), (unsigned long)s_heap_min,
                a2dp_sink.is_connected() ? "CONNECTED" : "disconnected");
}

static int local_volume_pct() { return (int)(s_base_gain * 100 / GAIN_ONE); }

static void set_local_volume(int pct) {
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  s_base_gain = pct * GAIN_ONE / 100;
  Serial.printf("[VOL] local volume %d%%\n", pct);
}

static void set_os_req(uint8_t r) {
  if (r > 32) {   // R=64: proven impossible by the probe - refuse with evidence
    Serial.println("[OS] R=64 REFUSED: freq_hz 2.8224 MHz exceeds the driver");
    Serial.println("[OS] limit (DEFAULT clk < 2.515 MHz by sclk/mclk>1.99; APLL would");
    Serial.println("[OS] need 180.6 MHz > CLK_LL_APLL_MAX_HZ 125 MHz). Run 'q' to verify.");
    return;
  }
  s_os_req = r;
  s_dac_dirty = true;
  Serial.printf("[OS] oversampling -> %lux (freq_hz = %lu Hz, input %lu B/s)\n",
                (unsigned)r, (unsigned long)((unsigned long)s_rate * r),
                (unsigned long)((unsigned long)s_rate * 2u * r));
}

static void print_help() {
  Serial.println("=== ESP32-DAC16 commands ================================================");
  Serial.println(" r1|r4|r8|r16|r32  oversampling (freq_hz = Fs x R; R=64 impossible)");
  Serial.println(" n0|n1|n2|n3       noise shaping off / 1st / 2nd (default) / 3rd-FIR opt-in");
  Serial.println(" d0|d1             TPDF dither off/on");
  Serial.println(" t   selftest (440L/660R through DSP)   w   sweep 100Hz-15kHz");
  Serial.println(" l1..l4  1kHz @ -6/-40/-60/-72 dBFS   l0  1kHz @ 0 dBFS burst");
  Serial.println(" b   benchmark matrix A-H   hr  cycle headroom -3/-6/OFF dB");
  Serial.println(" c<code> / cs<ms> / cx   DC probe: hold code / sweep 0-255 / abort");
  Serial.println(" lutideal | lutd<q> <pcm16> | lutdump   realized-output LUT control");
  Serial.println(" f0/f1  2x half-band FIR off/on (default on)  fl  flatness+image");
  Serial.println(" q   driver frequency probe (R=64 evidence)   s   stats");
  Serial.println(" + / - / m  volume   x  stop tone/sweep   resetstats  h  help");
}

static char s_line[24];
static size_t s_line_len = 0;

static void handle_command(char *cmd) {
  if (!strcmp(cmd, "h")) print_help();
  else if (!strcmp(cmd, "s") || !strcmp(cmd, "stats")) print_stats();
  else if (!strcmp(cmd, "resetstats")) reset_stats();
  else if (!strcmp(cmd, "t") || !strcmp(cmd, "selftest")) s_selftest_req = true;
  else if (!strcmp(cmd, "b")) s_bench_req = true;
  else if (!strcmp(cmd, "q")) s_probe_req = true;
  else if (!strcmp(cmd, "w") || !strcmp(cmd, "sweep")) {
    gen_start(GEN_SWEEP, 100, 15000, -6.0, 6.0f, 3);
    Serial.println("[GEN] log sweep 100 Hz -> 15 kHz, 6 s, both channels");
  } else if (!strcmp(cmd, "l1")) { gen_start(GEN_TONE, 1000, 1000, -6.0, 4.0f, 3);
    Serial.println("[GEN] 1 kHz @ -6 dBFS, 4 s");
  } else if (!strcmp(cmd, "l2")) { gen_start(GEN_TONE, 1000, 1000, -40.0, 4.0f, 3);
    Serial.println("[GEN] 1 kHz @ -40 dBFS, 4 s");
  } else if (!strcmp(cmd, "l3")) { gen_start(GEN_TONE, 1000, 1000, -60.0, 4.0f, 3);
    Serial.println("[GEN] 1 kHz @ -60 dBFS, 4 s");
  } else if (!strcmp(cmd, "l4")) { gen_start(GEN_TONE, 1000, 1000, -72.0, 4.0f, 3);
    Serial.println("[GEN] 1 kHz @ -72 dBFS, 4 s");
  } else if (!strcmp(cmd, "l0")) { gen_start(GEN_TONE, 1000, 1000, 0.0, 4.0f, 3);
    Serial.println("[GEN] 1 kHz @ 0 dBFS FULL-SCALE burst (limiter stress)");
  } else if (!strcmp(cmd, "hr")) {
    s_hr_q16 = (s_hr_q16 >= 65536) ? 46341
             : (s_hr_q16 == 46341) ? 32768 : 65536;
    if (s_hr_q16 >= 65536)
      Serial.println("[LIM] headroom OFF - limiter bypassed (hard clip at 0 dBFS)");
    else
      Serial.printf("[LIM] headroom ceiling %ld dBFS peak, soft-knee above ~%ld dBFS peak\n",
                    (long)(20.0 * log10((double)s_hr_q16 / 65536.0)),
                    (long)(20.0 * log10(0.75 * (double)s_hr_q16 / 65536.0)));
  } else if (!strcmp(cmd, "x")) { g_frames_left = 0; Serial.println("[GEN] stopped"); }
  else if (!strcmp(cmd, "f0")) {
    s_fir_on = false; dsp_reset_states();
    Serial.println("[FIR] 2x half-band OFF - pure R x linear (Phase 2 path)");
  } else if (!strcmp(cmd, "f1")) {
    s_fir_on = true; dsp_reset_states();
    Serial.println("[FIR] 2x half-band ON (11-tap Kaiser b3.0, default)");
  } else if (!strcmp(cmd, "fl")) {
    s_fl_req = true;   // flatness + first-image sweep, current config
  } else if (!strcmp(cmd, "r1"))  set_os_req(1);
  else if (!strcmp(cmd, "r4"))  set_os_req(4);
  else if (!strcmp(cmd, "r8"))  set_os_req(8);
  else if (!strcmp(cmd, "r16")) set_os_req(16);
  else if (!strcmp(cmd, "r32")) set_os_req(32);
  else if (!strcmp(cmd, "r64")) set_os_req(64);   // refused with evidence
  else if (!strcmp(cmd, "n0")) { s_ns_order = 0; Serial.println("[DSP] noise shaping OFF"); }
  else if (!strcmp(cmd, "n1")) { s_ns_order = 1; Serial.println("[DSP] noise shaping 1st-order"); }
  else if (!strcmp(cmd, "n2")) { s_ns_order = 2; Serial.println("[DSP] noise shaping 2nd-order (default)"); }
  else if (!strcmp(cmd, "n3")) { s_ns_order = 3; Serial.println("[DSP] noise shaping 3rd-order FIR (opt-in, OBG 8)"); }
  else if (!strcmp(cmd, "lutideal")) {
    s_dac_lut = s_dac_lut_ideal;
    Serial.println("[LUT] identity table active (ideal (q<<8)-32768 feedback)");
  }
  else if (!strcmp(cmd, "lutdump")) {
    Serial.printf("[LUT] active=%s\n",
                  s_dac_lut == s_dac_lut_ideal ? "ideal" : "custom");
    for (int r = 0; r < 16; r++) {
      Serial.printf("[LUT] q=%3d..%3d:", r * 16, r * 16 + 15);
      for (int c = 0; c < 16; c++)
        Serial.printf(" %6d", (int)s_dac_lut[r * 16 + c]);
      Serial.println();
    }
  }
  else if (!strncmp(cmd, "lutd", 4)) {
    int q = -1, val = 0;
    if (sscanf(cmd + 4, " %d %d", &q, &val) == 2 && q >= 0 && q < 256 &&
        val >= -32768 && val < 32768) {
      const int32_t identity = (q << 8) - 32768;
      if (val > identity + LUT_MAX_DELTA || val < identity - LUT_MAX_DELTA) {
        Serial.printf("[LUT] REFUSED q=%d: |delta|=%d > %d (3 LSB guard)\n",
                      q, (int)abs(val - identity), (int)LUT_MAX_DELTA);
      } else {
        s_dac_lut_custom[q] = (int16_t)val;
        s_dac_lut = s_dac_lut_custom;
        Serial.printf("[LUT] custom[%d]=%d (delta %+.d PCM = %+.3f LSB) - active\n",
                      q, val, val - identity, (val - identity) / 256.0);
      }
    } else {
      Serial.println("[LUT] usage: lutd<code> <pcm16>  e.g. lutd137 2400 "
                     "(value int16, |delta|<=768 of identity)");
    }
  }
  else if (!strcmp(cmd, "cx")) {
    s_cal_abort = true;
    Serial.println("[CAL] abort requested");
  }
  else if (cmd[0] == 'c' && cmd[1] == 's') {
    int d = atoi(cmd + 2);
    if (d <= 0) d = 20;
    if (d > 1000) d = 1000;
    s_cal_dwell = d;
    s_cal_mode = 2;
    s_cal_req = true;
  }
  else if (cmd[0] == 'c' && cmd[1] >= '0' && cmd[1] <= '9') {
    int c = atoi(cmd + 1);
    if (c >= 0 && c < 256) {
      s_cal_code = c;
      s_cal_mode = 1;
      s_cal_req = true;
    } else {
      Serial.println("[CAL] usage: c<code 0..255> | cs<dwell_ms> | cx");
    }
  }
  else if (!strcmp(cmd, "d0")) { s_dither = false; Serial.println("[DSP] dither OFF"); }
  else if (!strcmp(cmd, "d1")) { s_dither = true;  Serial.println("[DSP] dither ON"); }
  else if (!strcmp(cmd, "+")) set_local_volume(local_volume_pct() + 5);
  else if (!strcmp(cmd, "-")) set_local_volume(local_volume_pct() - 5);
  else if (!strcmp(cmd, "m")) set_local_volume(s_base_gain ? 0 : DEFAULT_VOLUME_PCT);
  else Serial.println("[CMD] unknown - send 'h' for help");
}

// ---------------------------------------------------------------------------
// Setup / loop
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  for (int i = 0; i < 1024; i++) {            // boot-time float init only
    s_sine[i] = (int16_t)(32767.0 * sinf(2.0f * (float)M_PI * i / 1024.0f));
  }
  for (int q = 0; q < 256; q++) {             // Phase 5: identity LUT
    s_dac_lut_ideal[q] = (int16_t)((q << 8) - 32768);
  }

  Serial.println();
  Serial.printf("=== ESP32-DAC16-PRO === reset reason: %d (%s) ===\n",
                (int)esp_reset_reason(),
                esp_reset_reason() == ESP_RST_POWERON ? "power-on" :
                esp_reset_reason() == ESP_RST_SW ? "software" :
                esp_reset_reason() == ESP_RST_TASK_WDT || esp_reset_reason() == ESP_RST_INT_WDT ||
                esp_reset_reason() == ESP_RST_WDT ? "WATCHDOG" : "other");
  Serial.println("A2DP sink -> internal 8-bit DAC (GPIO25 L / GPIO26 R)");
  Serial.println("fixed-point DSP: oversample + TPDF dither + 1st/2nd-order NS");
  Serial.println("send 'h' for commands");

  s_rb = xRingbufferCreate(RINGBUF_BYTES, RINGBUF_TYPE_BYTEBUF);
  if (s_rb == nullptr) { Serial.println("[ERR] ring buffer alloc failed"); }
  dac_setup();  // before the writer task starts (R=16 default, dither, NS-1)
  xTaskCreatePinnedToCore(writer_loop, "dspWriter", WRITER_STACK, nullptr,
                          WRITER_PRIO, &s_writer_task, 1);

  btStarted();
  a2dp_sink.set_stream_reader(on_pcm, false);        // PCM callback, no lib I2S
  a2dp_sink.set_sample_rate_callback(on_rate);
  a2dp_sink.set_avrc_rn_volumechange(on_phone_volume);
  a2dp_sink.set_on_connection_state_changed(on_conn_state);
  a2dp_sink.set_auto_reconnect(true);
  a2dp_sink.start(DEVICE_NAME);
  Serial.printf("[BT] device \"%s\" ready to pair\n", DEVICE_NAME);
}

void loop() {
  s_runtime_s = millis() / 1000;
  uint32_t heap = ESP.getFreeHeap();
  if (heap < s_heap_min) s_heap_min = heap;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (s_line_len) { s_line[s_line_len] = 0; handle_command(s_line); s_line_len = 0; }
    } else if (s_line_len < sizeof(s_line) - 1) {
      s_line[s_line_len++] = ch;
    }
  }
  vTaskDelay(pdMS_TO_TICKS(10));
}
