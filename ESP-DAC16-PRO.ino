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
static const int32_t  ERR_CLAMP     = 512;        // +-2 LSB shaper state limit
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

// experimental DSP config (loop task <-> writer task)
static volatile uint8_t  s_os        = 16;   // active oversampling ratio
static volatile uint8_t  s_os_req    = 16;
static volatile bool     s_dither    = true;
static volatile uint8_t  s_ns_order  = 1;    // 0=off, 1=first, 2=second
static volatile bool     s_dac_dirty = false;
static volatile bool     s_probe_done = false;

// writer-task requests
static volatile bool s_selftest_req = false;
static volatile bool s_bench_req    = false;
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
typedef struct {
  int32_t prev;          // previous input frame value (after gain)
  int32_t e1, e2;        // noise shaper error history (clamped)
  int32_t box[64];       // in-band boxcar window (max R = 64)
  int32_t boxSum;
  uint32_t boxIdx;
  int32_t rcY;           // RC @20kHz filter state (metrics only)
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

static void dsp_reset_states() {
  s_pair_rng = 0x9E3779B9u;
  memset(&chL, 0, sizeof(chL));
  memset(&chR, 0, sizeof(chR));
  s_outPos = 0;
  s_fade = 0;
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
  for (uint32_t i = 0; i < DMA_DESC_NUM; i++) {
    dac_continuous_write(s_dac, silence, sizeof(silence), nullptr, 100);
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
// Fixed-point DSP core
// ---------------------------------------------------------------------------
static inline uint32_t dsp_rng(uint32_t &s) {
  s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s;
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

// One sub-sample of one channel. ORDER: 0 none / 1 first / 2 second.
// MET: compile-time switch so the CPU benchmark path stays metric-free.
template <uint8_t ORDER, bool MET>
static inline __attribute__((always_inline)) uint8_t dsp_sub(
    chan_t &ch, int32_t v, uint8_t R, uint8_t kR, uint32_t wD, bool isL) {
  int32_t d = 0;
  if (wD) {                                        // wD==0 -> dither off
    uint32_t b = isL ? (wD & 0xFFFFu) : (wD >> 16);
    d = (int32_t)(b & 0xFF) - (int32_t)((b >> 8) & 0xFF);   // TPDF ~ +-1 LSB
  }
  int32_t u = (ORDER == 0) ? (v + d)
              : (ORDER == 1 ? (v + d + ch.e1) : (v + d + 2 * ch.e1 - ch.e2));
  int32_t q = (u + 32896) >> 8;                    // round((u+32768)/256)
  if (q < 0) q = 0; else if (q > 255) q = 255;     // hard clip, no wrap
  if (ORDER) {
    int32_t e = u - ((q << 8) - 32768);
    if (e > ERR_CLAMP) e = ERR_CLAMP;              // leaky clamp: stability,
    else if (e < -ERR_CLAMP) e = -ERR_CLAMP;       // no DC runaway at rails
    ch.e2 = ch.e1; ch.e1 = e;
  }
  if (MET) {
    int32_t eo = ((q << 8) - 32768) - v;           // TRUE output error
    if (isL) {                                     // L only: L==R in benchmarks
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

// One input frame -> 2R DAC bytes. Bresenham interpolation (no division in
// the inner loop); i=0 emits the exact previous sample, the current value
// arrives as i=0 of the next frame (piecewise-linear, continuous).
// R is always a power of two -> /R and %R are shift and mask (kR = log2 R);
// plain C division would compile to a ~60-cycle __divsi3 call per frame.
template <uint8_t ORDER, bool MET>
static inline __attribute__((always_inline)) void dsp_frame_t(
    int32_t Lin, int32_t Rin, uint8_t R, uint8_t kR) {
  const bool dith = s_dither;   // hoisted: one volatile read per frame
  int32_t dl = Lin - chL.prev, ql = dl >> kR, rl = dl & ((1 << kR) - 1);
  int32_t dr = Rin - chR.prev, qr = dr >> kR, rr = dr & ((1 << kR) - 1);
  int32_t vl = chL.prev, remL = 0;
  int32_t vr = chR.prev, remR = 0;
  if (s_outPos + 2u * R > OUT_BUF) {               // streaming flush
    if (s_write_en) dac_write(s_out, s_outPos);    // DMA-paced in real time;
    s_outPos = 0;                                  // discarded in CPU bench
  }
  uint8_t *op = s_out + s_outPos;
  uint32_t wD = dith ? dsp_rng(s_pair_rng) : 0u;   // fresh TPDF pair draw
  *op++ = dsp_sub<ORDER, MET>(chL, vl, R, kR, wD, true);
  *op++ = dsp_sub<ORDER, MET>(chR, vr, R, kR, wD, false);
  for (uint8_t i = 1; i < R; i++) {
    vl += ql; remL += rl;
    if (rl >= 0) { if (remL >= R) { remL -= R; vl++; } }
    else         { if (remL <= -R) { remL += R; vl--; } }
    vr += qr; remR += rr;
    if (rr >= 0) { if (remR >= R) { remR -= R; vr++; } }
    else         { if (remR <= -R) { remR += R; vr--; } }
    wD = dith ? dsp_rng(s_pair_rng) : 0u;          // per sub-sample pair
    *op++ = dsp_sub<ORDER, MET>(chL, vl, R, kR, wD, true);
    *op++ = dsp_sub<ORDER, MET>(chR, vr, R, kR, wD, false);
  }
  chL.prev = Lin; chR.prev = Rin;
  s_outPos = (uint32_t)(op - s_out);
}

// PCM chunk -> Q16 gain + anti-pop fade -> oversample/dither/shape -> DMA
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
  int32_t gain = (int32_t)(((int64_t)s_base_gain * s_fade) >> 16);
  const uint8_t R = s_os;
  const uint8_t kR = (R == 64) ? 6 : (R == 32) ? 5 : (R == 16) ? 4
                     : (R == 8) ? 3 : (R == 4) ? 2 : 0;
  s_write_en = write_to_dac;
  const uint8_t ord = s_ns_order;
  const bool met = s_metrics_on;
  for (uint32_t i = 0; i < frames; i++) {
    int32_t l, r;
    if (mono_input) {
      l = r = ((int32_t)pcm[i] * gain) >> 16;
    } else {
      l = ((int32_t)pcm[2 * i] * gain) >> 16;
      r = ((int32_t)pcm[2 * i + 1] * gain) >> 16;
    }
    if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
    if (r > 32767) r = 32767; else if (r < -32768) r = -32768;
    if (!met) {
      if (ord == 0)      dsp_frame_t<0, false>(l, r, R, kR);
      else if (ord == 1) dsp_frame_t<1, false>(l, r, R, kR);
      else               dsp_frame_t<2, false>(l, r, R, kR);
    } else {
      if (ord == 0)      dsp_frame_t<0, true>(l, r, R, kR);
      else if (ord == 1) dsp_frame_t<1, true>(l, r, R, kR);
      else               dsp_frame_t<2, true>(l, r, R, kR);
    }
  }
  if (write_to_dac && s_outPos) {
    dac_write(s_out, s_outPos);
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
};
static const int BMK_N = sizeof(BMK) / sizeof(BMK[0]);
struct BmkRow {
  double cycByte, cpuPct, errRms, inbBox, inbRC, dcLsb, maxLsb, thd, sinad;
};
static BmkRow brows[7];

static void metrics_reset(uint8_t R) {
  m_err2 = m_ib2box = m_ib2rc = m_sum = m_n = 0;
  m_max = 0;
  memset(chL.box, 0, sizeof(chL.box));
  memset(chR.box, 0, sizeof(chR.box));
  chL.boxSum = chR.boxSum = 0;
  chL.boxIdx = chR.boxIdx = 0;
  chL.rcY = chR.rcY = 0;
  chL.e1 = chL.e2 = chR.e1 = chR.e2 = 0;
  chL.prev = chR.prev = 0;
  double sub = (double)R * s_rate;                     // per-channel sub rate
  m_rcAlpha = (int32_t)((1.0 - exp(-2.0 * M_PI * 20000.0 / sub)) * 32768.0);
  // pick the fundamental on a DFT bin of the rectangular window so the
  // harmonics see no leakage: bin = sub/N, f0 ~ 1 kHz on the nearest bin
  double binHz = sub / GOERTZ_WIN;
  uint32_t m = (uint32_t)(1000.0 / binHz + 0.5);
  if (m < 1) m = 1;
  g_f0 = binHz * m;
  for (int k = 0; k < 4; k++) {
    g_cos[k] = cos(2.0 * M_PI * (k + 2) * g_f0 / sub);
    g_s1[k] = g_s2[k] = 0.0;
  }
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
    metrics_reset(R);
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
    if (s_selftest_req){ s_selftest_req = false; selftest(); continue; }
    if (s_bench_req)   { s_bench_req = false;    run_benchmark(); continue; }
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
  Serial.printf("[STAT] vol=%d%% phone=%s | heap now/min = %lu/%lu | %s\n",
                (int)(s_base_gain * 100 / GAIN_ONE), pv.c_str(),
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
  Serial.println(" n0|n1|n2          noise shaping off / 1st-order / 2nd-order");
  Serial.println(" d0|d1             TPDF dither off/on");
  Serial.println(" t   selftest (440L/660R through DSP)   w   sweep 100Hz-15kHz");
  Serial.println(" l1..l4  1kHz @ -6/-40/-60/-72 dBFS   b   benchmark matrix A-G");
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
  } else if (!strcmp(cmd, "x")) { g_frames_left = 0; Serial.println("[GEN] stopped"); }
  else if (!strcmp(cmd, "r1"))  set_os_req(1);
  else if (!strcmp(cmd, "r4"))  set_os_req(4);
  else if (!strcmp(cmd, "r8"))  set_os_req(8);
  else if (!strcmp(cmd, "r16")) set_os_req(16);
  else if (!strcmp(cmd, "r32")) set_os_req(32);
  else if (!strcmp(cmd, "r64")) set_os_req(64);   // refused with evidence
  else if (!strcmp(cmd, "n0")) { s_ns_order = 0; Serial.println("[DSP] noise shaping OFF"); }
  else if (!strcmp(cmd, "n1")) { s_ns_order = 1; Serial.println("[DSP] noise shaping 1st-order"); }
  else if (!strcmp(cmd, "n2")) { s_ns_order = 2; Serial.println("[DSP] noise shaping 2nd-order"); }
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
