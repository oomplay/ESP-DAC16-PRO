# Phase C — Analog output analysis and reconstruction-filter design

STATUS: **analysis and calculation only — no hardware change has been made or
tested in this project** (no op-amp/protoboard available during this session).
Every value below is calculated from the component model; build + verify
before trusting the circuit.

## 1. Current output circuit (measured wiring, unchanged)

```
GPIO25 (DAC L) ──[10 µF]──► AUX tip      GPIO26 (DAC R) ──[10 µF]──► AUX ring
GND ──► sleeve
```

- **DC operating point**: the DAC idles at mid-scale 1.65 V; the 10 µF
  coupling cap blocks it. With the typical AUX input load of 10 kΩ the
  high-pass corner is fc = 1/(2π·10k·10µ) ≈ **1.6 Hz** (0.34 Hz at 47 kΩ) —
  no bass loss; power-on settling ≈ 2.2·R·C ≈ 0.22 s (plug-in pop only).
- **Reconstruction (zero-order hold)**: the DAC output is a ZOH at the
  per-channel rate R·Fs. Amplitude droop at 20 kHz = sinc(20k/(R·44.1k)):
  R=32 → **−0.003 dB** (negligible); R=1 → **−3.2 dB** (R=1 is audibly dull —
  another reason not to use it). First image at R=32 sits at 1.4112 MHz ±
  audio — far above audio.
- **Out-of-band shaped noise**: NS1/NS2 push quantisation noise up to the
  705.6 kHz Nyquist (R=32). It is inaudible but can intermodulate in a
  downstream amplifier. A gentle 2nd-order low-pass removes it.
- **Unverified quantities (to measure before final build)**: DAC pad output
  impedance (measure: drive the pad into known loads, watch the divider), the
  AUX input impedance (measure or read the amp spec), and the 3V3 rail noise
  during BT bursts (scope).
- **DAC output impedance**: the internal output buffer drives the pad;
  its exact impedance is not in the public datasheet and was NOT measured —
  the buffered filter below is insensitive to it (high-impedance input);
  the passive variant is NOT (see 3).

## 2. Recommended: buffered 2nd-order Butterworth Sallen-Key, fc ≈ 39.4 kHz

Computed (Butterworth Q = 0.7071, equal-R unity-gain topology, C1 = 2Q·C2):

```
                 ┌──── R2 ────┐
DAC coupling ──R1──┤──► op-amp (+) ──► out ──[10 µF]──► AUX
(10 µF, existing)  │      (TLV9062, gain=1)   │
                   C1                        │
                   │◄────────────────────────┘
                   C2
                   │
                  Vref (= 3V3 · 10k/10k divider, 10 µF decoupled)
```

| Part | Value | Calculation |
|---|---|---|
| R1 = R2 | **3.3 kΩ** (E12) | R = 1/(2π·fc·√(C1·C2)); with C1=1.5n, C2=1n → fc = 39.4 kHz |
| C1 (feedback) | **1.5 nF** C0G/NP0 | C1 = 2Q·C2 = 1.414 nF → nearest std |
| C2 (to Vref) | **1.0 nF** C0G/NP0 | chosen |
| Op-amp | TLV9062 / MCP6022 (dual, RRIO, 3.3 V single supply) | GBW ≥ 10 MHz ≫ 50·fc; noise ~10 nV/√Hz |
| Vref divider | 10 kΩ + 10 kΩ + 10 µF | mid-rail bias for single supply |
| Output coupling | 10 µF film/electrolytic | blocks the 1.65 V Vref DC |
| Op-amp supply | 3.3 V via 10 Ω + 220 µF from the ESP32 rail (or a separate low-noise LDO) | isolates WiFi/BT rail bursts; PSRR of the TLV9062 ~80 dB covers the residue |

Response: −0.28 dB at 20 kHz (Butterworth 1/√(1+(20/39.4)⁴)); −62 dB at the
1.4112 MHz image; added noise of the filter itself ≈ −113 dBV over 20 kHz —
negligible against the 8-bit DAC. Build one half per channel (dual op-amp),
star-ground at the ESP32 GND pin, keep the filter away from the antenna.

## 3. Passive alternative (no op-amp) — compromised, listed for completeness

Two cascaded RC stages: 1.0 kΩ + 4.7 nF (fc ≈ 33.9 kHz), second stage loaded
by the AUX input (assumed 10 kΩ → fc ≈ 37.2 kHz). Response at 20 kHz ≈
**−1.0 dB**, image attenuation weaker than the active filter, and — decisive —
the DAC pad output impedance is unmeasured, so the first corner shifts with
the real source impedance. Use only with a buffer in front; otherwise the
active design above is the safe choice.

## 4. Grounding / noise checklist (for the build)

- Single-point analog ground at the ESP32 GND pin; separate return for the
  filter/output from the USB/BT return current.
- 100 µF + 100 nF directly at the ESP32 3V3 pin; the filter supply uses the
  10 Ω/220 µF RC (or LDO).
- Keep GPIO25/26 leads short and away from the WiFi antenna; twisted pair to
  the AUX plug; shield to ground at the ESP32 end only if the AUX cable
  hums.
- DC offset check after build: idle output should be 0 V ± the op-amp offset
  (TLV9062 ~±0.3 mV typ).

## 5. Verification plan once built (feeds Phase D)

Idle noise floor → SNR → THD → THD+N → SINAD → ENOB → FR (sweep `w`) →
crosstalk, using the procedure in `../measurements/analog_procedure.md`,
before/after the filter to quantify the actual benefit.
