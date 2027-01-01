# Phase F — Power and thermal findings (honest scope)

## What the chip can and cannot report

- **Internal temperature sensor: NOT available on ESP32-D0WD.** The IDF
  temperature-sensor driver (`driver/temperature_sensor.h`) exists in the
  tree but `SOC_TEMP_SENSOR_SUPPORTED` is not defined for the classic ESP32
  target (checked in soc_caps.h of arduino-esp32 3.3.10). Thermal measurement
  therefore requires external instrumentation; no firmware temperature number
  is reported and none is claimed.
- **Supply voltage**: the 3.3 V rail exceeds the ADC's measurable range
  (attenuated ADC tops out ≈ 3.1 V), so a firmware read is not trustworthy —
  measure with a multimeter at the 3V3 pin (procedure below).
- **Current**: no USB power meter was available; not measured. Procedure
  below.
- **CPU frequency**: fixed 240 MHz (`getCpuFrequencyMhz()` printed by the
  benchmark); thermal throttling would show as a lower number — none
  observed.

## What WAS measured (firmware-side, during the stress runs)

- Uptime, reset reason (watchdog-reset detector), free-heap watermark
  (leak indicator), chunk wall-time avg/peak, ring occupancy — see
  `../benchmark/stress30_result.txt`. No reset, no watchdog, no heap
  regression over the 30-minute R=32 run.

## External measurement procedure (when instruments are available)

1. **Thermal stability**: thermocouple (K-type) or IR thermometer on the
   metal shield of the ESP32 module, logged every 60 s for ≥ 60 min while
   streaming R=32 audio. Acceptance: temperature plateau with < 5 °C drift
   over the last 30 min; no reset in the firmware log.
2. **Supply voltage**: multimeter at the 3V3 pin under (a) idle, (b) BT
   streaming R=32. Acceptance: 3.3 V ± 3%; brownout resets appear in the
   firmware reset-reason banner.
3. **Current consumption**: USB power meter (or 0.1 Ω shunt + scope) in
   series with the 5 V supply: idle vs BT streaming R=32. Expected order of
   magnitude for an ESP32 with BT active: ~80–150 mA at 5 V — record the
   actual value.
4. **Rail noise during BT bursts**: scope AC-coupled at 3V3 (10 ms/div):
   note peak-to-peak droop; if > 200 mV, the Phase C RC/LDO filter for the
   op-amp supply becomes mandatory rather than recommended.
