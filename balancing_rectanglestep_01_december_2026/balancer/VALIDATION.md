# Validation — December 2, 2026

## Firmware builds

Final source compiled and linked successfully with PlatformIO for both targets:

| Target | Result | Flash | Static RAM |
| --- | --- | --- | --- |
| balance | PASS | 363,725 / 1,310,720 bytes | 24,392 / 327,680 bytes |
| calibration | PASS | 357,241 / 1,310,720 bytes | 24,284 / 327,680 bytes |

Command: `platformio run -e calibration -e balance -j 2`.
Platform espressif32 6.12.0; Arduino-ESP32 2.0.17;
SparkFun BMI270 Arduino Library 1.0.3; board esp32dev; default partitions.
First-time dependency installation stalled and was retried successfully.

An additional temporary Arduino CLI harness compiled the balancing source against
installed Arduino-ESP32 3.3.12. That compatibility check preceded the final small
arming-guard changes; the table above is the authoritative final-source build.

## Controller model checks

PASS: native C++ executable using the actual `include/model.h`, compiled with
Zig 0.13.0 (`-std=c++11 -fno-exceptions -fno-rtti -nostdlib++`). Covers valid and
invalid calibration, bias removal, pitch/rate signs, wheel conversions, gain/limit
bounds, calibration-mode/missing-calibration/unhealthy/stale-host/stale-sensor/
pending-calibration/tilt/NaN arm rejection, saturation, anti-windup, reset, and
acceleration-limited reversal. Native test executable ran successfully.

## Dashboard and protocol checks

PASS: all 10 Python unittest cases. Covers calibration round-trip, checksum
corruption, incompatible/invalid calibration, finite/range settings validation,
bounded command framing, arm prerequisites, pending-action bounds, stop overriding
pending arm, disconnect discarding arm, and frozen UI sending stop via fake serial.

PASS: Tk dashboard creation/update/destruction smoke check using a withdrawn
window, with no serial connection opened. Python 3.12, Tk, pyserial 3.5.
The dashboard has not been visually reviewed in a live connected session.

## Hardware checks not performed

No firmware was uploaded; no serial connection was opened by the dashboard;
no motor was armed or commanded. Existing independent test source files were
left intact. No fabricated calibration record was created.

Still required: real chip/wiring validation; stationary calibration and NVS
survival across upload/power cycles; exported-file restore; axes and corrective
polarity; current limits, motor torque/step angle, wheels/grip; scope verification
of pulse timing/jitter; measured control deadlines; USB/IMU fault injection and
watchdog/disarm behavior on-device; supported gain/limit tuning and actual balance.
Native/software tests do not establish any of these physical properties.

## Motor-output diagnostic revision
Added balance-diag-1 telemetry: ENABLE input levels, requested STEP Hz, and software-generated STEP rising-edge counts. These counters do not prove electrical pulses or motor motion. Dashboard displays armed=UNKNOWN when telemetry is stale. All 10 host tests pass. No hardware upload performed; the cause of the reported free wheels is not yet established.

