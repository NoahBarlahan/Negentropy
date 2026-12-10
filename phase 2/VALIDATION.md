# Phase 2 validation

## Arrow controls and servo ramp speed - December 10, 2026 (current)

Build phase2-keys-pd-1 adds Up/Down mirrored height keys, reverse-height checkbox,
Right/Left signed distance increments gated on armed balance, and a 10-500 us/s
RAM servo-speed control. Height/travel may be combined; balancing gains are not
changed. Entry fields retain native arrow editing. Travel repeat presses are
suppressed until release. Tk fake-telemetry checks pass for mappings, reversal,
repeat suppression, disarmed height/armed-only travel and servo-speed submission.
All 24 dashboard/protocol tests, firmware checks and 144 bidirectional ideal
travel trials pass. Both firmware builds pass (379,901 / 371,669 B flash).
No real serial connection, upload or physical motion performed.

## Forward move and braking - December 9, 2026 (previous build)

Build phase2-travel-pd-1 adds a default 5 cm editable 1-50 cm forward button,
using confirmed 2.75-inch wheels, signed issued STEP counts, a slow quintic
reference and temporary travel feedback through the live pitch controller.
Reference speed/acceleration are limited to 0.03 SI units or a smaller fraction
of configured limits. Braking begins before the reference endpoint. Near-goal
settling returns to balance-only mode; timeout/STOP/fault cancels travel.

All 72 ideal travel trials pass: 1/5/20/50 cm goals, three COM heights, 0/10 ms
delay and -0.005/0/+0.005 m/s initial command velocity. Tests use Kp=25 and verify
reference speed/acceleration bounds, braking before destination, estimated
completion/rest, pitch stability, timeout and release of travel feedback. They
assume ideal motor response and do not validate physical stopping accuracy.
Firmware harness passes armed-only admission, invalid distance/repeated-command
rejection, height exclusion, signed pulse distance conversion, balance/motion
summation, STOP cancellation and serial bandwidth. All 23 dashboard/protocol
tests pass. Tk fake-telemetry checks pass for editable distance, single-click
admission, duplicate prevention, braking display, height exclusion and STOP.
Both balance/calibration firmware builds passed (379,485 / 371,289 B flash).
No hardware upload, serial connection or physical movement performed.

## Mirrored dashboard height test - December 9, 2026 (previous build)

Build phase2-height-pd-1 adds a 1250-1750 us left-pulse slider, with right=3000-left,
center 1500, and fixed Kp/Kd/pitch target. Firmware moves at 100 us/s in nonblocking
20 ms PWM updates. Height commands work while armed, are gated on fresh healthy
IMU/heartbeat/PWM, and are rejected during wheel tests and calibration. STOP/fault
and freshness loss cancel movement while retaining the last commanded pose.
Height is not persisted or automatically applied on dashboard connection.

Native firmware tests pass for bounds/trailing-data rejection, armed movement,
mirrored outputs throughout a ramp, timing without blocking waits, unchanged
settings/target, endpoint behavior, STOP/heartbeat/stale-data cancellation and
calibration/test/health rejection. Full telemetry still fits 5 Hz at 115200 baud.
All 21 dashboard/protocol tests pass, including pulse bounds, latest-value rate
limiting and stale-command cancellation. Tk fake-telemetry checks pass for slider
bounds, no movement on connect, live armed commands, STOP cancellation and old
firmware disablement. Both balance/calibration builds passed (377,057 / 369,589 B
flash). No serial connection/upload or physical motion performed.

## Fall-angle range - December 9, 2026 (previous build)

Build phase2-balance-pd-4 expands the adjustable fall-angle range to 10-50 degrees
in firmware and dashboard. Startup/saved cutoff values are unchanged; users can
explicitly set 50 and Save to robot. Current gain storage and +5.5-degree target
are unchanged. Boundary checks accept 50 and reject 50.01; model checks and all
19 dashboard/protocol tests pass. No hardware upload or motor motion performed.

## Gain persistence and +5.5-degree manual target - December 9, 2026 (previous build)

Build phase2-balance-pd-3 retains firmware protocol phase2-5 and the stable pdonly1
settings key. Added original rectpid1 migration, verified NVS write/readback,
atomic set_save, saved/temporary/source telemetry, and robust legacy dashboard
save acknowledgements. The manual target is +5.5 degrees forward, independent of
stored upright calibration. Stationary calibration now works while disarmed in
balance firmware; manual target mode does not require a saved bias record, and
explicitly reports when gyro bias is not calibrated. Other arming/stop checks remain.

Native firmware harness passes persistence after simulated resets, all supported
legacy migrations, current-record precedence, write failures, corrupt writes,
recovery, manual-target telemetry/arming, IMU-health rejection, and calibration
command availability while disarmed. It still passes existing motor/stop/telemetry
checks and the 5 Hz serial-bandwidth bound. All 19 dashboard/protocol tests pass,
including the old unrelated-event save-cancellation regression and manual-target
arming. Tk fake-telemetry checks pass for saved/temporary status and +5.5 target.
Native PD/model regression checks pass unchanged at their documented test gains.
Both balance/calibration PlatformIO builds passed (376,029 / 368,749 B flash).
No serial connection, hardware upload, or motor operation was performed.

## Balance-only and direction correction - December 9, 2026 (historical)

Firmware phase2-5 / build phase2-balance-pd-1. Removed Kv/Kx, position state,
return telemetry and the 0.25 m commanded-travel stop. User-confirmed directions
are left normal/right inverted. Removed dashboard automatic direction writes;
new directions2 storage ignores earlier forced inversion records. Eight-field
settings use pdonly1 and migrate the pitch/limit fields from prior saved records.

Native model checks pass: unchanged zero-Ki rectangular PD behavior, no
speed-dependent return acceleration, gain/limit migration, and direction defaults.
All 12 ideal pitch-only trials pass at Kp=25 (both tilt signs, three COM heights,
0/10 ms sensor delay). Residual velocity is deliberately allowed. These are not
physical validation, nor a claim of balance at the unchanged Kp=2 startup default.

Actual-firmware harness passes settings-layout rejection, explicit direction
commands, fall/heartbeat/watchdog stops, servo hold, and continued operation
without a position-based stop. All 15 dashboard/protocol tests pass. Tk startup
and fake telemetry confirm eight settings, the disabled-position-hold label,
and no automatic direction write even when telemetry reports opposite directions.
Both PlatformIO balance/calibration builds passed (balance: 374,749 B flash;
calibration: 367,825 B flash). No serial connection, firmware upload or physical
motion was performed.

## Requested startup settings - December 9, 2026 (historical)

Build `phase2-pd-return-2` starts with Kp=2, arm window=8 degrees, and fall=29 degrees.
New `pdstart2` settings storage prevents older saved values from undoing these
three initial choices while retaining the other prior PD-return settings where
available. Calibration and direction records are unchanged.

Native checks pass for the inclusive +/-8-degree model arming boundary, rejection
just outside it, actual firmware operation below/above the 29-degree fall cutoff,
and the Kp=2 ten-degree proportional contribution of 0.349066 m/s^2. Firmware
harness and all 15 dashboard/protocol tests pass. The 36 ideal stability regression
trials remain explicitly at Kp=25; they do not validate Kp=2 for balance.
Both PlatformIO balance and calibration builds passed. No hardware upload or
motor operation was performed.

## PD return revision - December 9, 2026 (previous settings)

Firmware `phase2-4`, build `phase2-pd-return-1`. Removed the angle-error integral
state and Ki setting; added explicit commanded-velocity/position return terms,
term-by-term telemetry, true angle error, and a +/-0.25 m commanded-travel stop.
Renamed the dashboard to Negentropy Phase 2. Legacy nine-field settings and
older firmware are rejected; old PID settings are not loaded. Calibration and
direction storage keys are unchanged.

Checks completed:

- Native model checks reproduce the small constant-error ramp in the actual
  rectangular reference with Ki=0 and its retained speed at subsequent zero error.
  Core PD behavior still matches that reference with both new return gains off.
- All 36 nonlinear ideal-plant trials passed: 4/4.5/5-inch COM heights, both
  initial tilt signs (+/-0.02 rad), 0/10 ms sensor delay, and -0.17/0/+0.17 degree
  angle bias. Each ran for 60 simulated seconds. Pitch, rate, and commanded speed
  converged within the asserted bounds; peak speed was below 0.041 m/s and peak
  commanded displacement below the 0.25 m guard. This assumes ideal execution
  of the motor commands and does not validate physical balance.
- Native harness of the actual firmware passed: shared enable, direction changes,
  pulse selection, sample-driven updates, stop/reset, watchdogs, servo hold,
  legacy settings rejection, new settings parsing, commanded-travel stop,
  full telemetry framing/identity/fields, and 5 Hz serial bandwidth bound.
- All 15 dashboard/protocol unittests passed, including angle-I absence, new
  gain bounds, legacy settings rejection, version gates, and actual-error summary.
- Tk dashboard startup and ten-field fake-telemetry processing passed. No real
  serial port was opened by this check.
- PlatformIO `balance` and `calibration` targets built successfully with the
  pinned ESP32 toolchain. Balance: 26,104 B RAM, 374,873 B flash. Calibration:
  26,048 B RAM, 367,901 B flash.

No firmware upload, calibration change, real motor movement, or hardware
measurement was performed. Lifted-wheel balance operation still cannot close the
physical feedback loop; use the existing bounded direction tests on a stand.
The physical failure cause cannot be fully established from a disarmed screenshot.

## Earlier revisions (historical)


## Direct rectangular source review — December 9, 2026

Compared the original and current main.cpp paths: complementary fusion, acceleration
PID integration, STEP interval generation and arm/stop state resets share the same
structure. Intentional adaptations are the right/forward/up IMU axes, shared GPIO33
enable, servo LEDC holding, geometry/gains, faster I2C/polling and timing diagnostics.
Current integral anti-windup additionally accounts for prospective speed saturation.

Native model tests now compile the actual original rectangular model.h in a separate
namespace. With matching gains/settings, 1000 varying-dt samples match controller
velocity and integral within 2e-6 for both zero and nonzero Ki in the unsaturated
regime. Tilt and gyro projection also match after converting the sensor coordinates.
These checks and all existing model/ideal-plant assertions passed.

Fixed dashboard settings handling: incompatible firmware no longer populates PID
fields, Apply/Save requires fresh compatible disarmed firmware, and version mismatch
is explicitly displayed. All 14 dashboard tests passed. Inspected the existing built
balance binary: it contains phase2-3 / rectangular-pid-1, with no state-feedback-1
identity. Firmware source was unchanged by this review; no new upload was performed.
These are software equivalence checks, not physical balance validation.

## Manual verification removal — December 8, 2026

Firmware identity is now `phase2-3`. Manual wheel/feedback verification buttons,
status flags, commands and arming prerequisites were removed. Automatic health,
calibration, upright-window, servo readiness, heartbeat and fault checks remain.
Both firmware targets built successfully; native model and firmware checks and
all 13 dashboard/protocol tests passed. The firmware test arms directly without
verification commands and still rejects unavailable servo PWM. The dashboard
accepts absent/false verification flags but rejects earlier firmware identities.
No hardware upload was performed.

## rectangular-pid-1 — December 8, 2026

Historical revision; superseded by phase2-pd-return-1 above.

- PlatformIO `balance` and `calibration` builds both passed on the pinned ESP32
  toolchain. No firmware was uploaded and no flash erase was performed.
- Zig 0.13.0 native model checks passed: output equivalence to the rectangular
  acceleration PD equation, 2.75-inch wheel conversion, corrected 4.5-inch
  axle-to-COM default, zero acceleration from residual speed at upright,
  acceleration/speed bounds, integral anti-windup, reset and invalid input handling.
- All 12 ideal nonlinear pitch trials passed: both initial tilt signs,
  4/4.5/5-inch COM and 0/10 ms injected sensor latency. Initial tilt magnitude
  was 0.02 rad, simulated for 10 seconds. Pitch/rate converged without output
  saturation. Residual wheel command was approximately 0.018–0.021 m/s:
  pitch stabilization does not establish position or speed regulation.
- The expanded native firmware harness passed, including fresh-sample-to-motor
  updates without host transmit/receive processing, no update without a fresh
  sample, STOP reset, watchdogs, servo hold, verification gates, build identity
  and diagnostic frame bandwidth at 5 Hz.
- All 13 dashboard/protocol unit tests passed, including the ki field/units,
  gain bounds and rejection of old state-feedback firmware for arming.

No physical motor latency, sensor filter latency, servo rigidity or closed-loop
hardware balance was measured. Reference rectangular source was not edited.

## Firmware builds

Both `balance` and `calibration` successfully built for esp32dev using
PlatformIO 6.1.18, espressif32 6.12.0, Arduino-ESP32 2.0.17 and SparkFun BMI270 1.0.3.
Builds only; no upload or flash erase was performed.

## Native controller checks

`tests/model_test.cpp` compiled with Zig 0.13.0 and passed. Checks cover new IMU
pitch/rate signs and gyro bias, rejected Phase 1 compatibility, the 2.75-inch
wheel conversion, 1600 microsteps/revolution, bounded single-wheel selection,
commissioning readiness gates, rejected extreme signed speed, servo/pin constants,
calibration validity, acceleration/velocity saturation, anti-windup, controller
reset, and reversal acceleration limits.

## Native firmware checks

`tests/firmware_test.cpp` compiled and passed. This harness includes the actual
`src/main.cpp` against fake Arduino/BMI270/GPIO/storage peripherals. It exercised:

- Shared active-low enable and STEP pulses only on the selected test wheel.
- Rejection of configuration and arming during active tests.
- Independent direction inversion and invalidation of operator confirmations.
- Deferred DIR changes through the STEP interrupt state machine.
- Explicit verification prerequisite before arming.
- One-second test timeout, heartbeat timeout, and control watchdog disabling drive.
- Fresh health qualification before rearming after a stop.
- Unchanged LEDC duty commands across stop and watchdog paths.
- Telemetry containing Phase 2 identity and servo command fields without truncation.

## Dashboard and protocol checks

All 11 unittest cases passed, covering calibration backup roundtrip/corruption,
incompatible records, settings bounds, framing, Phase 2 arming prerequisites,
commission commands, pending-action bounds, STOP priority, disconnect behavior,
and frozen-UI stopping. Tk startup and fake Phase 2 telemetry/widget processing
also passed using the local Python 3.12 environment. No real serial port was opened.

## Hardware limits

Physical motor direction, actual step/servo pulse widths and jitter under load,
servo torque/holding position, current limits, battery behavior, IMU mounting
signs, supported fall cutoff, and closed-loop balancing remain unverified on the
robot. No wheel encoder or joint-position feedback exists. Operator verification
buttons record human observations; they do not measure hardware direction.

Timer resource allocation was checked against the pinned framework: STEP uses
Timer Group timer 0, while fixed servo pulses use independent LEDC channels 0/1.
This establishes software allocation, not measured timing performance.

Phase 1 source was left unchanged. Existing unrelated working-tree changes were
not staged or modified. Nothing was committed or pushed to GitHub.

## IMU health investigation follow-up

Added probe fallback from 0x68 to 0x69, stage-specific initialization errors,
raw sensor telemetry, health qualification count and data-ready polling count.
The native firmware harness passed with simulated BMI270 responses at both
addresses, and rejected a mismatched configuration readback. All 12 dashboard
protocol tests passed. These checks do not identify the actual robot's failure;
read the new firmware/dashboard diagnostics on hardware to establish that.

## state-feedback-1 revision

Model tests pass for the new geometry-based acceleration controller, including
nonlinear ideal-plant convergence at nominal/min/max estimated COM height with
10 ms sensor latency. Bounds, invalid timing/nonfinite input reset, sensor signs
and zero-state output are checked. Firmware harness and 13 dashboard/protocol
checks pass. No physical timing measurement or closed-loop hardware trial has
been performed. See CONTROL.md for the limits of the idealized plant model.
