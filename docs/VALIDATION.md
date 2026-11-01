# Validation record

Playback verification: the embedded self-contained player was observed advancing from Frame 0 to Frame 10 (0.40 s) in the live Negentropy browser. The native Streamlit Plotly renderer drew only a starting pose, so animation now uses a document that registers Plotly frames explicitly. The affected motion/UI tests passed again (15 tests), followed by 10 targeted tests covering HTML frame registration and the actual iframe payload. The offline HTML includes Plotly and all 81 default frames without a CDN dependency.

Rounded-foot/animation update: **55 tests passed in 103.74 seconds**. New checks cover orientation-invariant spherical geometry, actual point contacts, exact point-contact reaction equilibrium, absence of a dynamic-stability claim, qualified rounded-foot recommendations, legacy JSON migration, 81-frame default motion, IK/limits/clearance and rolling residuals, timing versus joint speeds, nonzero attachment offsets, stopping on unreachable motion, inch-mode animation coordinates, Play/Pause frame construction, UI generation and stale-animation hiding. Flat-sole regression cases remain tested with their original assumptions.

Good-guess calculation update: **45 tests passed in 35.51 seconds**. Tests cover all three ordered ranking priorities, exact revalidation of applied geometry, unchanged requirements/masses, no-solution behavior, current-length inclusion, invalid bounds, inch-mode button application, immutable calculation records, stale-input notices and undo behavior. With the default six grid samples per axis plus current lengths, 49 candidates are tested, 41 pass, and the height-priority result uses 63 mm thighs and shins for 153.401 mm (6.039 in) overall height. This numerical example is conditional on the default manual mass/CoM and actuator assumptions.

Length-unit update: **37 tests passed in 61.19 seconds**. Added coverage for mm/in input synchronization, conversion without design changes, inch edits, JSON loading/reset and ground placement in inches, sweep-range conversion/result preservation, table headers, plot coordinates/dimension labels and equal spatial proportions. The live dashboard was switched to inches and its 6.187 in overall-height result verified in the browser.

Validated locally on Windows with Python 3.12. Direct package versions are recorded in `dashboard/requirements-tested.txt`.

**Result: 33 tests passed in 58.07 seconds.**

After the final Streamlit API cleanup, the three UI tests also passed again in 23.00 seconds. A separate scene check verified the reachable-workspace overlay and equal millimeter scaling on all three explicit axis ranges. The final orthographic 3D framing was visually inspected after restarting the server; `preview.png` captures that view.

```powershell
.\.runtime\dashboard\Scripts\python.exe -m pytest tests/dashboard -q
```

The automated suite exercises:

- Straight, bent and folded known FK positions; both analytic IK branches across 63 input angle pairs, inner/outer unreachable targets, limits and singular warnings.
- Independent single-mass gravity moment and suspended torque versus a finite-difference potential-energy derivative.
- Symmetric CoM, rigid transforms, four separate servo masses, correct knee-case carrier, fixed manual mass/CoM assumptions and unique configuration field keys.
- Double-support force/moment residuals, body/payload load effects, raised-leg single support with lateral payload, structural roll reactions and opposing tilted edge supports.
- Ground penetration, floating selected contacts, inconsistent unselected contacts, tipping outside the hull and degenerate edge/point support rejection.
- Finite-grid comparisons, packaging failures, objective ranking, symmetry propagation, fixed masses and preservation of source inputs.
- Strict JSON round trips, duplicate/missing fields, nonfinite/out-of-bounds values, invalid limits, all-zero mass and invalid JSON rejection.
- Real Streamlit `AppTest` runs: slider → number and number → slider, IK apply, pasted JSON loading, reset, independent right-leg controls, invalid-load state preservation, recovery from invalid live limits, sweep execution, range/count synchronization and stale-result invalidation.

The app was launched on `http://127.0.0.1:8501` and inspected in the in-app browser. The 3D model is interactive; all views consume the same transformed model used for engineering results. UI tests exercise the actual Streamlit script, rather than copied callback logic.

Default-model numerical reference (assumptions, not measured robot performance):

| Output | Result |
|---|---:|
| Overall geometric height | 157.160 mm |
| Hip midpoint height | 128.160 mm |
| Total modeled mass | 437.000 g |
| Geometric tipping margin | 30.174 mm |
| Largest static stance joint demand, chosen reaction distribution | 0.025399 N·m |
| Assumed working allowance | 0.269683 N·m |
| Net vertical-force residual magnitude | < 1e−12 N |
| Net moment residual magnitude | < 1e−12 N·m |
| Sampled symmetric flat-foot geometric height range | 112.903–161.080 mm |

Not validated with hardware: true servo specifications/travel, horn/bracket/PLA strength, real mass distributions, CAD collisions, friction, supply transients, continuous torque/thermal limits and dynamic walking. File-upload/download behavior is supported by standard Streamlit controls; configuration serialization and paste/load/reset paths are automated, while a native file-chooser transfer was not automated. No motor was commanded. Degenerate supports and coupled asymmetric achievable-height ranges are explicitly **not evaluated**.

## Goal-driven interface update

The main interface now exposes height, payload, step length and foot clearance,
with an optional weight budget. Detailed engineering inputs remain in Advanced.
The complete suite passes: **59 tests**. Added coverage verifies derived envelope
height, actual payload insertion, payload-dependent torque screening, estimated
mass locations, unchanged hardware ratings/masses, no mutation on failed search,
full-resolution preview of an optimized candidate, inches input, and UI undo.
Live browser verification on Negentropy port 8502: 180 mm height and 100 g payload
produced 81.7 mm thighs, 66.8 mm shins and 537 g modeled mass; undo restored the
starting design. `simple-goals-preview.png` shows the new main controls.
These checks validate the software model, not unsupported walking or hardware.

## SolidWorks parameter export

12 export and Streamlit UI tests passed. Coverage includes quoted equation
syntax, explicit units, dependency order, unique variable names, mirrored and
independent right geometry, contact-model-specific dimensions, frozen revisions,
ZIP/configuration consistency, inches UI export and stale-snapshot warnings.
The live Negentropy interface finalized revision 1e0d736419f6 (current model:
65 mm thighs/shins, 65 mm hip spacing). A matching text file and CAD package are
saved in cad/handoff/. solidworks-export-preview.png shows the live downloads.
Official SolidWorks import/link and external-text-file documentation informed the
format. An actual SolidWorks import/rebuild was not executed in this environment.

## Simplified CAD dimensions

The rounded-foot equations file now contains 10 core dimensions: hip spacing,
waist length/width/height, and left/right thigh length, shin length and foot radius.
Four optional CAD-only link cross-sections bring the total to 14 when entered.
Unspecified cross-sections are omitted. Waist defaults use the platform envelope.
Six targeted export/UI tests passed, including optional dimensions, schema and
snapshot behavior, millimeter output from inches inputs, and unit-switch handling.
CAD-only dimensions do not update or validate the mechanical mass/geometry model.



## Project-root relocation

Dashboard code now resides in the Negentropy root. Its dedicated environment is .runtime\dashboard, dependencies are dashboard/requirements.txt, tests are tests/dashboard, and the launcher is run_dashboard.bat. Existing project files were retained. Previous root docs and dashboard backup files are in archive/dashboard-layout-backup-fe67a7cc. The relocated interpreter, root launcher and HTTP health endpoint were verified. Six CAD/export and Streamlit UI checks passed from the new location in 17.18 seconds.


## Height-only walking-priority update

Only total height is shown in the main form. Automatic search screens 54
geometry/motion combinations, validates a nonzero two-cycle path, knee bend,
assumed joint-speed and full-path gravity/weight loading, then prepares the
animation. Payload, weight budget and hardware constraints are preserved.
Six targeted optimization and Streamlit UI tests passed in 101.17 seconds,
including inches input, unchanged constraints, failed-search preservation,
automatic animation and undo. Kinematic feasibility does not establish actual
walking balance or hardware capability.

## Organized robot bench foundation

Visible root launchers: run_dashboard.bat and zero_servos.bat. Application code
is in dashboard/, tools in tools/, ESP32 sketch in firmware/bench_tools/, settings
and trials in data/, CAD in cad/, and setup instructions in docs/START_HERE.txt.
Legacy Arduino and Python experiments were moved, not deleted. Layout manifests
are retained in archive/. Git metadata remains in the project root.

Verified: 28 distinct targeted Python tests across bench persistence/protocol,
legacy design UI, CAD exports and geometry optimization. Includes actual settings
save/reload in Streamlit and immutable trial settings snapshots. Arduino bench
firmware compiled successfully for esp32:esp32:esp32 using Espressif core 3.3.12
and SparkFun BMI270 Arduino Library 1.0.3: 320187 bytes flash, 23984 bytes RAM.
The serial dependency is pyserial 3.5. Live dashboard navigation and disconnected
IMU controls were checked in the browser. Python syntax and IMU CLI help checked.

No sketch was uploaded and no serial port was opened for hardware testing.
PIN_CONFIG_CONFIRMED remains false; actual pinout, supply, IMU orientation and
servo calibration still need confirmation. No PID/walking controller is present.
Candidate gains are saved annotations, not applied firmware parameters. Existing
CAD geometry was preserved; measured knee height is not substituted for shin length.

Uno R4 Minima servo-only sketch compiled successfully for arduino:renesas_uno:minima with Arduino Servo 1.3.0: 46916 bytes flash, 4820 bytes RAM. No upload or hardware test performed. Manual serial mode holds until STOP; optional Python launcher enables the 3-second heartbeat watchdog. No IMU dependency in this sketch.

Calculated open-loop gait: 66.3194mm measured thigh, provisional 35.3766mm shin inferred from knee height assuming vertical shin and 6mm nub. Screened 9 fixed-length poses; 5 passed. Validated 161 model poses plus 401 quantized/interpolated samples. Candidate: 5mm step, 3mm lift, 4s cycle, 70% stance. Firmware compiled for Uno R4 Minima (44720B flash,4420B RAM). Pulse references and 10us/degree slopes remain guesses; left 1570us reference provisionally assigned to hip. No upload or physical walking test. Default body renders 134.51mm, not the requested 152.4mm; actual torso envelope is unknown and exported height requirement remains visible.

Faster open-loop update: 15mm step, 1s cycle, 3deg assumed forward lean; moving 100ms RUN entry instead of static 1.5s entry. Dashboard kinematics passed 161 sampled poses; nominal 30mm/s, peak desired joint speed131deg/s. Startup pulse simulation checked at20ms. Simplified sagittal ZMP diagnostic has up to8.62mm support mismatch, so balance is not established. Preserved user calibration arrays, backed up both copies, updated Documents/Arduino/espintiail files, compiled for Uno R4 Minima (44852B flash,4432B RAM). No hardware upload/test.
