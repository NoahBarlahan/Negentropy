CURRENT VERSION: FASTER OPEN-LOOP EXPERIMENT
The older 4-second/5mm analysis below is preserved for comparison, not current.
Current files: trajectory.h, calculated_walking.ino, dynamic_analysis.json,
dynamic_joint_angles.csv and dynamic_dashboard_config.json.
Both .ino and trajectory.h were also updated in Documents/Arduino/espintiail/.
Close/reopen that sketch in Arduino IDE before uploading so an old editor buffer
cannot overwrite the changed files. Board remains Uno R4 Minima.

Current command targets: 15mm alternating step (30mm same-foot stride), 3mm lift,
1.0s full cycle, 0.5s footfall interval, nominal 30mm/s (12x previous 2.5mm/s),
60% stance (20% double support), 3deg nominal torso-forward lean.
Hip angle range +6.17..+18.94deg, knee angle -38.65..-22.53deg. Peak sampled
steady joint command speed ~131deg/s. Simulated 20ms startup commands with pulse
rounding remained under 130deg/s and within the configured pulse limits, assuming
10us/degree. These are desired commands, not measured motor motion.
RUN starts the phase oscillator immediately at phase 0.5, with the left leg near
lift-off. It blends toward an ALREADY ADVANCING gait over 100ms; there is no static
RUN dwell. The first cycle duration transitions from 1.2s to 1.0s during 800ms.
STAND is optional and still holds a static pose; it is not part of RUN startup.
HOLD and STOP retain their meanings. No automatic movement at boot.

Recalculation reused the same unconfirmed shin length, 6mm foot radius, default
masses and pulse calibration. These remain material uncertainties. Pulse arrays
were preserved from your active sketch, including provisional left-hip 1570us.
The torso-forward lean is an assumed commanded body attitude, not an observed lean.

Dynamic diagnostics: assumed COM height ~72.5mm, pendulum natural time ~0.086s,
steady forward capture offset v*sqrt(h/g) ~2.58mm at 30mm/s. This DOES NOT validate
balance: the simplified sagittal required-ZMP estimate leaves the active point-
contact interval by up to 8.62mm. It omits full-body angular momentum, uses a
prescribed body path, and does not correct lateral balance. Motion during startup
and real impacts/traction/servo tracking are not solved. Speed/lean cannot force
the body to attain the planned forward velocity. Supported testing is necessary;
sideways tipping cannot be resolved simply by more forward momentum.
Firmware compiled for Uno R4 Minima: 44852 bytes flash, 4432 bytes RAM.
Nothing was uploaded or moved by the assistant. Use proper external servo power.

References:
https://www.cs.cmu.edu/~cga/legs/Pratt_Goswami_Humanoids2006.pdf

OLDER SLOW-VERSION NOTES FOLLOW
CALCULATED WALKING - UNO R4 MINIMA, OPEN LOOP

This is a small-step, supported experiment, not a stable walking prediction.
No full-range sweeps. Pins D2,D3,D4,D5 = L thigh,L knee,R thigh,R knee.
External regulated 5-6V servo power and common UNO GND are required.

Open calculated_walking.ino (trajectory.h stays in the same folder). Select
Arduino UNO R4 Minima, upload, Serial Monitor 115200 baud + Newline.
Nothing moves on boot. STAND requests the reference pose; RUN enters then loops.
HOLD freezes the last requested pose; STOP releases all servos. Support the robot.
The first attachment can jump to the reference pulses; no measured position is
available. Serial disconnection does not stop this manual experiment.

GEOMETRY AND ASSUMPTIONS
Thigh = measured 2.611 in = 66.3194 mm.
Knee-axis-to-floor = measured 1.629 in = 41.3766 mm.
Shin = ASSUMED 41.3766 - 6 = 35.3766 mm, only if that measurement was made with
vertical shin, 6mm spherical foot radius and zero attachment offsets. This is
NOT the older CAD export's 54.10mm shin. If those assumptions are wrong, do not
use this table as a calibrated foot path. Correct the generator and regenerate.
The user's target height is 152.4mm. Body geometry is unknown; the default body
renders an overall 134.51mm at this pose, not 152.4mm. This leg calculation does
not claim the default body matches the six-inch finished robot. For a 152.4mm
finished envelope, the actual body top would need to be 46.89mm above the hips.
The exported dashboard config keeps the six-inch height requirement, so that
mismatch remains visible when loaded rather than silently relaxing the goal.

CHOSEN MOTION
Hip height = 105.51mm. Standing hip angle = +8.641deg forward from downward
vertical; standing knee angle = -25deg relative to thigh (25deg backward flexion).
Computed trajectory: hips +6.76..+13.80deg; knees -38.65..-24.64deg.
Step = 5mm per alternating placement, same-foot stride 10mm, peak foot lift 3mm.
Full left+right cycle = 4sec, alternating footfalls 2sec apart; nominal body
advance 2.5mm/sec, 70% stance per leg (40% total double-support time).
The dashboard's rolling spherical-foot IK model supplies both legs' synchronized
angles, using the negative-knee branch for forward knees/backward shin flexion.
An 81-row table is interpolated every 20ms in firmware, no runtime IMU or PID.
Nine fixed-length starting poses were screened; five passed. The selected one
minimized the approximate peak load among passing candidates.
161 model poses over two cycles and 401 rounded-table interpolated poses were
checked. Interpolated stance height error was under 0.001mm in the ideal model.
Actual servo tracking/backlash, compliance and calibration errors will be larger.
Estimated worst gravity/full-weight vertical reaction screening torque: 0.04995Nm,
against assumed 0.26968Nm allowance. Both rely on unmeasured default masses and
6V servo reference; they do not establish dynamic force balance or continuous
servo capacity. An actual 5V setup cannot claim the same 6V rating.

PULSE CALIBRATION - THIS IS STILL A GUESS
STAND_US={1570,1500,1500,1500} assumes your 1570 reference was LEFT THIGH, and
that these pulses correspond to the +8.641/-25deg reference pose above. That has
NOT been measured. A servo horn being 'flat' does not establish its model angle.
If 1570 was left knee, do not leave it on left thigh: calibrate each reference.
US_PER_DEGREE={10,10,10,10} is also an unmeasured approximation, NOT a servo spec.
DIRECTION={+1,+1,-1,-1} follows your observation that left pulses increase
forward and right pulses increase backward. Knee flexion has negative model
angle, so the left knee pulse decreases as it bends backward, and vice versa.
Formula: pulse = STAND_US + direction * us_per_degree * (q - STAND_Q).
This deliberately produces small changes around the reference pulses, rather
than applying an assumed 25deg knee offset to an unknown straight-zero pulse.
Confirm the physical reference pose and two pulse/angle measurements per joint.
The program refuses to start if its mapped table exceeds configured 1100..1900us
limits. It does not clip invalid poses or know whether a linkage is binding.

FILES
analysis.json: exact results, limits, rejections and unverified assumptions.
joint_angles.csv: one full cycle of signed joint angles.
dashboard_config.json: source geometry to load into Geometry & CAD.
trajectory.h: hard-coded angle table used by the sketch.
Regenerate with .runtime/dashboard/Scripts/python.exe tools/calculate_open_loop.py --project .
Edit the generator's geometric assumptions before regenerating for new dimensions.
Regeneration overwrites the table/report in this folder, not your robot settings.

BALANCE LIMIT
Pelvis motion is prescribed by the model, not achieved by a feedback controller.
Four pitch joints plus rounded feet do not provide a commanded lateral weight
shift. This may fall immediately without a stand/tether, even with perfect IK.
No IMU, yaw/roll correction, contact detection, traction or fall response exists.
No code was uploaded and no hardware was moved/tested by the assistant.
Reference: https://underactuated.mit.edu/simple_legs.html

Extra pulse-mapping check: 401 samples with one-microsecond rounding stayed inside 1100..1900us. Predicted ranges in pin order were 1551..1622, 1364..1504, 1448..1519, 1496..1637us. Minimum ideal-model clearance after pulse quantization was -0.0092mm, within the dashboard's 0.05mm numerical ground tolerance. This does not include real servo errors. To reproduce in Geometry & CAD, import dashboard_config.json and select 4s cycle, 70% stance, two cycles in Walking preview.

