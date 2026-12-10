# Phase 2 body-balance control

Current firmware: **phase2-5**. Build: **phase2-keys-pd-1**.

## Balance objective

When idle, the robot controls body pitch without holding wheel speed or
returning to its starting position. The explicit forward-move test below adds
a temporary travel reference and feedback only for the requested move. Kv/Kx, their runtime states/contributions, and the former
+/-0.25 m commanded-travel cutoff have been removed. No angle-error integral exists.

    error = pitch - 5.5 degrees (converted to radians)
    a_requested = kp*error + kd*filtered_pitch_rate
    a_applied = limit(a_requested, acceleration and prospective speed bounds)
    command_velocity += a_applied*dt
    STEP_frequency = command_velocity * steps_per_metre

Integrating acceleration into wheel velocity is still necessary for this output
architecture; it is not an angle-I term. At zero error and zero pitch rate,
acceleration is zero and an existing velocity command can remain nonzero.
The robot may roll while upright. Small target/sensor biases can still cause
speed drift: balance-only control does not regulate ground position.

## Confirmed motor directions

User confirmed **left normal, right inverted**. These are the firmware defaults
and first-boot choices for the new `directions2` storage record. The older
`directions` record is not loaded, because earlier dashboards could force the
opposite configuration. After this migration, explicit Save directions persists
any subsequent user choice under `directions2`.

The dashboard no longer sends any direction command automatically on connection.
Its checkboxes reflect firmware telemetry; changing and saving them is explicit.
Both wheel drivers still share the same active-low ENABLE and unchanged STEP/DIR
pins. Servo outputs start centered, then support the bounded mirrored height test below.

## Gains, startup values, and persistence

The last requested startup values remain kp=2, arm window=8 degrees, fall=29 degrees.
Other defaults: kd=1.60997, speed=0.35 m/s, accel=3 m/s^2, fusion tau=0.5 s,
derivative tau=0.005 s. Model pitch tests at kp=25 do not validate kp=2 for balance.
Keep a record of working runtime gains and save them before uploading.

## Keeping gains across firmware uploads

The stable settings key remains `pdonly1`; normal uploads do not choose a new
key or overwrite an existing valid record with startup defaults. Boot migration
supports `pdstart2` / `pdreturn1` and the original nine-field `rectpid1` layout,
preserving the pitch gains/limits and dropping retired I/return gains. Migrated
records are saved and read back under `pdonly1` for subsequent boots.

**Apply temporarily** changes RAM only. **Save to robot** applies and persists
the entered settings in one `set_save` command on current firmware. The firmware
reads the record back and checks its checksum, validity and exact values before
reporting `settings saved`. The dashboard shows active settings SAVED or TEMPORARY,
and their storage source. It reports save errors/timeouts rather than assuming
success. With older phase2-5 firmware, the dashboard falls back to set/save and
ignores unrelated events while awaiting the settings-applied acknowledgement.
Unsaved RAM changes still disappear on reset/upload.

Eight-field protocol remains:

    set kp kd speed accel fall window tau derivative_tau
    set_save kp kd speed accel fall window tau derivative_tau

The dashboard requires phase2-5. Older nine/ten-field commands are rejected.
Calibration storage and compatibility remain unchanged.

## Manual +5.5 degree target override

The manual target is **+5.5 degrees forward lean in the current IMU pitch frame**,
set by `MANUAL_PITCH_TARGET_DEG` in include/model.h. It is an absolute target,
not an additional 5.5 degrees relative to the old stored pose. Existing NVS
calibration cannot overwrite it. Both control error and dashboard/plot target,
arming window, and pitch fall cutoff use this same value.

At pitch=5.5 degrees, error=0. With window=8, the pitch arm range is -2.5 to
13.5 degrees, subject to the other arming checks. The startup fall threshold remains
29 degrees of error from the target; it is adjustable from 10 through 50 degrees, and the existing roll/freshness/health
checks remain active.

Existing gyro-bias calibration is still used if available. Without a valid stored
record, manual-target mode can arm with healthy sensor data and zero assumed gyro
bias; telemetry explicitly reports gyro_bias_calibrated=false rather than claiming
calibration succeeded. Raw axis assumptions remain X right, Y forward, Z up;
without a stored roll reference, roll is checked against zero roll. Bias error
can still cause drift. This override is not a measured COM or gyro calibration.

Stationary calibration and Save calibration now work in balance firmware while
wheel drive is disarmed. The former separate calibration-firmware requirement
is removed from those commands. Saving a bias record does not change +5.5 degrees.
No healthy-IMU, servo, heartbeat or fall checks were bypassed.

## Feedback, limits, and timing

Control runs on fresh paired BMI270 accel/gyro samples, nominally 200 Hz, on ESP32.
The existing acceleration/speed bounds, fall cutoff, health checks, freshness,
heartbeat and interrupt watchdog stops remain. STOP/fault/arm clear controller
state. No automatic rearming. Firmware does not detect physical support.

There are no wheel encoders. Speed/RPM/step counts are commands and generated
pulses, not measured wheel motion. A lifted-wheel robot cannot respond as a free
balancing body; use bounded Left/Right tests for direction checks. Body-balance
trials require wheel contact and freedom to pitch, with a fall-catching support.

Dashboard/CSV show actual pitch error, P/D contributions and requested/applied
acceleration. Position hold is explicitly labeled disabled. Blue is angle error,
green is pitch rate, orange is commanded velocity x20.

## Kp math

Kp has units (m/s^2)/rad:

    a_P = Kp * error_degrees * pi/180

For kp=2, P alone requests 0.034907 m/s^2 at 1 degree, 0.174533 at 5 degrees,
and 0.279253 at 8 degrees. These are accelerations, not fixed wheel speeds.
Kd has units (m/s^2)/(rad/s), multiplying the filtered measured pitch rate.

## Verification scope

Native tests compare this PD implementation with the rectangular reference at
zero Ki, verify no speed/position-return contribution, settings migration,
direction defaults and stop paths. Twelve nonlinear ideal pitch-only trials
use kp=25, both tilt signs, three COM heights and 0/10 ms sensor delay. They
validate model pitch convergence while deliberately allowing residual velocity.
No test establishes physical balance or real motor response.

## Dashboard height test (fixed gains)

The Leg height test slider commands **left 1250-1750 us**, with right = 3000-left.
1500 is centered. These are PWM pulse widths, not measured millimetres or joint
angles. Which direction raises the body depends on the installed linkage.
The Center 1500 button requests a gradual return to 1500/1500.

The height command is accepted while balancing or disarmed in healthy live balance
firmware, with no calibration or wheel test in progress:

    height <left_pulse_us>

Firmware rejects noninteger/out-of-range pulses. Both outputs move symmetrically
at up to 100 us/s, updated without delay at 20 ms intervals. A 250 us move from
center takes about 2.5 seconds. The slider coalesces changes to at most 10 commands/s;
other pending actions and STOP keep priority. No movement command is sent just
by opening/connecting the dashboard. Old firmware leaves the slider disabled.

STOP, faults, stale sensor data, or heartbeat loss cancel further height movement
and retain the last commanded pulse widths, rather than snapping back to center.
They do not resume movement automatically. Retaining PWM is not guaranteed
physical holding if servo power fails or the load exceeds available torque.
Boot returns to 1500/1500; height is deliberately not written to NVS.

Kp/Kd, filter settings, saved gains and the +5.5-degree target stay constant.
There is no gain scheduling, height feedback or linkage kinematic model in this
revision. Height changes can alter COM location, inertia, balance dynamics and
required lean. Begin with small changes around center; software bounds are not
a physical clearance/load validation. Later measurements can justify scheduling
gains or pitch target against height if constant tuning is inadequate.

## Forward distance button

Confirmed wheel diameter is **2.75 inches = 0.06985 m**, circumference approximately
0.21944 m. With 200 motor steps and 8 microsteps, there are 1600 pulses/revolution,
approximately 7291 pulses/metre. Signed pulse counters count pulses actually issued
by the ISR, before left/right electrical direction inversion. Estimated travel is
the average signed wheel-count change divided by pulses/metre, relative to the click.
It is not encoder odometry; slip, missed steps and body rotation create error.

The dashboard's default is 5 cm per click, editable from 1 through 50 cm. The button
requires healthy fresh armed balance, commanded speed within +/-0.005 m/s, pitch
within 3 degrees of the baseline target, and no other move.
Clicks are not queued, retried, or replayed after reconnect. Firmware command:

    move <distance_cm>

A quintic rest-to-rest trajectory provides smooth position, velocity, acceleration
and jerk references. Planned maximum speed is min(0.03 m/s, 80% of the configured
speed limit); planned acceleration is min(0.03 m/s^2, 25% of the acceleration limit).
Duration is at least 3 seconds. Braking in the reference begins halfway through
the trajectory, before the destination; the real stopping point is only estimated.

While travel is active:

    travel_lean = atan2(reference_acceleration, g)
    pitch_error = pitch - (manual_base_target + travel_lean)
    rate_error = measured_pitch_rate - derivative(travel_lean)
    travel_accel = reference_acceleration
                   + 2*(command_velocity - reference_velocity)
                   + 1*(step_estimated_position - reference_position)
    requested_accel = Kp*pitch_error + Kd*filtered_rate_error + travel_accel

The balance controller still produces the only motor command, under the existing
speed/acceleration/fall/watchdog limits. Saved Kp/Kd are unchanged. This temporary
command-estimated travel feedback is distinct from idle position hold. It first
positions the wheels under the COM to create acceleration/braking lean, so brief
opposite wheel corrections may occur. It is not simply a motor-speed offset.

The dashboard reports accelerating/braking/settling, estimated distance, target,
and the extra acceleration term. target_deg and the error plot include temporary
travel lean; the +5.5-degree manual base returns when the move completes. Fall and
start-window checks remain relative to the manual base target.

After the reference finishes, completion requires estimated position within 3 mm,
commanded speed below 5 mm/s, pitch error below 1 degree and rate below 5 deg/s
continuously for 0.4 s. A 15 s settling timeout stops/disarms if this fails. The
3 mm criterion is a software estimate, not a real-world accuracy claim. Completion
releases travel feedback and leaves pitch balancing active, so later drift remains
possible. Height changes are allowed during travel by explicit user request; both commands
share the existing balance/fault limits, with gains held fixed. STOP/fault cancels travel and
retains the existing wheel-disarm behavior; no automatic resume occurs.

Software trials use the ideal point-mass plant at Kp=25, not arbitrary saved gains.
Validate very short moves with a fall-catching support before trusting the physical
distance or braking. There are no encoders to verify a stalled or slipping wheel.

## Arrow keys and servo speed

With focus outside editable text/numeric fields, Up adds 5 us to the mirrored
left-pulse command and Down subtracts 5 us. Reverse height keys flips this mapping.
Limits remain 1250-1750 us and right=3000-left. Height works armed or disarmed,
including during travel, with healthy live sensor/heartbeat/PWM and no calibration
or wheel test. Left requests one backward increment and Right one forward increment
using the Distance per click box. Travel remains armed-only and near stationary;
repeat keypresses are suppressed until release, and moves are never queued.

The Servo speed box plus Set speed accepts integer 10-500 us/s while healthy and
connected. Default is 100. This changes the nonblocking height ramp, not wheel
speed, PID gains or the pitch target. Speed is RAM-only and resets to 100 on boot.
Fast or simultaneous leg motion may disturb balance; software checks do not
establish physical clearance, torque capacity or balance over the height range.
Signed move commands accept magnitudes 1-50 cm. Reverse travel uses the same
smooth pre-target braking and settling logic. Height and travel requests remain
cancelled on STOP/fault/stale communication as previously documented.
