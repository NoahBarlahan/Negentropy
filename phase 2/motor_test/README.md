# Standalone motor direction test

Lift BOTH wheels and support the chassis. Servos hold 1500 us throughout.
This test does not read the IMU or balance. Each motion expires after one second,
at approximately 150 microsteps/s. Shared ENABLE energizes both drivers.

Build/upload from the Phase 2 folder with PlatformIO environment `motor_test`.
Open Serial Monitor at 115200 baud with Newline. Close the dashboard first.

- `left+`, `right+`: individual robot-forward commands.
- `left-`, `right-`: individual reverse commands.
- `invert left`, `invert right`: toggle polarity while stopped.
- `fwd`: simulate forward lean; both wheels command robot-forward travel.
  The BOTTOM of each tire should move BACKWARD relative to the chassis.
- `back`: simulate backward lean; opposite correction.
- `stop`: disable wheel drivers, retain servo center PWM.
- `status`: show inversions. `save`: explicitly persist them for Phase 2.

Test each + direction, correct inversions, then test fwd/back and save.
Reupload balance firmware afterward and repeat its verification confirmations.
Saved directions use the same checksummed NVS record as balance firmware.
Serial cable removal is bounded by the one-second test timeout, not immediate.

Example upload (replace COM7 with your port), from the Phase 2 folder:

```powershell
..\.venv\Scripts\python.exe -m platformio run -e motor_test -t upload --upload-port COM7
```

Alternatively use the local `.venv` created by the Phase 2 setup guide.
The `.ino` is self-contained and can be pasted into a new Arduino IDE sketch.
It supports Arduino-ESP32 2.x and 3.x LEDC APIs (PlatformIO build checked on 2.0.17).
