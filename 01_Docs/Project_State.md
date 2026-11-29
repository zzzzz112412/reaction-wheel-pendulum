# Project Hubless Pendulum - Project State

Last updated: 2026-07-11

## Purpose

This document is the project handoff memory for `Project_Hubless_Pendulum`, a single-axis reaction-wheel self-balancing pendulum using an ESP32-based DengFOC V4 board, AS5600 magnetic encoders, an MPU6050 IMU, and a brushless gimbal motor reaction wheel.

Future sessions should read this file before changing firmware, wiring, or CAD assumptions.

## Project Location

```text
Project root = the folder containing START_HERE.md.
On this machine it is under:
C:\Users\33505\Documents\Codex\2026-05-26\
```

Important subfolders:

```text
01_Docs
02_CAD
03_Hardware_Electronics
04_Firmware
05_BOM
v4
```

## Current Hardware

- Controller/driver: DengFOC V4 dual brushless FOC board, ESP32-WROOM-32E, CH340 serial.
- Motor: 2208-80T brushless gimbal motor.
  - KV: 100
  - Pole pairs: 7
  - Rated/test voltage: 12 V
  - Reported torque: about 0.05 N m
  - Resistance: 8.25 ohm
  - Inductance: 4.25 mH
  - Diameter: 28 mm
  - Height: 26 mm
  - Mounting: top 3x M2, radius about 6.2 mm; bottom 16/19 mm pattern
- Reaction wheel: custom/new wheel installed and able to spin by hand.
- Pivot: large thin-section bearing / hubless-style pivot.
- Sensors:
  - Pivot AS5600
  - Motor AS5600
  - MPU6050 IMU

## Current Wiring Assumptions

Board serial port:

```text
COM8
```

Verified physical I2C layout (corrected after controlled motion tests on 2026-07-11):

```text
Shared bus: motor/reaction-wheel AS5600 + MPU6050
SDA = IO4
SCL = IO15

Separate bus: pivot/arm AS5600
SDA = IO19
SCL = IO18
```

AS5600 address:

```text
0x36
```

MPU6050 address:

```text
0x68
```

AS5600 5-wire connector mapping from schematic:

```text
CN10 pin 1: NC   = blue, unused
CN10 pin 2: SCL  = green
CN10 pin 3: SDA  = yellow
CN10 pin 4: GND  = black
CN10 pin 5: VCC  = red
```

Motor channel used for tests:

```text
M0 phase pins: IO32, IO33, IO25
Enable pin: IO12
Assumed supply: 12 V confirmed by multimeter at board power terminals
```

Note: the board VIN sense in earlier firmware read about `1.09 V` even when the power terminals measured 12 V. Do not use that ADC reading as proof of missing motor power until the actual voltage divider/pin is verified.

## Firmware Folder

```text
C:\Users\33505\Documents\Codex\2026-05-26\一维动量倒立摆\04_Firmware
```

PlatformIO environments currently listed in `platformio.ini`:

```text
esp32dev
i2c_scan
all_sensor_test
wheel_web_control
motor_diagnostic
wheel_soft_start
balance_foc
```

Important firmware files:

```text
src/all_sensor_test.cpp       current pure sensor test firmware
src/i2c_scan.cpp              I2C scanner
src/wheel_web_control.cpp     early open-loop velocity web controller
src/motor_diagnostic.cpp      open-loop angle diagnostic web tool
src/wheel_soft_start.cpp      open-loop angle-ramp soft-start web tool
src/balance_foc.cpp           safe serial-controlled closed-loop FOC balance test
src/Sensors.*                 sensor abstraction work
src/StateEstimator.*          early state estimation work
```

## Latest Firmware State

As of 2026-07-11, `all_sensor_test` was compiled and uploaded successfully to COM8.

It is a read-only sensor test. It does not drive the motor.

Expected serial output format:

```text
PIVOT <angle> <magnet-status> AGC=<...> MAG=<...> |
MOTOR <angle> <magnet-status> AGC=<...> MAG=<...> |
MPU A[ax ay az] RAW[...] G[gx gy gz]
```

Use this to verify:

- Pivot AS5600 angle changes when the pendulum arm rotates.
- Motor AS5600 angle changes when the motor/wheel rotates.
- MPU6050 accel and gyro change when the board/IMU is moved.
- AS5600 status should normally show `MAGNET_OK`.

### Sensor verification result (2026-07-11)

Static and hand-driven dynamic tests on COM8 passed:

- Pivot AS5600 remained `MAGNET_OK`; angle changed continuously and wrapped correctly through 0/360 degrees.
- Motor AS5600 remained `MAGNET_OK`; angle changed continuously and wrapped correctly through 0/360 degrees.
- MPU6050 communication and wake configuration passed (`WHO_AM_I=0x68`, `PWR_MGMT_1=0x01`, `PWR_MGMT_2=0x00`).
- MPU6050 accelerometer and gyroscope responded clearly to hand motion.
- No I2C communication failures were observed during the capture.

The MPU6050 is currently configured for the +/-250 deg/s gyro range. Hand motion reached the reported limit (about +/-250 deg/s), so use +/-500 or +/-1000 deg/s for later state-estimator and balancing tests if saturation occurs in normal operation.

### Sensor regression after harness extension (2026-07-11)

After the wire harness was extended, the uploaded `balance_foc` firmware reported both the pivot AS5600 and MPU6050 offline. A controlled comparison was made by uploading the previously verified read-only `all_sensor_test` firmware:

```text
MPU6050 wake: FAIL
PIVOT 0.00 COMM_FAIL ... | MOTOR 67.06 MAGNET_OK ... | MPU ... all zeros
```

This isolates the current fault to the shared pivot/IMU bus or its power/ground wiring, not to the new balance-control code. The separate motor AS5600 bus remains healthy. Inspect continuity, pin order, solder joints, shorts, and connector seating for:

```text
Shared SDA = IO4
Shared SCL = IO15
Shared sensor power and GND
```

The board is intentionally left running `all_sensor_test` (motor disabled) until the shared bus works again. Do not upload/arm `balance_foc` until both pivot and MPU readings pass.

Follow-up: after repairing/reseating the harness and obtaining a steady MPU power LED, the shared-bus scan consistently found `0x36` and `0x68` from 10-100 kHz, with `MPU WHO_AM_I=0x68`. A subsequent `all_sensor_test` run showed both AS5600 sensors as `MAGNET_OK` and valid changing MPU6050 acceleration/gyro readings.

Later, the MPU6050 through-hole wire broke again and the device stopped acknowledging while both AS5600 sensors remained healthy. Because repeated MPU wiring failures can disturb the motor AS5600 on the same IO4/IO15 bus, the balance firmware was converted to encoder-only operation on 2026-07-16. The MPU branch should remain disconnected and insulated; it is no longer required by the controller.

### Balance FOC firmware (encoder-only version uploaded)

`balance_foc` was added and compiled successfully on 2026-07-11. It uses the verified wiring rather than the stale pin values in the older `Config.h`:

```text
Motor AS5600: SDA IO4, SCL IO15
Pivot AS5600: SDA IO19, SCL IO18
M0 phases:    IO32, IO33, IO25
Motor enable: IO12
MPU6050:      disconnected/not used
```

Safety behavior:

- Motor output is disabled after boot.
- `INIT` is required to perform FOC sensor/electrical alignment; the wheel moves during this command.
- `CAL` is retained only as a compatibility command and reports that calibration is not needed.
- `ZERO` stores the hand-held upright position in RAM.
- `ARM` is accepted only near upright and with low pendulum/wheel speed.
- Motor output latches off on either AS5600 communication failure, pendulum angle beyond 25 degrees, excessive pendulum rate, or wheel speed beyond 90 rad/s.
- Initial motor voltage limit is 2.5 V and FOC alignment voltage is 1.5 V.
- `STOP` immediately disables output; `CLEAR` clears a latched fault but leaves output disabled.
- Feedback gains and direction can only be changed while stopped (`KP`, `KD`, `KW`, `SIGN`).

Pendulum rate is derived from successive pivot-AS5600 angle samples and low-pass filtered. A stationary test after upload showed about +/-3 deg/s of quantization/filter noise, safely below the 35 deg/s arming limit. Initial balance gains are deliberately conservative and are not yet validated on the physical mechanism. Do not assume the default feedback sign is correct until the first supported test.

Initial physical FOC alignment attempts on 2026-07-11 failed safely because the two AS5600 bus identities were reversed in firmware. Both 1.0 V and 1.5 V attempts returned:

```text
MOT: Align sensor.
MOT: Failed to notice movement
MOT: Init FOC failed.
FAULT: FOC alignment failed
```

The firmware latched `FAULT`, disabled the motor, and kept `Uq=0`. Pivot and MPU sensors remained valid. The next diagnostic decision depends on the physical observation during alignment:

- If the reaction wheel did not move at all, check motor power/enable and repeat an open-loop diagnostic before increasing alignment voltage.
- If it only buzzed/twitched, investigate insufficient torque, phase order, binding, or a too-heavy wheel before retrying FOC.
- If the wheel visibly rotated but FOC still reported no movement, investigate the motor AS5600 mechanical coupling/magnet and its readings during powered motion.

A powered 2.0 V sweep moved the reaction wheel visibly, but the wrongly selected IO19/IO18 encoder remained fixed. A controlled manual test then established that IO4/IO15 follows reaction-wheel rotation and IO19/IO18 follows the pivot/arm. Firmware and documentation were corrected accordingly. The next FOC alignment must use the corrected mapping before considering any voltage increase.

After correcting the mapping, a 1.5 V FOC alignment passed:

```text
MOT: sensor_direction==CW
MOT: PP check: fail - estimated pp: 6.32
MOT: Ready.
FOC alignment passed; motor disabled.
```

The estimated pole-pair count is close to the configured/nominal 7 but outside SimpleFOC's strict automatic tolerance. Keep 7 pole pairs for now and validate smooth closed-loop torque before reconsidering it.

The encoder-only firmware compiled and uploaded successfully to COM8 on 2026-07-16. Its post-upload status was `SAFE`, `pivot=1`, `motorErr=0`, `Uq=0`, with no recurring I2C errors. Upload/reset clears FOC alignment and upright zero from RAM, so `INIT` and `ZERO` must be repeated before the first supported `ARM` test.

The first encoder-only `INIT` then passed with `sensor_direction==CW`, estimated pole-pair count 6.36, both AS5600 sensors healthy, and `Uq=0` after automatic shutdown. The arm was then held at true upright and `ZERO` succeeded (`zero=1`, angle 0.00 degrees, rate 0.00 deg/s). The live state is `FOC_READY` while power remains uninterrupted, awaiting the first short supported `ARM` direction test; rerun `INIT` and `ZERO` if the ESP32 resets.

Two short supported `ARM` tests completed without sensor or safety faults and ended with automatic serial `STOP`. The first conservative test reached only 0.198 V. For the second test, runtime gains were raised to `KP=0.15`, `KD=0.006`; the arm remained near 2 degrees rather than the requested 5-6 degrees, so voltage still reached only 0.331 V. Nevertheless, the motor AS5600 proved that the reaction wheel accelerated continuously to 2.19 rad/s (about 21 rpm). Feedback direction is still not physically confirmed.

Mechanical follow-up showed that the arm can remain stationary 5.27 degrees away from the stored upright zero because the structure deforms under the top-mounted mass and contacts/binds near upright. This static-friction detent is larger than the reaction-wheel correction observed in the supported tests and makes balance-direction results invalid. Powered balance testing is paused. `STOP` was sent and runtime gains were restored to `KP=0.04`, `KD=0.003`, with `Uq=0`.

The reaction wheel was subsequently lightened, reducing structural deformation. The arm again crossed upright manually, and a new upright `ZERO` shifted the previous reference by 1.58 degrees. A supported 3-second test at about +5.9 degrees used temporary gains `KP=0.15`, `KD=0.004`, commanded 0.88-0.95 V, and accelerated the lighter wheel to 10.37 rad/s (about 99 rpm) with both AS5600 sensors healthy and no safety fault. Automatic `STOP` succeeded; temporary gains were restored to `KP=0.04`, `KD=0.003`. The arm was later observed at -5.71 degrees, but user physical feedback is still required before declaring `SIGN 1` stabilizing because the arm was hand-held during the test.

The user reported that their hand slipped during that test, so its arm-angle trajectory is invalid for determining feedback direction. A safer `KICK 1|-1` diagnostic was added, compiled, and uploaded on 2026-07-16. It applies a fixed 0.8 V torque pulse for 200 ms while the arm hangs freely at the stable bottom, logs pivot travel and wheel speed, enforces 12-degree pivot/35-rad/s wheel limits, disables output automatically, and recommends `SIGN` from the first measured pivot-motion direction. The upload reset runtime state to `SAFE`; both AS5600 sensors passed with `motorErr=0`. `INIT` is required before KICK.

Bottom-position KICK results were inconclusive but safe. At 0.8 V for 200 ms, wheel speed reached 0.69 rad/s while pivot travel peaked at only +0.088 degrees (one AS5600 count). The uploaded KICK was then increased to 2.0 V for 300 ms; after a successful FOC alignment (estimated pole pairs 6.20), wheel speed reached 2.52 rad/s but measured pivot travel remained 0.000 degrees. No sensor or safety fault occurred and `STOP` was sent. Gravity restoring torque/static friction at bottom makes this test insufficiently sensitive for determining `SIGN`; do not infer feedback direction from it or simply lengthen the pulse. Current runtime state is `FOC_READY`, `zero=0`, output disabled.

At the user's request, KICK voltage was raised to the configured closed-loop ceiling of 2.5 V for 300 ms and uploaded. Positive KICK produced wheel speed about +2.10 rad/s and pivot maximum +0.088 degrees. After the wheel settled below 0.5 rad/s, negative KICK produced wheel speed about -1.93 rad/s but the pivot again reported +0.088 degrees rather than a symmetric negative response. Therefore the single-count pivot changes are AS5600 quantization/noise, not a usable reaction-direction measurement. Both pulses stopped safely with `Uq=0`; the wheel was still coasting after the negative pulse. Raising voltage further would require increasing the global 2.5 V motor/driver limit despite having no current sensing and must not be treated as a routine KICK adjustment.

Visual mapping established that positive KICK makes the reaction wheel rotate clockwise when viewed straight at the wheel's outer face. A later positive pulse reached 2.28 rad/s in 0.3 s, about 7.6 rad/s^2 average acceleration. The user considers this too weak to move the arm; this concern is plausible for the lightened wheel, but note that reaction torque is set mainly by motor torque while wheel inertia sets acceleration and momentum capacity. Before exceeding the 2.5 V ceiling, measure phase-to-phase motor resistance because the firmware has no current sense. The next direction-mapping step is to temporarily zero the freely hanging pivot, manually move the arm clockwise from the same viewing side, and read whether pivot angle increases or decreases. A temporary bottom ZERO was not yet stored because reported wheel speed remained 1.57 rad/s during repeated settling checks.

At the user's request, a final staged upper-envelope test reused the older `wheel_soft_start` design ceiling of 6.0 V. Firmware now separates a 6.0 V diagnostic motor/driver ceiling from the unchanged 2.5 V balance-control ceiling and allows `KICKV`/`KICKMS` configuration. Results at the freely hanging bottom were:

```text
4.0 V, 200 ms: wheel 3.17 rad/s, average acceleration about 15.9 rad/s^2
6.0 V, 150 ms: wheel 2.30 rad/s, average acceleration about 15.3 rad/s^2
Pivot response: no motion beyond the recurring +0.088-degree one-count quantization noise
```

Both stages stopped safely without sensor faults. Increasing from 4 V to 6 V did not increase effective measured acceleration, indicating diminishing return/saturation or inconsistent voltage-mode FOC torque. Within the project's historical 6 V ceiling, the motor/driver/light-wheel combination did not produce measurable arm motion at bottom. Do not claim the original motor is adequate; torque margin is unverified and presently looks weak. Do not proceed to 12 V q-axis/stall testing without phase-resistance/current information. The uploaded diagnostic can command up to 6 V, while normal balance output remains capped at 2.5 V.

Work is now intentionally paused for a mechanical interference-removal pass. The user plans to sand/relieve every confirmed rotating-to-stationary contact area after a few days, then repeat free-swing and near-upright tests. Do not resume motor-voltage escalation first. Protect the PCB, motor, bearings, encoder magnets, and sensors from sanding dust; do not remove material from bearing seats or primary load paths. Prefer adding 0.2-0.5 mm controlled clearance/spacers and stiffening the support if flex causes the contact. If the arm becomes smooth through upright but the 6 V diagnostic still cannot create useful reaction, reassess motor torque/current capability or replace the motor rather than continuing PID tuning.

First upload/test sequence:

1. Put the pendulum on a stable support, keep fingers/wires clear of the reaction wheel, and be ready to remove 12 V power.
2. Upload `balance_foc` to COM8 and open a 115200-baud serial monitor.
3. With the frame restrained, send `INIT`; observe FOC alignment and confirm it reports success.
4. Hold the pendulum at the desired upright point and send `ZERO`.
5. Keep holding it near upright, send `ARM`, then release very gently.
6. If the motor drives the fall harder instead of opposing it, send `STOP`, then `SIGN -1`, re-zero if needed, and retry.
7. Tune only one gain at a time and keep the voltage/angle/wheel-speed trips enabled.

## Commands That Worked Previously

Use the Codex bundled Python/PlatformIO path when available:

```powershell
$env:PLATFORMIO_CORE_DIR='C:\Users\33505\Documents\Codex\.platformio'
$env:PLATFORMIO_SETTING_ENABLE_TELEMETRY='No'
& 'C:\Users\33505\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\Scripts\pio.exe' run -e all_sensor_test --target upload --upload-port COM8
```

Serial monitor:

```powershell
$env:PLATFORMIO_CORE_DIR='C:\Users\33505\Documents\Codex\.platformio'
$env:PLATFORMIO_SETTING_ENABLE_TELEMETRY='No'
& 'C:\Users\33505\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\Scripts\pio.exe' device monitor --port COM8 --baud 115200
```

If PlatformIO is missing in the current Codex runtime:

```powershell
& 'C:\Users\33505\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe' -m pip install platformio
```

If `pio` tries to use `C:\Users\33505\.platformio` and fails permissions, set `PLATFORMIO_CORE_DIR` explicitly as above.

## Mechanical Status

As of 2026-07-11, the arm can complete about 4 visible swings. This meets the lower edge of the mechanical target for beginning conservative motor closed-loop testing, although further friction reduction would still help balancing performance.

The wire harness was subsequently extended because it previously began pulling the arm back at about 45 degrees. Recheck free swing and confirm the extended harness remains clear of the reaction wheel and bearing before powered balance tests.

Previous/remaining issues to watch:

- Heavy wheel makes the arm deflect slightly.
- Arm or rotating sleeve can contact the bearing cover/plate.
- Current free-swing estimate was about 2 swings, which is high friction for reaction-wheel balancing.

Mechanical priorities:

1. Ensure rotating parts only load the bearing inner ring.
2. Ensure fixed cover/base only loads the bearing outer ring.
3. Avoid clamping inner and outer bearing rings together.
4. Add thin spacers/washers between rotating arm/sleeve and stationary cover if rubbing occurs.
5. Leave about 0.2-0.5 mm axial clearance where possible.
6. Improve wire routing so wires form a relaxed loop and do not rub the arm, cover, bearing, or wheel.
7. A tiny amount of Vaseline can be used as a temporary resin-safe lubricant, but it is not a substitute for clearance.
8. Avoid WD-40 around resin, PCB, motor, encoder magnets, and bearings unless there is a specific reason.

Target before serious control tuning:

```text
From about 45 degrees, the arm should swing freely for at least 4-5 visible swings.
```

## Motor Test History

The reaction wheel motor and three-phase wiring are not obviously dead.

Results:

- `motor_diagnostic` angle test could distinguish positive/negative direction.
- `+10 deg` and `-10 deg` steps moved consistently.
- Slow crawl mode worked.
- Earlier direct open-loop velocity mode mostly caused vibration because the heavy wheel could not follow the immediate electrical-speed command.

Interpretation:

- Three phase wiring and driver output are likely basically correct.
- Open-loop velocity control is too aggressive for the heavy wheel from rest.
- Open-loop angle-ramp soft start is more appropriate.
- Long-term best path is closed-loop FOC using the motor AS5600.

## Web Test Firmware

`wheel_web_control`

- Wi-Fi AP: `ProjectHubless_Wheel`
- Password: `12345678`
- Browser: `http://192.168.4.1`
- Early velocity-open-loop controller.
- It was modified to bypass the faulty VIN ADC check and assume 12 V after multimeter confirmation.

`motor_diagnostic`

- Wi-Fi AP: `ProjectHubless_MotorDiag`
- Password: `12345678`
- Browser: `http://192.168.4.1`
- Used for step/slow-crawl diagnosis.
- Confirmed that angle stepping and crawling can work.

`wheel_soft_start`

- Wi-Fi AP: `ProjectHubless_SoftStart`
- Password: `12345678`
- Browser: `http://192.168.4.1`
- Uses angle-open-loop ramp instead of immediate velocity mode.
- Suggested first settings:
  - Target speed: 10 rad/s
  - Acceleration ramp: 1.0 rad/s^2
  - Run voltage: 2.5 V
  - Boost voltage: 4.0 V

## Known Problems

1. Mechanical pivot friction has improved to about 4 visible swings; this is acceptable for initial closed-loop motor testing but remains marginal for final balancing.
2. Wire routing around the rotating arm is not finalized.
3. Board VIN sense/ADC scaling is probably wrong or on the wrong pin.
4. Open-loop wheel speed is not reliable enough for final control.
5. Closed-loop motor FOC is implemented and has aligned successfully, but the physical balance feedback direction has not yet been validated.
6. Encoder-only pendulum-rate estimation and controller gains are still early-stage.

## Next Steps

Recommended next debug session:

1. Confirm the disconnected MPU wires are individually insulated and cannot short the IO4/IO15 motor-encoder bus; recheck wheel and arm wire clearance.
2. Place the arm at its freely hanging bottom position, keep hands and wires clear, connect 12 V, restrain only the fixed frame, and run `INIT` after upload.
3. Confirm whether the arm was truly hanging freely in air during KICK or was touching a stop, frame, wire, or surface at bottom. Resolve any contact before further interpretation.
4. Do not repeat/lengthen bottom KICK solely to determine sign; gravity/static friction masked the reaction even at the configured 2.5 V ceiling, and opposite pulses both produced the same one-count pivot noise.
5. Determine the physical wheel/pivot rotation mapping visually (use a tape mark and a fixed viewing side), or use a mechanically constrained near-upright direction test with soft stops/safety tether, before selecting `SIGN`.
6. Confirm the lightened assembly still crosses upright smoothly without a deformation/contact detent and recheck free swing and wire clearance.
7. Once feedback sign is confirmed, set upright `ZERO` and perform a guarded sub-second release test at conservative gains.
8. Verify angle-trip behavior before balance tuning.

## Handoff Prompt For Future Sessions

Use this prompt when resuming in a fresh conversation:

```text
We are working on Project_Hubless_Pendulum at:
C:\Users\33505\Documents\Codex\2026-05-26\一维动量倒立摆

Read START_HERE.md and 01_Docs/Project_State.md first. Continue from the latest Next Steps. Do not assume old wiring; verify against Project_State.md. Current uploaded firmware is the encoder-only balance_foc build on COM8; it boots SAFE with both AS5600 sensors healthy and does not use MPU6050.
```
