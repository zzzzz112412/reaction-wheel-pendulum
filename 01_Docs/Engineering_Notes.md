# Project_Hubless_Pendulum Engineering Notes

## Project Overview

Project_Hubless_Pendulum is a single-axis reaction wheel self-balancing robot driven by an ESP32. The system uses a brushless gimbal motor as the reaction wheel actuator, an IMU for attitude estimation, and closed-loop control to stabilize the pendulum around the upright equilibrium.

### Objectives

- Build a mechanically compact hubless pendulum platform.
- Implement reliable angle estimation on ESP32.
- Develop and compare PID and LQR control strategies.
- Maintain traceable engineering notes for mechanical, electrical, firmware, and tuning decisions.

### Initial Architecture

- Controller: ESP32 development board
- Actuator: 2804 brushless gimbal motor
- Pivot: 6810 thin-section bearing, 50 mm inner diameter
- Sensor: IMU, to be selected
- Motor driver: BLDC driver, to be selected
- Power: Battery and regulator architecture, to be selected

### Visual Reference

Reference image placeholder:

![Project_Hubless_Pendulum concept reference](assets/concept_reference.png)

Save the provided concept render as:

```text
01_Docs/assets/concept_reference.png
```

The generation prompt is archived in:

```text
01_Docs/assets/concept_reference_prompt.md
01_Docs/assets/concept_reference_prompt.txt
```

Design cues from the reference:

- Clamp-style base for benchtop testing and repeatable mounting.
- G-clamp screw hardware should sit below the tabletop and press upward against the underside of the wood, not on the front vertical face of the bench.
- Large thin-section bearing at the pivot to emphasize the hubless visual structure.
- Compact controller/electronics package routed through the bearing center.
- Angled arm from pivot to reaction wheel to keep the wheel mass above the bearing axis.
- The arm terminates in the reaction flywheel assembly; the flywheel hub is physically at the arm tip, not separated from the arm.
- Exposed wiring should be strain-relieved and kept clear of the rotating arm.
- Reaction wheel assembly should include enough radial clearance for safe spin-up and fault testing.

## Mathematical Models

### Coordinate Definitions

- `theta`: pendulum body angle relative to the upright equilibrium
- `theta_dot`: pendulum angular velocity
- `phi`: reaction wheel angle relative to body
- `phi_dot`: reaction wheel angular velocity
- `tau`: motor torque applied between body and reaction wheel

### Physical Parameters

| Symbol | Description | Unit | Value |
| --- | --- | --- | --- |
| `m_b` | Pendulum body mass | kg | TBD |
| `m_w` | Reaction wheel mass | kg | TBD |
| `L` | Distance from pivot to body center of mass | m | TBD |
| `R` | Reaction wheel outer radius | m | TBD |
| `I_b` | Pendulum body moment of inertia about pivot | kg m^2 | TBD |
| `I_w` | Reaction wheel moment of inertia | kg m^2 | TBD |
| `g` | Gravitational acceleration | m/s^2 | 9.81 |

### Mechanical Clearance Constraint

Placeholder constraint:

```text
H > L + R + 30 mm clearance
```

Use this section to document the exact definition of `H`, `L`, and `R` once the CAD datum scheme is fixed.

### State-Space Model

State vector placeholder:

```text
x = [theta, theta_dot, phi_dot]^T
u = tau
```

Linearized model near the upright equilibrium:

```text
x_dot = A x + B u
y = C x + D u
```

Model matrices are TBD after measuring mass properties and selecting the motor and wheel geometry.

## Electronics Bring-Up Log

### 2026-06-04 - ESP32, AS5600, and MPU6050 Bench Tests

#### Current Safe Test Configuration

- Power source: USB Type-C only.
- Do not connect the `12V/24V` motor supply during sensor bring-up.
- Do not connect the brushless motor or reaction wheel until sensor wiring is mechanically reliable.
- Current upload port: `COM7`.
- Serial monitor baud rate: `115200`.

#### ESP32 Serial Upload Test

- Status: Passed.
- Upload through PlatformIO to `COM7` works.
- Serial output at `115200` is stable.
- Board successfully ran heartbeat, I2C scan, AS5600, MPU6050, and dual-sensor test firmware.

#### AS5600 Magnetic Encoder

- Status: Passed for I2C communication and angle read path.
- I2C address: `0x36`.
- Confirmed wiring:

| AS5600 Signal | ESP32/Main Board Pin |
| --- | --- |
| `VCC / 3V3` | `3V3` |
| `GND` | `GND` |
| `SDA` | `IO23` |
| `SCL` | `IO5` |

- Test result:
  - I2C scan found `0x36` repeatedly.
  - Angle read firmware returned valid AS5600 registers.
  - Without a magnet or with the magnet too far away, status reports `ML-too-far`.
  - With the supplied magnet close to the sensor, status can reach `MD`.
- Notes:
  - The supplied magnet appears weak or distance-sensitive; it may need to sit very close to the sensor.
  - For final mechanical assembly, consider a known-good diametric magnet, approximately `6 mm x 2 mm` or `6 mm x 3 mm`, if the supplied magnet cannot maintain `MD` at the designed air gap.

#### MPU6050 / GY-521 IMU

- Status: Passed when tested alone; unreliable in current temporary dual-sensor wiring.
- I2C address: `0x68`.
- Confirmed single-sensor wiring:

| MPU6050 Signal | ESP32/Main Board Pin |
| --- | --- |
| `VCC` | `3V3` |
| `GND` | `GND` |
| `SDA` | `IO4` |
| `SCL` | `IO15` |

- Single-sensor test result:
  - I2C scan found `0x68`.
  - `MPU6050 wake OK`.
  - Accel/gyro/pitch/roll serial output was produced.
- Dual-sensor test result:
  - AS5600 stayed online.
  - MPU6050 probe/read became unreliable.
  - Later output showed `accel=0.00,0.00,0.00` and `gyro=0.0,0.0,0.0`, which is not physically valid for a stationary IMU.
- Likely cause:
  - Temporary taped wiring/contact resistance/intermittent connection.
  - The MPU6050 module itself is likely OK because it passed the single-sensor test.

#### Wiring Improvements Needed Before Next Session

- Avoid bare twisted/taped signal wiring for IMU testing.
- Recommended short-term fix: female-to-female Dupont jumpers plus separate insulation on each exposed joint.
- Recommended medium-term fix: JST-to-Dupont adapter matching the main board connector pitch.
- Recommended long-term fix: solder 2.54 mm headers or a dedicated harness with heat-shrink strain relief.
- Re-test MPU6050 after improving the `VCC`, `GND`, `SDA`, and `SCL` connections.

### 2026-06-05 - DengFOC V4 M0 Open-Loop Motor Test

#### Test Configuration

- Motor driver: DengFOC V4 dual BLDC board.
- Motor output under test: `M0`.
- Motor wiring: three motor phase wires connected to `M0 A/B/C`.
- Flywheel: not installed during this test.
- Main motor supply: external `12V` supply connected to the board `12-24V + / -` terminal.
- USB Type-C was connected first; motor supply was connected after firmware upload and serial monitor confirmation.

#### Firmware Configuration

- Test firmware: `M0 motor smoke-free test`.
- Motor pole pairs: `7`.
- M0 PWM pins from vendor examples:

| Signal | ESP32 Pin |
| --- | --- |
| `M0 PWM A` | `IO32` |
| `M0 PWM B` | `IO33` |
| `M0 PWM C` | `IO25` |
| `Motor Enable` | `IO12` |
| `VIN Sense` | `IO13` |

- Serial commands used:

```text
VIN
V1 / V2 / V3
SLOW
FAST
DIR
GO
STOP
```

#### Result

- Status: Passed.
- Initial `V1` attempt produced only a short vibration, indicating the driver was energizing the motor but the open-loop startup torque was marginal.
- After adding adjustable voltage-limit commands, `V1`, `V2`, and `V3` all produced normal rotation.
- Direction reversal with `DIR` was normal.
- Short repeated tests did not reveal abnormal behavior.

#### Notes

- `V1`, `V2`, and `V3` change voltage/torque headroom, not target speed. Similar observed speed across these modes is expected when the target velocity command is unchanged.
- Keep the flywheel off until the motor mount, shaft adapter, and wiring strain relief are mechanically secure.
- Next recommended step: verify motor mounting direction, flywheel attachment, and clearance before any loaded spin test.

### 2026-06-09 - Sensing and State-Estimation Firmware Skeleton

- Status: Implemented and compiled successfully.
- Motor output is intentionally disabled.
- Firmware modules:
  - `Config.h`: board pins, sensor rates, and filter constants.
  - `Sensors.*`: AS5600 and MPU6050 drivers plus gyro-bias calibration.
  - `StateEstimator.*`: AS5600 angle unwrapping, zero offset, and filtered angular rate.
  - `main.cpp`: safety state machine, serial commands, and CSV telemetry.
- System modes:
  - `FAULT`: sensor communication failure.
  - `WAITING`: sensors communicate but AS5600 magnet is not valid.
  - `READY`: both sensors communicate and AS5600 magnet is valid.
- Serial commands:

```text
HELP
STATUS
ZERO
CAL_GYRO
STREAM ON
STREAM OFF
```

- The MPU6050 axes are reported separately until the final physical mounting
  orientation is known.
- Next software step after mechanical assembly:
  1. Verify AS5600 direction and set upright zero.
  2. Determine which MPU6050 gyro axis aligns with pendulum rotation.
  3. Measure stationary noise and choose filtering.
  4. Record physical parameters.
  5. Add a motor safety layer and begin low-authority PID tests.

#### Next Resume Checklist

1. Keep motor supply disconnected.
2. Reconnect AS5600 on `SDA=IO23`, `SCL=IO5`.
3. Reconnect MPU6050 on `SDA=IO4`, `SCL=IO15` using better wiring.
4. Upload/read dual-sensor test firmware.
5. Confirm:

```text
AS5600 probe: OK
MPU6050 probe: OK
AS5600 angle changes with magnet
MPU pitch/roll changes when IMU is tilted
```

6. After stable dual-sensor readings, perform MPU6050 stationary gyro bias calibration.

## LQR/PID Tuning Logs

### PID Tuning Log

| Date | Firmware Commit/Version | Kp | Ki | Kd | Filter Settings | Result | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| TBD | TBD | TBD | TBD | TBD | TBD | TBD | Initial placeholder |

### LQR Tuning Log

| Date | Firmware Commit/Version | Q Matrix | R Matrix | Sample Time | Result | Notes |
| --- | --- | --- | --- | --- | --- | --- |
| TBD | TBD | TBD | TBD | TBD | TBD | Initial placeholder |

### Test Conditions

- Battery voltage: TBD
- Wheel installed: TBD
- IMU mounting orientation: TBD
- Control loop frequency: TBD
- Safety limits: TBD
