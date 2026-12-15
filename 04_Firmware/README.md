# Project Hubless Pendulum Firmware

This firmware is currently in the sensing and state-estimation phase. Motor output
is intentionally disabled until the assembled mechanism, sensor directions, safety
limits, and control gains have been verified.

## Wiring

> **V3 (current):** see [01_Docs/Wiring_Guide.md](../01_Docs/Wiring_Guide.md). Motor AS5600 on
> Encoder_0 (SDA IO19 / SCL IO18), pivot AS5600 on Encoder_1 (SDA IO23 / SCL IO5),
> M0 phases IO32/33/25, enable IO12, no MPU6050. The table below is the old
> sensing-only `main.cpp` (`Config.h`) layout and is kept for reference only.

| Device | Signal | DengFOC V4 / ESP32 Pin |
| --- | --- | --- |
| Pivot AS5600 | `3V3` | `3V3` |
| Pivot AS5600 | `GND` | `GND` |
| Pivot AS5600 | `SDA` | `IO23` |
| Pivot AS5600 | `SCL` | `IO5` |
| MPU6050 | `VCC` | `3V3` |
| MPU6050 | `GND` | `GND` |
| MPU6050 | `SDA` | `IO4` |
| MPU6050 | `SCL` | `IO15` |

## Serial Commands

| Command | Purpose |
| --- | --- |
| `HELP` | Show command list |
| `STATUS` | Show sensor, magnet, zero, angle, and rate status |
| `ZERO` | Set the current pivot angle as zero |
| `CAL_GYRO` | Calibrate MPU6050 gyro bias while completely still |
| `STREAM ON` | Enable 20 Hz CSV telemetry |
| `STREAM OFF` | Disable telemetry |

## System Modes

- `FAULT`: AS5600 or MPU6050 communication failed.
- `WAITING`: Both sensors communicate, but the AS5600 magnet is not valid.
- `READY`: Both sensors communicate and AS5600 reports a valid magnet.

`READY` currently means that sensing is ready. It does not enable the motor.

## Telemetry Format

```text
DATA,time_ms,mode,angle_deg,rate_dps,gx,gy,gz,magnitude,agc,magnet
```

The pivot angle comes from the AS5600. The pivot angular rate is calculated from
the AS5600 angle difference and low-pass filtered. MPU6050 gyro axes are reported
separately until the final IMU mounting orientation is known.

## Assembly Bring-Up Procedure

1. Connect USB Type-C only; leave the 12 V motor supply disconnected.
2. Confirm `STATUS` reports both sensors as `OK`.
3. Adjust the pivot magnet until the magnet status is `MD_OK`.
4. Hold the completed arm at its desired upright position and send `ZERO`.
5. Keep the arm completely still and send `CAL_GYRO`.
6. Move the arm slowly through its range and verify angle sign, wrap handling, and
   angular-rate response.
7. Record mass, center-of-mass distance, and reaction-wheel inertia before adding
   PID or LQR motor control.

## Three-mode firmware (env `momentum`)

Rail cart + reaction wheel, modes A / B / C. Control core in `lib/MomentumCore`
(host-tested in `test/host/test_core.cpp`), hardware glue in
`src/momentum_main.cpp`. Pinned to `espressif32@6.9.0` because the bundled
SimpleFOC 2.3.3 does not build on Arduino-ESP32 3.x. Wiring, commands and the
bring-up order: `01_Docs/Rail_Interface.md`.
