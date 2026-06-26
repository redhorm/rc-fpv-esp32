# CHANGELOG V4 BETA REVIEWED

## Added

- Reviewed build tag `V4_BETA_OFFROAD_IMU_REVIEWED`.
- Slow IMU retry after missing/lost MPU6050.
- Debug-gated IMU TX logs.
- Hardware-validated I2C defaults at 100 kHz.

## Changed

- IMU low-pass alpha changed to `0.20f`.
- Wire timeout changed to `10 ms`.
- Logs now distinguish IMU init, found, not found, and lost.

## Fixed

- Missing MPU no longer permanently requires reflashing; firmware retries slowly.
- IMU debug packet logs are disabled by default.

## Removed

- No yaw/compass/heading features.

## Known Limits

- MPU6050 reports accelerometer-derived pitch/roll only.
- IMU retry is deliberately slow to protect the video path.
