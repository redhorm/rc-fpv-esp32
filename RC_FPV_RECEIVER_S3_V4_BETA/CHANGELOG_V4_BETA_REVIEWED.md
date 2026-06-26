# CHANGELOG V4 BETA REVIEWED

## Added

- Reviewed build tag `V4_BETA_OFFROAD_IMU_REVIEWED`.
- Quick Menu on long BOOT/GPIO0 press.
- OFFROAD menu page.
- OFFROAD LEVEL screen.
- ZERO LEVEL offset save.
- IMU STATUS diagnostic screen.
- TILT WARN ON/OFF.
- Debug flags for IMU/menu/UI logs.

## Changed

- Double click from normal view opens full Pit Stop Menu.
- Double click inside subpages goes back instead of always exiting.
- IMU HUD remains lightweight and update-limited.

## Fixed

- IMU packet Hz is tracked on receiver.
- NVS keys are short and stable: `imu_zr`, `imu_zp`, `imu_hud_en`, `imu_tilt_en`.

## Removed

- No compass/yaw language.
- No continuous IMU value persistence.

## Known Limits

- Full category menu was kept close to the proven V3.1 menu to avoid risky rewrites.
- RGB status LED was not added because no verified RGB LED path exists in this receiver build.
