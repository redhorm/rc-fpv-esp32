# RC FPV V4 OFFROAD LEVEL - PREMIUM REFINED

Build tag: `V4_OFFROAD_LEVEL_PREMIUM_REFINED`

## Changed

- OFFROAD LEVEL is now a persistent view and no longer exits through the normal menu timeout.
- Double click in OFFROAD LEVEL returns to the previous menu context.
- Long press in OFFROAD LEVEL performs a quick Zero Level.
- Full menu was simplified into premium categories: DRIVE, OFFROAD, DISPLAY, DIAG, SYSTEM, BACK.
- Quick Menu now prioritizes OFFROAD LEVEL and ZERO LEVEL.
- Pitch visualization now rotates the side vehicle around its center/axle instead of translating vertically.
- Roll visualization uses a front vehicle view with realistic axis rotation.
- OFFROAD static background is drawn once; only dynamic panel areas are refreshed.
- Zero Level refuses to save when IMU data is not ready.
- Mount Setup persists orientation correction with `imu_mount`, `imu_swap`, `imu_inv_r`, and `imu_inv_p`.
- Added simple receiver onboard RGB status LED: green video OK, orange weak signal, red signal lost.

## Unchanged

- UDP video port `5000`.
- Control port `5001`.
- IMU port `5002`.
- Receiver reassembly, frame queue, JPEG decoder, and ST7789 frame draw path.
- Camera capture, JPEG encode, and UDP video chunk path.

## Deferred

- Full RGB status LED behavior was not added because there is no verified RGB LED hardware path in this receiver firmware.
- Full value-picker framework was not introduced to avoid a risky menu rewrite after a working hardware validation.
