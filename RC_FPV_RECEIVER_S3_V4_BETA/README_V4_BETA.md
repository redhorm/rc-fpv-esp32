# RC FPV V4 FINAL - OFFROAD LEVEL

Receiver firmware for the V4 Final OFFROAD LEVEL build.

Build tag: `V4_FINAL_OFFROAD_LEVEL_PRO`

## What It Adds

- Persistent OFFROAD LEVEL view for MPU6050 pitch/roll.
- Quick Menu on long BOOT/GPIO0 press.
- Full Pit Stop Menu on double click.
- Zero Level offset saved on receiver.
- Mount Setup for physical IMU/camera orientation correction.
- IMU Status diagnostic screen.
- IMU HUD toggle and TILT warning toggle.
- Premium anti-flicker OFFROAD graphics with separate roll and pitch panels.
- Receiver onboard RGB status LED.

The receiver video path remains unchanged: UDP video `5000`, reassembly, one-frame queue, JPEGDEC, and ST7789 frame drawing are not part of the IMU path.

## Button Map

Normal view:

```text
SHORT  -> FAST / QUALITY
LONG   -> Quick Menu
DOUBLE -> Pit Stop Menu
VERY LONG -> Safe Restore
```

Menus:

```text
SHORT  -> next item
LONG   -> select
DOUBLE -> back / exit
TIMEOUT 5s -> exit
```

OFFROAD LEVEL view:

```text
LONG   -> Zero Level
DOUBLE -> back to previous menu
VERY LONG -> Safe Restore
```

OFFROAD LEVEL does not use the normal menu timeout.

## Quick Menu

- `OFFROAD LEVEL`
- `ZERO LEVEL`
- `IMU HUD`
- `QUALITY`
- `LED`
- `BACK`

## Pit Stop Menu

Premium Refined structure:

- `DRIVE`
- `OFFROAD`
- `DISPLAY`
- `DIAG`
- `SYSTEM`
- `BACK`

OFFROAD:

- `OFFROAD LEVEL`
- `ZERO LEVEL`
- `MOUNT SETUP`
- `IMU HUD ON/OFF`
- `TILT WARN ON/OFF`
- `BACK`

MOUNT SETUP:

- `NORMAL`
- `ROTATE 180`
- `SWAP AXES`
- `INVERT ROLL`
- `INVERT PITCH`
- `BACK`

DIAG:

- `LINK BADGE ON/OFF`
- `SESSION REPORT`
- `RESET SESSION`
- `IMU STATUS`
- `BACK`

SYSTEM:

- `SAFE RESTORE`
- `RESET SESSION`
- `BACK`

## OFFROAD LEVEL

OFFROAD LEVEL is a dedicated view, not a temporary menu page. It stays open until the user leaves with double click.

Roll and pitch are displayed differently:

- Roll uses a front vehicle view and rotates around the longitudinal axis.
- Pitch uses a side vehicle view and rotates around the wheel/transverse axis.

The static background is drawn once. Dynamic panels update at most every `200 ms` and only when values change enough.

MPU6050 is not a compass. This firmware does not implement yaw, heading, north, south, east, or west.

## Zero Level

`ZERO LEVEL` saves the current corrected roll/pitch as the zero reference:

```text
displayRoll = correctedRoll - zeroRoll
displayPitch = correctedPitch - zeroPitch
```

If IMU data is not ready, no NVS write is made and the UI shows `IMU NOT READY`.

## Config

Main flags in `arduino/RC_FPV_RECEIVER_S3/config.h`:

```cpp
#define FW_VERSION "4.0.0-final-offroad"
#define ENABLE_V4_IMU_HUD 1
#define ENABLE_RGB_STATUS_LED 1
#define RGB_STATUS_PIN 48
#define IMU_UDP_PORT 5002
#define IMU_PACKET_TIMEOUT_MS 1000
#define IMU_HUD_UPDATE_MS 200
#define IMU_DRAW_FULL_UPDATE_MS 200
#define IMU_DRAW_MIN_DELTA_DEG10 2
#define IMU_SMOOTH_ALPHA 0.18f
#define ENABLE_DEBUG_IMU_LOGS 0
#define ENABLE_DEBUG_MENU_LOGS 0
#define ENABLE_DEBUG_UI_LOGS 0
```

Set `ENABLE_V4_IMU_HUD` to `0` for rollback-style behavior with no IMU socket and no IMU overlay.

## RGB Status LED

The receiver onboard RGB LED is updated at link-metric rate, not per frame:

- green: video/link OK
- orange: weak video/link
- red: signal lost / no video

Default pin is `GPIO48`; change `RGB_STATUS_PIN` if the mounted receiver module uses a different RGB LED pin.

## NVS Keys

- `imu_hud_en`
- `imu_tilt_en`
- `imu_zr`
- `imu_zp`
- `imu_mount`
- `imu_swap`
- `imu_inv_r`
- `imu_inv_p`

Continuous roll/pitch values are never saved.

## Flash

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V4_BETA"
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbmodem14101
```

## Rollback

Flash `RC_FPV_RECEIVER_S3_V3 `, or set:

```cpp
#define ENABLE_V4_IMU_HUD 0
```
