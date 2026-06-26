# RC FPV V4 FINAL - OFFROAD LEVEL

Build tag: `V4_FINAL_OFFROAD_LEVEL_PRO`

Firmware:

- TX ESP32-CAM: `4.0.0-final-offroad`
- RX ESP32-S3: `4.0.0-final-offroad`

## Overview

Final V4 release for low-latency RC FPV with optional MPU6050 offroad inclinometer telemetry.

The video path remains protected: camera capture, JPEG encode, UDP video `5000`, video chunking, receiver reassembly, one-frame queue, JPEG decode, and ST7789 frame draw are unchanged.

## MPU6050 Fallback

If the MPU6050 is not detected on TX:

- TX logs `[IMU] not found, disabled` once.
- TX does not send IMU packets.
- RX behaves like a clean non-IMU FPV build.
- OFFROAD LEVEL, ZERO LEVEL, MOUNT SETUP, IMU HUD, and IMU STATUS are hidden from normal menus.
- Video, quality switching, display, diagnostics, and RGB status LED continue normally.

If valid IMU packets arrive:

- RX enables compact roll/pitch HUD.
- OFFROAD LEVEL becomes available.
- ZERO LEVEL and MOUNT SETUP are available.
- TILT warning uses roll/pitch thresholds.

## Wiring

Validated MPU6050 wiring on TX ESP32-CAM:

```text
VCC -> 3.3V
GND -> GND
SDA -> GPIO15
SCL -> GPIO14
```

Leave `AD0`, `XDA`, `XCL`, and `INT` disconnected unless the hardware requires otherwise.

## Ports

```text
UDP video: 5000
Control:   5001
IMU UDP:   5002
```

## Button Map

Normal view:

```text
SHORT     FAST / QUALITY
LONG      Quick Menu
DOUBLE    Full Menu
VERY LONG Safe Restore
```

OFFROAD LEVEL:

```text
LONG      Zero Level
DOUBLE    Back
VERY LONG Safe Restore
```

## Menus

Quick Menu with IMU:

- OFFROAD LEVEL
- ZERO LEVEL
- IMU HUD
- QUALITY
- LED
- BACK

Quick Menu without IMU:

- QUALITY
- LED
- DISPLAY
- DIAG
- BACK

Full Menu:

- DRIVE
- OFFROAD, only when IMU is available
- DISPLAY
- DIAG
- SYSTEM
- BACK

## Zero Level

ZERO LEVEL stores the current corrected orientation as neutral:

```text
displayRoll = correctedRoll - zeroRoll
displayPitch = correctedPitch - zeroPitch
```

NVS keys:

- `imu_zr`
- `imu_zp`

Writes use save-on-change.

## Mount Setup

MOUNT SETUP allows physical camera/MPU orientation correction without recompiling:

- NORMAL
- ROTATE 180
- SWAP AXES
- INVERT ROLL
- INVERT PITCH

NVS keys:

- `imu_mount`
- `imu_swap`
- `imu_inv_r`
- `imu_inv_p`

## RGB Status LED

RX onboard RGB LED on `GPIO48`:

- green: video/link OK
- orange: weak video/link
- red: signal lost/no video

## Rollback

Flash the V3 folders:

- `RC_FPV_CAM_LOW_LATENCY_V3`
- `RC_FPV_RECEIVER_S3_V3`

Or disable feature flags in V4:

```cpp
#define ENABLE_V4_IMU_TELEMETRY 0
#define ENABLE_V4_IMU_HUD 0
```

## Build

TX:

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_CAM_LOW_LATENCY_V4_BETA"
~/.platformio/penv/bin/pio run
```

RX:

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V4_BETA"
~/.platformio/penv/bin/pio run
```
