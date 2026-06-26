# RC FPV V4 FINAL - OFFROAD LEVEL

Camera firmware for the V4 Final OFFROAD LEVEL IMU telemetry build.

Build tag: `V4_FINAL_OFFROAD_LEVEL_PRO`

## What It Adds

- MPU6050 pitch/roll telemetry.
- Separate IMU UDP telemetry on port `5002`.
- Conservative I2C autoprobe for the wiring used during hardware bring-up.
- Slow retry if IMU is missing or temporarily lost.
- No yaw, no compass, no heading.

The video path is unchanged: camera capture, JPEG encode, UDP video chunks on port `5000`, and control on port `5001` stay separate from IMU telemetry. Premium Refined changes are receiver UI/view changes plus this build tag.

## Wiring

Validated wiring:

```text
MPU6050 VCC -> ESP32-CAM 3.3V
MPU6050 GND -> ESP32-CAM GND
MPU6050 SDA -> ESP32-CAM GPIO15
MPU6050 SCL -> ESP32-CAM GPIO14
```

Leave disconnected:

```text
AD0
XDA
XCL
INT
```

`AD0 -> GND` was not needed on the tested module.

## Config

Main flags in `src/config.h`:

```cpp
#define FW_VERSION "4.0.0-final-offroad"
#define ENABLE_V4_IMU_TELEMETRY 1
#define IMU_UDP_PORT 5002
#define IMU_SAMPLE_MS 100
#define IMU_SEND_MS 100
#define IMU_I2C_SDA 15
#define IMU_I2C_SCL 14
#define IMU_I2C_HZ 100000
#define IMU_WIRE_TIMEOUT_MS 10
#define IMU_LOW_PASS_ALPHA 0.20f
```

Set `ENABLE_V4_IMU_TELEMETRY` to `0` for rollback-style behavior with no IMU socket and no I2C reads.

## Packet

```cpp
struct ImuPacket {
  uint32_t magic;      // 0x494D5531
  uint8_t version;     // 1
  uint8_t flags;
  int16_t rollDeg10;
  int16_t pitchDeg10;
  int16_t tempDeg10;
  uint16_t seq;
  uint32_t uptimeMs;
};
```

Packet size: 18 bytes.

## Logs

Expected:

```text
[IMU] init sda=15 scl=14
[IMU] found addr=0x68 sda=15 scl=14
[PERF] FAST fps=18 tx=... drop=... err=... imu=on imuHz=9
```

TX packet logs are behind `ENABLE_DEBUG_IMU_LOGS` and are off by default.

## Flash

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_CAM_LOW_LATENCY_V4_BETA"
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbserial-1420
```

## Rollback

Flash `RC_FPV_CAM_LOW_LATENCY_V3`, or set:

```cpp
#define ENABLE_V4_IMU_TELEMETRY 0
```
