# RC FPV V4 FINAL - OFFROAD LEVEL

Build tag: `V4_FINAL_OFFROAD_LEVEL_PRO`

## Finalized

- Set TX and RX firmware version to `4.0.0-final-offroad`.
- Set TX and RX build tag to `V4_FINAL_OFFROAD_LEVEL_PRO`.
- Preserved the low-latency video path and existing UDP ports.
- Cleaned RX project structure so the Arduino sketch name matches the PlatformIO wrapper.
- TX now opens the IMU UDP socket only after MPU6050 detection succeeds.
- RX hides IMU/OFFROAD menu items when valid IMU packets are not available.
- RX HUD stays clean when IMU is unavailable; no `IMU --` placeholder in the main overlay.
- RX Quick Menu changes between IMU and non-IMU layouts automatically.
- RX Full Menu hides OFFROAD category when IMU is unavailable.
- RX DIAG hides IMU STATUS when IMU is unavailable.
- RGB status LED remains on RX `GPIO48` using Adafruit NeoPixel.

## Protected

- Camera capture.
- JPEG encode.
- UDP video port `5000`.
- Video packet/chunk format.
- Receiver video UDP.
- Frame reassembly.
- JPEG decoder callback.
- Frame queue.
- `DROP_OLD_FRAMES`.
- `FRAME_QUEUE_SIZE`.
- ST7789 video frame draw path.

## Build Results

- TX ESP32-CAM: success.
- RX ESP32-S3: success.

## Deferred

- Long-duration 10-minute physical streaming test was not automated here.
- GitHub push/PR depends on local repository remote/auth availability.
