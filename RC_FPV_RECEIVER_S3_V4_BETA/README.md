# RC FPV RECEIVER S3 V4 BETA

Receiver ESP32-S3 V4 Beta basato sulla V3.1 Final, con telemetria IMU su porta separata.

Il percorso video resta invariato:

`UDP video chunks -> reassembly latest frame -> queue frame 1 -> JPEGDEC -> ST7789`

La telemetria IMU usa UDP `5002` e non entra nei pacchetti video.

Vedi `README_V4_BETA.md` per cablaggio MPU6050, formato pacchetto, menu, disabilitazione e rollback.

## Build

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V4_BETA"
~/.platformio/penv/bin/pio run
```

## Upload

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V4_BETA"
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbmodem14101
```

## Rollback V3.1

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V3 "
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbmodem14101
```
