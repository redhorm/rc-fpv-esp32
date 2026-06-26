# RC FPV CAMERA V3 UDP

Camera ESP32-CAM V3 basata sulla V2 funzionante.

Il percorso video resta invariato:

`camera capture -> JPEG -> UDP video chunks -> receiver`

La V3 aggiunge solo un control plane separato e leggero sulla porta `5001`. Il video UDP resta fire-and-forget sulla porta `5000`.

## Cosa cambia da V2

- Control plane V3 con header compatto `CtrlHdr`.
- ACK/retry solo sui comandi, mai sul video.
- Telemetria camera ogni 1000 ms.
- Preset immagine sensore runtime.
- Last-known-good camera per qualità e profilo immagine.

## Flag V3

In `src/config.h`:

- `ENABLE_V3_RELIABLE_CONTROL`
- `ENABLE_V3_TELEMETRY`
- `ENABLE_V3_SENSOR_PROFILES`
- `ENABLE_V3_LAST_KNOWN_GOOD`

Disattivando questi flag il video UDP base resta operativo.

## Control plane

File protocollo:

- `src/ctrl_protocol.h`

Tipi supportati:

- `CMD`
- `ACK`
- `HELLO`
- `TEL`
- `PING`
- `PONG`

Comandi supportati:

- `CMD_SET_QMODE`
- `CMD_SET_LED`
- `CMD_SET_SENSOR_PROFILE`
- `CMD_RESTORE_LKG`

## Telemetria

La camera invia ogni secondo:

- frame trasmessi;
- chunk trasmessi;
- drop camera;
- FPS;
- qualità attiva;
- LED;
- profilo immagine;
- uptime.

## Preset immagine

Preset disponibili:

- `DEFAULT`
- `DAY`
- `INDOOR`
- `NIGHT`
- `SETUP`

Sono applicati con setter sicuri del sensore, senza reboot camera.

## Build

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_CAM_LOW_LATENCY_V3"
~/.platformio/penv/bin/pio run
```

## Upload V3

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_CAM_LOW_LATENCY_V3"
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbserial-1420
```

## Rollback a V2

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_CAM_LOW_LATENCY_V2"
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbserial-1420
```
