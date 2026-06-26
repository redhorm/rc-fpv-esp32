# RC FPV RECEIVER V3

Receiver ESP32-S3 V3 basato sulla V2 funzionante.

Il percorso video resta invariato:

`UDP video chunks -> reassembly latest frame -> queue frame 1 -> JPEGDEC -> ST7789`

Le funzioni V3 girano fuori dal percorso critico video.

## Cosa cambia da V2

- Control plane affidabile separato su porta `5001`.
- ACK/retry leggero per comandi, massimo 2 retry.
- Telemetria link e heartbeat con PING/PONG.
- RTT control plane e RSSI in overlay.
- Preset display/montaggio persistiti in NVS.
- Last-known-good con rollback automatico.

## Flag V3

In `arduino/RC_FPV_RECEIVER_S3/config.h`:

- `ENABLE_V3_RELIABLE_CONTROL`
- `ENABLE_V3_TELEMETRY`
- `ENABLE_V3_SENSOR_PROFILES`
- `ENABLE_V3_VIEW_PROFILES`
- `ENABLE_V3_LAST_KNOWN_GOOD`

Se disattivati, il video UDP base continua a funzionare.

## Comandi BOOT/GPIO0

In vista normale:

- pressione breve: cambia `FAST / QUALITY`;
- pressione lunga: toggle LED camera.
- doppio click: apre il `PIT STOP MENU`;
- pressione molto lunga: Safe Restore immediato.

Nel `PIT STOP MENU`:

- pressione breve: voce successiva;
- pressione lunga: seleziona/conferma;
- doppio click: esce;
- timeout 5 secondi: chiude automaticamente.

## Pit Stop Menu

Menu premium minimal integrato nel receiver:

- `QUALITY`
- `IMAGE`
- `HUD`
- `VIEW`
- `LED`
- `SAFE RESTORE`
- `EXIT`

Il menu è una schermata temporanea non bloccante. Durante il menu la queue video viene drenata, ma il decoder/display non ridisegna sopra la UI del menu.

## Overlay

HUD premium minimale:

- `LIVE`
- `RC FPV CAMERA`
- `FPS`
- `Q:FAST / Q:QUALITY`
- `RSSI`
- `RTT`
- `ERR`
- `LED`

Aggiornamento massimo ogni 1000 ms e solo sulle celle cambiate.

## Display profile

Persistiti in namespace NVS `fpv_rx`:

- `rot`
- `fit`
- `hud`
- `lkg_qmode`
- `lkg_hud`

La V3 non introduce scaling pesante: crop/fit restano semplici e sicuri.

## Last-known-good

Dopo un cambio qualità/HUD il receiver entra in probation per 5 secondi.

Se FPS o link peggiorano oltre soglia, il receiver:

- ripristina known-good locale;
- invia `CMD_RESTORE_LKG` alla camera;
- continua il video senza blocchi.

## Build

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V3"
~/.platformio/penv/bin/pio run
```

## Upload V3

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V3"
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbmodem14101
```

## Rollback a V2

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V2"
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbmodem14101
```
