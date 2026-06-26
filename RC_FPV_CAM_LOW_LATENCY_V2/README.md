# RC FPV CAM LOW LATENCY V2

Firmware ESP32-CAM UDP low-latency separato dalla V1 stabile.

La V2 usa Wi-Fi AP `RC_FPV_CAM`, cattura JPEG QVGA e invia frame via UDP al receiver ESP32-S3. Non usa web server, microSD, ACK, ritrasmissioni o funzioni non real-time.

## Differenza con V1

- V1 resta la versione stabile MJPEG/HTTP recuperabile.
- V2 usa UDP diretto per ridurre latenza e scarta i frame non utili lato receiver.

## Modalità finali

- `FAST`: QVGA, JPEG quality 20, consigliata.
- `QUALITY`: QVGA, JPEG quality 14, più pulita ma leggermente più pesante.

`TURBO/QQVGA` non è più selezionabile dall'utente nella build finale perché non riempiva bene il display senza scaling software o compromessi grafici.

## Controlli runtime

La camera ascolta comandi UDP leggeri sulla porta `5001`:

- cambio qualità `FAST/QUALITY`;
- LED flash GPIO4 `ON/OFF`.

La scelta viene salvata in Preferences/NVS solo quando cambia davvero.

## Build

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_CAM_LOW_LATENCY_V2"
~/.platformio/penv/bin/pio run
```

## Flash

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_CAM_LOW_LATENCY_V2"
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbserial-1420
```

## Rollback

Per tornare alla V1 camera:

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_CAM_LOW_LATENCY"
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbserial-1420
```

## Note

- La microSD non viene inizializzata per non aggiungere carico o possibili blocchi.
- I log sono limitati a boot, Wi-Fi, cambio qualità/LED e statistiche ogni 5 secondi.
- Il protocollo UDP video resta su porta `5000`, pacchetti max 1200 byte.
