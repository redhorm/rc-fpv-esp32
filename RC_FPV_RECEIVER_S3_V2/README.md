# RC FPV RECEIVER S3 V2

Receiver FPV standalone per ESP32-S3 con display ST7789 240x240.

Riceve lo stream UDP della ESP32-CAM V2, ricostruisce solo il frame più recente, decodifica JPEG e mostra il video sul display con HUD leggero anti-flicker.

## Differenza con V1

- V1 resta la versione stabile recuperabile.
- V2 usa UDP diretto invece di MJPEG/HTTP per ridurre la latenza.
- La queue frame resta massimo 1: se arriva un frame più nuovo, quello vecchio viene scartato.

## Modalità finali

- `FAST`: modalità consigliata, bassa latenza.
- `QUALITY`: qualità immagine migliore.

`TURBO/QQVGA` è stato tolto dalla rotazione utente perché produceva un video piccolo/brutto sul 240x240. Meglio due modalità pulite che tre modalità incoerenti.

## Comandi

Sul tasto BOOT/GPIO0 del receiver:

- pressione breve: cambia `FAST` / `QUALITY`;
- pressione lunga: accende/spegne il LED flash della ESP32-CAM.

Le scelte vengono salvate in Preferences/NVS solo quando cambiano.

## HUD definitivo

HUD minimal tech, con:

- `RC FPV CAMERA`;
- `LIVE`;
- `Q:FAST` o `Q:QUALITY`;
- `LED:ON/OFF`;
- `FPS`;
- `RSSI`;
- `ERR`;
- reticolo centrale leggero.

Le barre HUD sono fuori dalla viewport JPEG. Il video non cancella le scritte, e le celle testo vengono aggiornate solo quando necessario.

## Boot splash

`boot_splash.h` contiene l'immagine allegata convertita in RGB565 240x240.

- Nessuna SD.
- Nessun decode JPEG runtime.
- Disegno diretto su ST7789.

## Build

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V2"
~/.platformio/penv/bin/pio run
```

## Flash

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V2"
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbmodem14101
```

## Rollback

Per tornare alla V1 receiver:

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3"
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbmodem14101
```

## Problemi comuni

- Se non compare video: verificare che la camera V2 sia accesa e che il receiver sia connesso a `RC_FPV_CAM`.
- Se il LED non cambia: tenere premuto BOOT/GPIO0 per almeno la soglia di pressione lunga.
- Se il display mostra una vecchia modalità: premere brevemente BOOT/GPIO0; il receiver rinvia il comando alla camera.

## Log

Log seriale solo per boot, connessione, cambio qualità/LED, errori importanti e statistiche ogni 5 secondi.
