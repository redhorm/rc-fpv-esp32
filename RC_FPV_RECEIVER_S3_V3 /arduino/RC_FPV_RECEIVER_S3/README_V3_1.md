# RC FPV Receiver S3 V3.1 Final

Patch additiva receiver-only. Non modifica camera, UDP video, JPEGDEC, queue frame o logica drop frame.

## Miglioramenti scelti

1. **Link Quality Badge**
   - Overlay top-right con `GOOD/WEAK/CRIT + FPS`.
   - Calcolo a 1 Hz usando RSSI, FPS disegnati, errori, drop, lost/incomplete e link ready.
   - Isteresi conservativa: peggiora dopo 2 campioni, migliora dopo 4 campioni.
   - Menu `DIAG > LINK BADGE ON/OFF`.

2. **Session Blackbox**
   - Report sessione in RAM: tempo, FPS min/avg/max, RSSI min, drop/lost/inc/errori, aperture menu, cambi qualità, safe restore.
   - Menu `DIAG > SESSION REPORT`.
   - Menu `DIAG > RESET SESSION`.

3. **Backlight Premium Dimmer**
   - PWM backlight su `TFT_BL` con LEDC.
   - Menu `DISPLAY > BRIGHT 100 / 80 / 60 / 35`.
   - Menu `DISPLAY > IDLE DIM ON/OFF`.
   - Default sicuro: luminosità 100%, idle dim OFF.

## Mappatura tasto invariata

- Click breve: cambia FAST / QUALITY.
- Pressione lunga: apre Pit Stop Menu.
- Doppio click: apre/chiude menu.
- Pressione molto lunga: Safe Restore.
- Dentro il menu: click breve scorre, pressione lunga seleziona.

## File modificati

- `RC_FPV_RECEIVER_S3.ino`
- `config.h`

## Installazione

Copia i due file nella cartella:

```bash
/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V3/arduino/RC_FPV_RECEIVER_S3/
```

Poi compila e flasha:

```bash
cd "/Users/lucatempestini/Documents/fpv camera/RC_FPV_RECEIVER_S3_V3"
~/.platformio/penv/bin/pio run -t clean
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbmodem14101
```

Monitor:

```bash
~/.platformio/penv/bin/pio device monitor --port /dev/cu.usbmodem14101 -b 115200
```

## Verifica boot

Nel monitor devi vedere:

```text
BUILD=V31_FINAL_REVIEWED
```

## Test rapido

1. Il video parte come prima.
2. Overlay top-right mostra `GOOD 18` o simile.
3. Pressione lunga apre menu.
4. Menu contiene `DISPLAY` e `DIAG`.
5. `DISPLAY` cambia luminosità.
6. `DIAG > SESSION REPORT` mostra report.
7. `DIAG > LINK BADGE ON/OFF` attiva/disattiva badge.
8. Il LED rimane solo nella voce LED del Pit Stop Menu.
9. Il video path non viene toccato.
