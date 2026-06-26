# RC FPV RECEIVER S3 - Arduino IDE

Apri `RC_FPV_RECEIVER_S3.ino` con Arduino IDE.

## Board

Seleziona `ESP32S3 Dev Module` oppure la stessa ESP32-S3 usata dal progetto dashboard funzionante.

## Librerie

Installa dal Library Manager:

- Adafruit GFX Library
- Adafruit ST7735 and ST7789 Library
- JPEGDEC di Larry Bank / bitbank2

`WiFi` e `SPI` sono incluse nel core ESP32.

## Impostazioni consigliate

- CPU Frequency: 240 MHz
- Flash Mode: QIO
- Upload Speed: 460800 oppure 115200 se necessario
- USB CDC On Boot: Enabled per monitor seriale USB nativo
- Monitor seriale: 115200 baud

## Display

- SCK GPIO12
- MOSI GPIO11
- DC GPIO9
- CS GPIO10
- RST GPIO14
- BL GPIO21
- ST7789 240x240, rotazione 2

Questa V2 riceve JPEG frammentati via UDP sulla porta 5000. L'overlay leggero si disattiva in `config.h` impostando:

```cpp
#define ENABLE_LIGHT_OVERLAY false
```


## Fix Pit Stop Menu

Questa versione include la correzione del tasto BOOT/GPIO0:

- click breve: cambia FAST / QUALITY
- pressione lunga: apre il Pit Stop Menu
- doppio click: apre/chiude il Pit Stop Menu
- pressione molto lunga: Safe Restore
- LED: controllabile dal Pit Stop Menu

Al boot nel Monitor Seriale deve comparire:

```text
MENU_LONG_FIX_FINAL
[BOOT] MODE_BUTTON_PIN=0
```
