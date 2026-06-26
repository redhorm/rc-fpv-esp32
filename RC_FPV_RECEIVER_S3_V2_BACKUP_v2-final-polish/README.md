# RC FPV RECEIVER S3 UDP EXTREME V2

Ricevitore sperimentale UDP per ESP32-S3 e ST7789 240x240, separato dalla V1.

- Socket UDP non bloccante e pacchetto preallocato.
- IP fisso `192.168.4.2`, porta 5000.
- Ricostruzione del solo frame ID più recente.
- Due buffer JPEG: uno per assemblaggio e uno per queue/display; queue completa di un solo frame.
- Frame incompleti scartati al nuovo frame o dopo 80 ms.
- JPEGDEC disegna direttamente su ST7789 a 40 MHz, senza resize.
- Overlay stabile ad alto contrasto: barre HUD riservate fuori dalla viewport JPEG, reticolo leggero sopra il frame.
- Boot splash RGB565 240x240 da `boot_splash.h`, generata dall'immagine allegata e disegnata senza decode runtime.
- Tasto BOOT/GPIO0 breve: cambia runtime `TURBO` -> `FAST` -> `QUALITY`, invia comando UDP alla camera e salva in NVS.
- Tasto BOOT/GPIO0 lungo: accende/spegne il LED flash sulla ESP32-CAM via comando UDP leggero.

Statistiche ogni 5 secondi: decode/display FPS, ricevuti, scartati, pacchetti persi, frame incompleti, errori, RSSI e latenza relativa stimata.

Build: `~/.platformio/penv/bin/pio run`
