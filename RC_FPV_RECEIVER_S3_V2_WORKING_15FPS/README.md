# RC FPV RECEIVER S3 V2

Ricevitore sperimentale UDP per ESP32-S3 e ST7789 240x240, completamente separato dalla V1.

- IP fisso `192.168.4.2`, ascolto UDP porta 5000.
- Ricostruisce esclusivamente il `frame_id` piu recente.
- Frame incompleti o scaduti vengono scartati, mai mostrati.
- Queue FreeRTOS di un solo frame; quello accodato viene sostituito dal piu nuovo.
- Due buffer JPEG da 64 KB e decodifica JPEGDEC sul display.
- Overlay leggero disattivabile con `ENABLE_LIGHT_OVERLAY false`.

Build: `~/.platformio/penv/bin/pio run`

