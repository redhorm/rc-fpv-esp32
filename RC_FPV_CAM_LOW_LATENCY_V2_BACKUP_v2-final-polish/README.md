# RC FPV CAM UDP EXTREME V2

Sender sperimentale UDP separato dalla V1.

- Socket UDP non bloccante verso `192.168.4.2:5000`.
- Datagrammi massimi da 1200 byte, buffer statico e nessuna allocazione nel loop.
- Header V2 da 24 byte con frame ID, timestamp, dimensione, chunk e modalità.
- Un framebuffer camera con `CAMERA_GRAB_LATEST`, Wi-Fi sleep OFF e potenza TX massima.

Modalità runtime salvata in NVS e comandata dal receiver con un pacchetto UDP leggero su porta 5001.
`DEFAULT_MODE` resta solo il fallback iniziale:

- `MODE_TURBO`: QQVGA, JPEG 24.
- `MODE_FAST`: QVGA, JPEG 20, predefinita.
- `MODE_QUALITY`: QVGA, JPEG 14.

La stessa porta controllo gestisce anche il LED flash GPIO4. La microSD della ESP32-CAM non viene inizializzata nella V2 per non aggiungere carico o rischi di latenza sul loop FPV.

Build: `~/.platformio/penv/bin/pio run`
