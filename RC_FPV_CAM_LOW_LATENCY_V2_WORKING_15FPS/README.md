# RC FPV CAM LOW LATENCY V2

Firmware sperimentale UDP separato dalla V1. La ESP32-CAM crea l'AP `RC_FPV_CAM`, cattura JPEG QVGA e invia datagrammi di massimo 1200 byte a `192.168.4.2:5000`.

- Nessun HTTP/MJPEG, web server, ACK, SD o registrazione.
- Un framebuffer camera con `CAMERA_GRAB_LATEST`.
- Header UDP packed da 18 byte: magic, frame ID, indice chunk, chunk totali, payload e dimensione frame.
- Il firmware trasmette solo quando il ricevitore e collegato all'AP.

Build: `~/.platformio/penv/bin/pio run`

