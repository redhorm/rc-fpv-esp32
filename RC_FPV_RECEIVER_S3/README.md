# RC FPV RECEIVER S3

Mini monitor FPV standalone per ESP32-S3 e display ST7789 240x240. Il ricevitore si collega direttamente all'Access Point della ESP32-CAM, legge lo stream MJPEG HTTP chunked, estrae i JPEG e li visualizza con crop centrale.

## Hardware e pin verificati

- ESP32-S3
- ST7789 240x240
- SCK GPIO12
- MOSI GPIO11
- DC GPIO9
- CS GPIO10
- RST GPIO14
- BL GPIO21
- Rotazione display 2

Queste impostazioni provengono dal progetto dashboard ESP32-S3/ST7789 già funzionante.

## Connessione

- Wi-Fi: `RC_FPV_CAM`
- Password: `12345678`
- Stream: `http://192.168.4.1:81/stream`

La ESP32-CAM accetta un solo client Wi-Fi: durante l'uso standalone scollegare l'iPhone dalla rete `RC_FPV_CAM` per lasciare entrare il ricevitore S3.

## Build

```bash
pio run
```

Upload e monitor:

```bash
pio run -t upload
pio device monitor
```

## Visualizzazione

- QVGA 320x240 su display 240x240: crop centrale di 40 pixel per lato.
- 320x240 su display 320x240: immagine completa cambiando `DISPLAY_WIDTH` e `DISPLAY_HEIGHT`.
- 320x240 su display 320x172: crop verticale centrale cambiando le dimensioni display.
- Overlay minimale: Wi-Fi, FPS, frame ricevuti ed errori.

Il firmware non espone server web e tenta automaticamente la riconnessione a Wi-Fi e stream.

## Latenza e modalità display

Il task rete lavora sul core 0, mentre decode JPEG e ST7789 restano sul core 1. La queue contiene al massimo un frame. Se ne arriva uno nuovo prima che quello in attesa venga mostrato, il vecchio viene restituito subito al pool; se entrambi i buffer sono occupati, il JPEG successivo viene letto e scartato per drenare il socket senza creare backlog.

Il reader cede il core ogni 1024 byte. Questo mantiene il flusso continuo ma impedisce di affamare i task Wi-Fi e `IDLE0`, evitando il watchdog durante stream prolungati.

In `src/config.h` si seleziona:

- `MODE_FAST`: LIVE, FPS e reticolo; latenza minima.
- `MODE_NORMAL`: titolo, FPS, RSSI, heap, frame ed errori.
- `MODE_CLEAN`: solo video, nessun overlay.

Configurazione predefinita:

```cpp
#define DEFAULT_DISPLAY_MODE MODE_FAST
#define ENABLE_OVERLAY true
#define OVERLAY_UPDATE_MS 500
#define FRAME_QUEUE_SIZE 1
```
