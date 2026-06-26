# RC FPV CAM LOW LATENCY

Firmware minimale per streaming MJPEG a bassa latenza da **ESP32-CAM AI Thinker** con sensore **OV2640**, programmabile tramite basetta **ESP32-CAM-MB**.

## Compilazione e upload

```bash
pio run
pio run -t upload
pio device monitor
```

Il monitor seriale usa 115200 baud.

## Connessione

- SSID: `RC_FPV_CAM`
- Password: `12345678`
- Pagina iPhone: `http://192.168.4.1`
- Stream diretto: `http://192.168.4.1:81/stream`

Collegare un solo iPhone alla rete Wi-Fi, ignorare l'avviso di assenza di Internet e aprire la pagina in Safari.

## Modalita video

- **QVGA LOW LATENCY**: 320x240, JPEG quality 18; predefinita e più stabile.
- **QQVGA EXTREME**: 160x120, JPEG quality 20; latenza e traffico minimi.

## Consigli per la latenza minima

- Collegare un solo iPhone e mantenerlo vicino alla camera.
- Tenere il LED spento.
- Usare un'alimentazione 5 V stabile: BEC da almeno 1 A, meglio 2 A.
- Preferire QVGA o QQVGA ed evitare funzioni extra sulla stessa rete.

## Problemi comuni

- **Camera init failed:** controllare il flat cable OV2640, il verso del connettore e riavviare.
- **Video nero:** controllare sensore, illuminazione e alimentazione; provare RESTART CAMERA.
- **Video lento:** avvicinare l'iPhone, scollegare altri client e scegliere QQVGA.
- **Stream clients 0:** ricaricare una volta la pagina o aprire direttamente la porta 81.
- **Brownout/riavvii:** alimentare dal pin 5 V con una sorgente stabile; non usare una sorgente 3,3 V debole.
- **iPhone non vede il Wi-Fi:** attendere alcuni secondi dopo il boot e verificare i log seriali.
- **Pagina aperta ma video assente:** verificare `http://192.168.4.1:81/stream` direttamente in Safari.
- **Porta 81 non carica:** assicurarsi di essere collegati a `RC_FPV_CAM` e disattivare temporaneamente VPN/Private Relay se interferiscono con la rete locale.
- **LED causa riavvio:** il LED aumenta il consumo; lasciarlo spento e migliorare l'alimentazione 5 V.

Il server comandi usa la porta 80; lo stream MJPEG è isolato sulla porta 81 per non essere interrotto dai controlli.

La versione 1.1 trasmette ogni JPEG in blocchi piccoli, usa un singolo framebuffer e mantiene solo il frame più recente per evitare code e blocchi con Safari.
