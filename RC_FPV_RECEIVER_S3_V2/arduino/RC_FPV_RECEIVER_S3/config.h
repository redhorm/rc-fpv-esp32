#pragma once

#define FW_NAME "RC FPV RECEIVER S3 UDP EXTREME V2"
#define FW_VERSION "2.1.0-experimental"
#define SERIAL_BAUD 115200

#define WIFI_SSID "RC_FPV_CAM"
#define WIFI_PASSWORD "12345678"
#define WIFI_AP_CHANNEL 6
#define UDP_PORT 5000
#define UDP_CONTROL_PORT 5001
#define UDP_MAGIC 0x46505632UL
#define UDP_PROTOCOL_VERSION 2
#define CONTROL_MAGIC 0x43545632UL
#define CONTROL_PROTOCOL_VERSION 1
#define CONTROL_CMD_MODE 1
#define CONTROL_CMD_LED 2

#define MODE_TURBO 0
#define MODE_FAST 1
#define MODE_QUALITY 2
#define ENABLE_TURBO_USER_MODE false

#define FPV_V2_UDP_EXTREME true
#define DEFAULT_MODE MODE_FAST
#define UDP_PACKET_SIZE 1200
#define DROP_OLD_FRAMES true
#define FRAME_QUEUE_SIZE 1
#define ENABLE_OVERLAY true
#define OVERLAY_FAST_UPDATE_MS 1000
#define OVERLAY_STATS_UPDATE_MS 1000
#define WIFI_MAX_TX_POWER true
#define WIFI_SLEEP_OFF true

// Pin ST7789 verificati nella V1 e nella prima V2 funzionante.
#define TFT_SCLK 12
#define TFT_MOSI 11
#define TFT_DC 9
#define TFT_CS 10
#define TFT_RST 14
#define TFT_BL 21

#define DISPLAY_WIDTH 240
#define DISPLAY_HEIGHT 240
#define DISPLAY_ROTATION 2
#define DISPLAY_SPI_HZ 40000000

#define JPEG_BUFFER_SIZE (64 * 1024)
#define JPEG_BUFFER_COUNT 2
#define WIFI_CONNECT_TIMEOUT_MS 10000
#define RECONNECT_DELAY_MS 400
#define FRAME_TIMEOUT_MS 80
#define UDP_RECEIVE_BUFFER_BYTES (32 * 1024)
#define UDP_TASK_PRIORITY 2
#define DEBUG_STATS_INTERVAL_MS 5000

// GPIO0 è il tasto BOOT su molti ESP32-S3 DevKit.
// Pressione breve: cambia FAST / QUALITY.
// Pressione lunga: toggle LED flash sulla ESP32-CAM.
#define MODE_BUTTON_PIN 0
#define ENABLE_MODE_BUTTON true
#define MODE_BUTTON_LONG_PRESS_MS 800
#define MODE_BUTTON_DEBOUNCE_MS 60

// HUD stabile: il JPEG viene disegnato solo nella viewport video e non cancella le barre.
#define HUD_TOP_H 14
#define HUD_BOTTOM_H 18
#define BOOT_SPLASH_MS 650

#define UI_COLOR_BG 0x0000
#define UI_COLOR_PANEL 0x0841
#define UI_COLOR_FRAME 0x18E3
#define UI_COLOR_ACCENT 0x05FF
#define UI_COLOR_SECONDARY 0x780F
#define UI_COLOR_TEXT 0xD6BA
#define UI_COLOR_MUTED 0x8410
