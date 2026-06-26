#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <JPEGDEC.h>

#include "config.h"

struct FrameSlot {
  uint8_t *data;
  size_t length;
};

enum StreamState : uint8_t {
  STREAM_WAITING,
  STREAM_LIVE,
  STREAM_RECONNECTING
};

static Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);
static WiFiClient streamClient;
static JPEGDEC jpeg;
static FrameSlot frameSlots[JPEG_BUFFER_COUNT] = {};
static QueueHandle_t freeBufferQueue = nullptr;
static QueueHandle_t frameQueue = nullptr;

static bool responseIsChunked = false;
static bool chunkNeedsTrailer = false;
static size_t chunkRemaining = 0;
static uint16_t networkBurstBytes = 0;
static int imageOffsetX = 0;
static int imageOffsetY = 0;

static volatile StreamState streamState = STREAM_WAITING;
static volatile uint32_t framesReceived = 0;
static volatile uint32_t framesDropped = 0;
static volatile uint32_t errors = 0;
static uint32_t framesDisplayed = 0;
static uint32_t currentFps = 0;
static uint32_t fpsFrames = 0;
static uint32_t fpsWindowMs = 0;
static uint32_t lastFpsLogMs = 0;
static uint32_t lastOverlayValuesMs = 0;
static uint32_t lastReconnectPaintMs = 0;
static uint8_t displayMode = DEFAULT_DISPLAY_MODE;
static char fastLeft[12] = "LIVE";
static char fastRight[12] = "FPS:0";
static char normalTop[32] = "RC FPV CAMERA";
static char normalBottomLeft[28] = "LINK --dBm";
static char normalBottomRight[32] = "F:0 E:0";

static void drawCentered(const char *text, int16_t y, uint16_t color) {
  int16_t x1, y1;
  uint16_t width, height;
  tft.getTextBounds(text, 0, y, &x1, &y1, &width, &height);
  tft.setCursor((DISPLAY_WIDTH - width) / 2, y);
  tft.setTextColor(color);
  tft.print(text);
}

static void drawConnectionScreen(const char *title, const char *detail, uint16_t color) {
  tft.fillScreen(ST77XX_BLACK);
  tft.drawRoundRect(8, 8, DISPLAY_WIDTH - 16, DISPLAY_HEIGHT - 16, 8, color);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  drawCentered(title, 88, ST77XX_WHITE);
  tft.setTextSize(1);
  drawCentered(detail, 120, color);
}

static void initDisplay() {
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(DISPLAY_WIDTH, DISPLAY_HEIGHT);
  tft.setRotation(DISPLAY_ROTATION);
  tft.setSPISpeed(DISPLAY_SPI_HZ);
  tft.setTextWrap(false);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
  drawConnectionScreen("RC FPV", "RECEIVER STARTING", ST77XX_ORANGE);
}

static void updateOverlayValues() {
  const uint32_t now = millis();
  if (now - lastOverlayValuesMs < OVERLAY_UPDATE_MS) return;
  lastOverlayValuesMs = now;
  snprintf(fastRight, sizeof(fastRight), "FPS:%lu", currentFps);
  snprintf(normalBottomLeft, sizeof(normalBottomLeft), "LINK%d H%uK", WiFi.RSSI(), ESP.getFreeHeap() / 1024);
  snprintf(normalBottomRight, sizeof(normalBottomRight), "F:%lu E:%lu", framesReceived, errors);
}

static void drawReticle() {
  const int16_t cx = DISPLAY_WIDTH / 2;
  const int16_t cy = DISPLAY_HEIGHT / 2;
  const uint16_t color = ST77XX_WHITE;
  tft.drawFastHLine(cx - 12, cy, 9, color);
  tft.drawFastHLine(cx + 4, cy, 9, color);
  tft.drawFastVLine(cx, cy - 12, 9, color);
  tft.drawFastVLine(cx, cy + 4, 9, color);
  tft.drawRect(cx - 2, cy - 2, 5, 5, color);
}

static void drawOverlay() {
  if (!ENABLE_OVERLAY || displayMode == MODE_CLEAN) return;
  updateOverlayValues();
  tft.setTextSize(1);

  if (displayMode == MODE_FAST) {
    tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
    tft.setCursor(2, 2);
    tft.print(fastLeft);
    tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    tft.setCursor(DISPLAY_WIDTH - 6 * strlen(fastRight) - 2, 2);
    tft.print(fastRight);
    drawReticle();
    return;
  }

  tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
  tft.setCursor(2, 2);
  tft.print("LIVE");
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  int16_t x1, y1;
  uint16_t w, h;
  tft.getTextBounds(normalTop, 0, 2, &x1, &y1, &w, &h);
  tft.setCursor((DISPLAY_WIDTH - w) / 2, 2);
  tft.print(normalTop);
  tft.setCursor(DISPLAY_WIDTH - 6 * strlen(fastRight) - 2, 2);
  tft.print(fastRight);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(2, DISPLAY_HEIGHT - 10);
  tft.print(normalBottomLeft);
  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(DISPLAY_WIDTH - 6 * strlen(normalBottomRight) - 2, DISPLAY_HEIGHT - 10);
  tft.print(normalBottomRight);
  drawReticle();
}

static void drawReconnectOverlay() {
  if (displayMode == MODE_CLEAN || !ENABLE_OVERLAY) return;
  const uint32_t now = millis();
  if (now - lastReconnectPaintMs < OVERLAY_UPDATE_MS) return;
  lastReconnectPaintMs = now;
  tft.fillRect(0, 0, DISPLAY_WIDTH, 12, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
  drawCentered("RECONNECTING", 2, ST77XX_RED);
}

static bool rawReadByte(uint8_t &value, uint32_t timeoutMs) {
  const uint32_t started = millis();
  while (!streamClient.available()) {
    if (!streamClient.connected() || millis() - started >= timeoutMs) return false;
    vTaskDelay(1);
  }
  const int next = streamClient.read();
  if (next < 0) return false;
  value = static_cast<uint8_t>(next);
  if (++networkBurstBytes >= NETWORK_YIELD_BYTES) {
    networkBurstBytes = 0;
    vTaskDelay(1);
  }
  return true;
}

static bool rawReadLine(char *line, size_t capacity, uint32_t timeoutMs) {
  size_t length = 0;
  while (length + 1 < capacity) {
    uint8_t value;
    if (!rawReadByte(value, timeoutMs)) return false;
    if (value == '\n') {
      line[length] = '\0';
      return true;
    }
    if (value != '\r') line[length++] = static_cast<char>(value);
  }
  line[capacity - 1] = '\0';
  return false;
}

static bool bodyReadByte(uint8_t &value) {
  if (!responseIsChunked) return rawReadByte(value, STREAM_READ_TIMEOUT_MS);

  while (chunkRemaining == 0) {
    if (chunkNeedsTrailer) {
      uint8_t discard;
      if (!rawReadByte(discard, STREAM_READ_TIMEOUT_MS) ||
          !rawReadByte(discard, STREAM_READ_TIMEOUT_MS)) return false;
      chunkNeedsTrailer = false;
    }

    char chunkHeader[24];
    if (!rawReadLine(chunkHeader, sizeof(chunkHeader), STREAM_READ_TIMEOUT_MS)) return false;
    if (chunkHeader[0] == '\0') continue;
    char *extension = strchr(chunkHeader, ';');
    if (extension) *extension = '\0';
    chunkRemaining = strtoul(chunkHeader, nullptr, 16);
    if (chunkRemaining == 0) return false;
    chunkNeedsTrailer = true;
  }

  if (!rawReadByte(value, STREAM_READ_TIMEOUT_MS)) return false;
  --chunkRemaining;
  return true;
}

static bool bodyReadLine(char *line, size_t capacity) {
  size_t length = 0;
  while (length + 1 < capacity) {
    uint8_t value;
    if (!bodyReadByte(value)) return false;
    if (value == '\n') {
      line[length] = '\0';
      return true;
    }
    if (value != '\r') line[length++] = static_cast<char>(value);
  }
  line[capacity - 1] = '\0';
  return false;
}

static bool connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return true;
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD, WIFI_AP_CHANNEL);

  const uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < WIFI_CONNECT_TIMEOUT_MS) {
    vTaskDelay(pdMS_TO_TICKS(50));
  }
  if (WiFi.status() != WL_CONNECTED) return false;
  Serial.println("[WIFI] Connected");
  return true;
}

static bool connectStream() {
  streamClient.stop();
  responseIsChunked = false;
  chunkNeedsTrailer = false;
  chunkRemaining = 0;
  networkBurstBytes = 0;
  streamClient.setNoDelay(true);
  const IPAddress host(192, 168, 4, 1);
  if (!streamClient.connect(host, STREAM_PORT, STREAM_CONNECT_TIMEOUT_MS)) return false;

  streamClient.print("GET " STREAM_PATH " HTTP/1.1\r\nHost: " STREAM_HOST "\r\nConnection: keep-alive\r\nAccept: multipart/x-mixed-replace\r\n\r\n");
  char line[160];
  if (!rawReadLine(line, sizeof(line), STREAM_READ_TIMEOUT_MS) || strstr(line, "200") == nullptr) {
    streamClient.stop();
    return false;
  }
  while (true) {
    if (!rawReadLine(line, sizeof(line), STREAM_READ_TIMEOUT_MS)) {
      streamClient.stop();
      return false;
    }
    if (line[0] == '\0') break;
    if (strncasecmp(line, "Transfer-Encoding:", 18) == 0 && strstr(line, "chunked")) responseIsChunked = true;
  }
  Serial.println("[STREAM] Connected");
  streamState = STREAM_LIVE;
  return true;
}

static bool receiveFrame(uint8_t *destination, size_t &jpegLength) {
  char line[128];
  bool boundaryFound = false;
  while (!boundaryFound) {
    if (!bodyReadLine(line, sizeof(line))) return false;
    boundaryFound = strncmp(line, "--frame", 7) == 0;
  }

  jpegLength = 0;
  while (true) {
    if (!bodyReadLine(line, sizeof(line))) return false;
    if (line[0] == '\0') break;
    if (strncasecmp(line, "Content-Length:", 15) == 0) jpegLength = strtoul(line + 15, nullptr, 10);
  }
  if (jpegLength < 100 || jpegLength > JPEG_BUFFER_SIZE) return false;

  for (size_t i = 0; i < jpegLength; ++i) {
    uint8_t value;
    if (!bodyReadByte(value)) return false;
    if (destination) destination[i] = value;
  }
  return true;
}

static void returnFreeBuffer(FrameSlot *slot) {
  if (slot) xQueueSend(freeBufferQueue, &slot, portMAX_DELAY);
}

static void publishLatestFrame(FrameSlot *slot) {
  FrameSlot *oldFrame = nullptr;
  if (xQueueReceive(frameQueue, &oldFrame, 0) == pdTRUE) {
    ++framesDropped;
    returnFreeBuffer(oldFrame);
  }
  if (xQueueSend(frameQueue, &slot, 0) != pdTRUE) {
    ++framesDropped;
    returnFreeBuffer(slot);
  }
}

static void streamReaderTask(void *) {
  uint32_t nextReconnectMs = 0;
  bool reconnectLogged = false;
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      streamClient.stop();
      streamState = STREAM_RECONNECTING;
      if (!reconnectLogged) { Serial.println("[STREAM] Reconnecting"); reconnectLogged = true; }
      if (millis() >= nextReconnectMs) {
        if (connectWiFi()) nextReconnectMs = 0;
        else nextReconnectMs = millis() + RECONNECT_DELAY_MS;
      }
      vTaskDelay(1);
      continue;
    }

    if (!streamClient.connected()) {
      streamState = STREAM_RECONNECTING;
      if (!reconnectLogged) { Serial.println("[STREAM] Reconnecting"); reconnectLogged = true; }
      if (millis() < nextReconnectMs) { vTaskDelay(1); continue; }
      if (!connectStream()) {
        ++errors;
        nextReconnectMs = millis() + RECONNECT_DELAY_MS;
        vTaskDelay(1);
        continue;
      }
      reconnectLogged = false;
    }

    FrameSlot *slot = nullptr;
    const bool haveBuffer = xQueueReceive(freeBufferQueue, &slot, 0) == pdTRUE;
    size_t jpegLength = 0;
    if (!receiveFrame(haveBuffer ? slot->data : nullptr, jpegLength)) {
      if (slot) returnFreeBuffer(slot);
      streamClient.stop();
      streamState = STREAM_RECONNECTING;
      ++errors;
      continue;
    }
    ++framesReceived;
    if (!haveBuffer) {
      ++framesDropped;
      continue;
    }
    slot->length = jpegLength;
    publishLatestFrame(slot);
  }
}

static int drawJpegBlock(JPEGDRAW *block) {
  int sourceX = 0;
  int sourceY = 0;
  int targetX = block->x + imageOffsetX;
  int targetY = block->y + imageOffsetY;
  int width = block->iWidth;
  int height = block->iHeight;
  if (targetX < 0) { sourceX = -targetX; width -= sourceX; targetX = 0; }
  if (targetY < 0) { sourceY = -targetY; height -= sourceY; targetY = 0; }
  if (targetX + width > DISPLAY_WIDTH) width = DISPLAY_WIDTH - targetX;
  if (targetY + height > DISPLAY_HEIGHT) height = DISPLAY_HEIGHT - targetY;
  if (width <= 0 || height <= 0) return 1;

  tft.startWrite();
  if (sourceX == 0 && sourceY == 0 && width == block->iWidth && height == block->iHeight) {
    tft.setAddrWindow(targetX, targetY, width, height);
    tft.writePixels(block->pPixels, static_cast<uint32_t>(width) * height, true);
  } else {
    for (int row = 0; row < height; ++row) {
      uint16_t *pixels = block->pPixels + (sourceY + row) * block->iWidth + sourceX;
      tft.setAddrWindow(targetX, targetY + row, width, 1);
      tft.writePixels(pixels, width, true);
    }
  }
  tft.endWrite();
  return 1;
}

static bool decodeAndDraw(FrameSlot *slot) {
  if (!jpeg.openRAM(slot->data, slot->length, drawJpegBlock)) return false;
  imageOffsetX = (DISPLAY_WIDTH - jpeg.getWidth()) / 2;
  imageOffsetY = (DISPLAY_HEIGHT - jpeg.getHeight()) / 2;
  jpeg.setPixelType(RGB565_LITTLE_ENDIAN);
  const int result = jpeg.decode(0, 0, 0);
  jpeg.close();
  return result != 0;
}

static bool allocateFrameBuffers() {
  freeBufferQueue = xQueueCreate(JPEG_BUFFER_COUNT, sizeof(FrameSlot *));
  frameQueue = xQueueCreate(FRAME_QUEUE_SIZE, sizeof(FrameSlot *));
  if (!freeBufferQueue || !frameQueue) return false;

  for (uint8_t i = 0; i < JPEG_BUFFER_COUNT; ++i) {
    frameSlots[i].data = psramFound() ? static_cast<uint8_t *>(ps_malloc(JPEG_BUFFER_SIZE))
                                      : static_cast<uint8_t *>(malloc(JPEG_BUFFER_SIZE));
    if (!frameSlots[i].data) return false;
    FrameSlot *slot = &frameSlots[i];
    xQueueSend(freeBufferQueue, &slot, portMAX_DELAY);
  }
  return true;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(80);
  Serial.println("[BOOT] FPV Receiver S3");
  initDisplay();
  if (!allocateFrameBuffers()) {
    drawConnectionScreen("FATAL ERROR", "NO FRAME BUFFERS", ST77XX_RED);
    return;
  }
  fpsWindowMs = millis();
  xTaskCreatePinnedToCore(streamReaderTask, "fpv-stream", 8192, nullptr, STREAM_TASK_PRIORITY, nullptr, 0);
}

void loop() {
  if (!frameQueue) { delay(1000); return; }
  FrameSlot *slot = nullptr;
  if (xQueueReceive(frameQueue, &slot, pdMS_TO_TICKS(2)) == pdTRUE) {
    if (!decodeAndDraw(slot)) {
      ++errors;
      Serial.println("[JPEG] Decode error");
    } else {
      ++framesDisplayed;
      ++fpsFrames;
      drawOverlay();
    }
    returnFreeBuffer(slot);
  } else if (streamState == STREAM_RECONNECTING) {
    drawReconnectOverlay();
  }

  const uint32_t now = millis();
  if (now - fpsWindowMs >= 1000) {
    currentFps = fpsFrames * 1000UL / (now - fpsWindowMs);
    fpsFrames = 0;
    fpsWindowMs = now;
  }
  if (now - lastFpsLogMs >= 5000) {
    lastFpsLogMs = now;
    Serial.printf("[FPS] %lu\n", currentFps);
  }
  vTaskDelay(1);
}
