#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_camera.h>
#include <esp_wifi.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <JPEGDEC.h>

#include "config.h"

struct __attribute__((packed)) UdpFrameHeader {
  uint32_t magic;
  uint32_t frameId;
  uint16_t chunkIndex;
  uint16_t totalChunks;
  uint16_t payloadSize;
  uint32_t frameSize;
};

struct FrameSlot {
  uint8_t *data;
  size_t length;
};

static_assert(sizeof(UdpFrameHeader) == 18, "Unexpected UDP header size");
static_assert(FRAME_QUEUE_SIZE == 1, "V2 requires a one-frame queue");

static Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);
static WiFiUDP udp;
static JPEGDEC jpeg;
static FrameSlot frameSlots[JPEG_BUFFER_COUNT] = {};
static QueueHandle_t freeBufferQueue = nullptr;
static QueueHandle_t frameQueue = nullptr;

static FrameSlot *assemblySlot = nullptr;
static uint32_t latestFrameId = 0;
static uint32_t assemblyStartedMs = 0;
static uint32_t assemblyFrameSize = 0;
static uint16_t assemblyTotalChunks = 0;
static uint64_t receivedChunks = 0;
static uint32_t receivedBytes = 0;
static bool haveFrameId = false;

static volatile bool udpLive = false;
static volatile uint32_t framesReceived = 0;
static volatile uint32_t framesDropped = 0;
static volatile uint32_t packetErrors = 0;
static uint32_t framesDisplayed = 0;
static uint32_t currentFps = 0;
static uint32_t fpsFrames = 0;
static uint32_t fpsWindowMs = 0;
static uint32_t lastFpsLogMs = 0;
static uint32_t lastOverlayUpdateMs = 0;
static int imageOffsetX = 0;
static int imageOffsetY = 0;
static char fpsText[14] = "FPS:0";
static char statusText[30] = "UDP E:0 R:--";

static void drawCentered(const char *text, int16_t y, uint16_t color) {
  int16_t x1, y1;
  uint16_t width, height;
  tft.getTextBounds(text, 0, y, &x1, &y1, &width, &height);
  tft.setCursor((DISPLAY_WIDTH - width) / 2, y);
  tft.setTextColor(color);
  tft.print(text);
}

static void drawStatusScreen(const char *message, uint16_t color) {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  drawCentered("RC FPV", 94, ST77XX_WHITE);
  tft.setTextSize(1);
  drawCentered(message, 122, color);
}

static void initDisplay() {
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(DISPLAY_WIDTH, DISPLAY_HEIGHT);
  tft.setRotation(DISPLAY_ROTATION);
  tft.setSPISpeed(DISPLAY_SPI_HZ);
  tft.setTextWrap(false);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
  drawStatusScreen("UDP RECEIVER STARTING", ST77XX_ORANGE);
}

static void updateOverlayValues() {
  const uint32_t now = millis();
  if (now - lastOverlayUpdateMs < OVERLAY_UPDATE_MS) return;
  lastOverlayUpdateMs = now;
  snprintf(fpsText, sizeof(fpsText), "FPS:%lu", currentFps);
  snprintf(statusText, sizeof(statusText), "UDP E:%lu R:%d", packetErrors, WiFi.RSSI());
}

static void drawOverlay() {
  if (!ENABLE_LIGHT_OVERLAY) return;
  updateOverlayValues();
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_GREEN);
  tft.setCursor(2, 2);
  tft.print("LIVE");
  drawCentered("RC FPV CAMERA", 2, ST77XX_WHITE);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(DISPLAY_WIDTH - 6 * strlen(fpsText) - 2, 2);
  tft.print(fpsText);
  tft.setTextColor(ST77XX_CYAN);
  drawCentered(statusText, DISPLAY_HEIGHT - 10, ST77XX_CYAN);
}

static bool connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  const IPAddress local(192, 168, 4, 2);
  const IPAddress gateway(192, 168, 4, 1);
  const IPAddress subnet(255, 255, 255, 0);
  WiFi.config(local, gateway, subnet);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD, WIFI_AP_CHANNEL);
  const uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < WIFI_CONNECT_TIMEOUT_MS) vTaskDelay(pdMS_TO_TICKS(25));
  if (WiFi.status() != WL_CONNECTED) return false;
  udp.stop();
  if (!udp.begin(UDP_PORT)) return false;
  Serial.println("[WIFI] Connected");
  Serial.println("[UDP] Listening");
  return true;
}

static void returnFreeBuffer(FrameSlot *slot) {
  if (slot) xQueueSend(freeBufferQueue, &slot, portMAX_DELAY);
}

static void discardAssembly(bool countDrop) {
  if (assemblySlot) returnFreeBuffer(assemblySlot);
  assemblySlot = nullptr;
  assemblyTotalChunks = 0;
  receivedChunks = 0;
  receivedBytes = 0;
  if (countDrop) {
    ++framesDropped;
    ++packetErrors;
  }
}

static FrameSlot *acquireLatestBuffer() {
  FrameSlot *slot = nullptr;
  if (xQueueReceive(freeBufferQueue, &slot, 0) == pdTRUE) return slot;
  if (DROP_OLD_FRAMES && xQueueReceive(frameQueue, &slot, 0) == pdTRUE) {
    ++framesDropped;
    return slot;
  }
  return nullptr;
}

static void publishLatestFrame(FrameSlot *slot) {
  FrameSlot *old = nullptr;
  if (xQueueReceive(frameQueue, &old, 0) == pdTRUE) {
    ++framesDropped;
    returnFreeBuffer(old);
  }
  if (xQueueSend(frameQueue, &slot, 0) != pdTRUE) {
    ++framesDropped;
    returnFreeBuffer(slot);
  }
}

static bool isNewerFrame(uint32_t candidate, uint32_t reference) {
  return static_cast<int32_t>(candidate - reference) > 0;
}

static void beginNewestFrame(const UdpFrameHeader &header) {
  if (assemblySlot) discardAssembly(true);
  latestFrameId = header.frameId;
  haveFrameId = true;
  assemblySlot = acquireLatestBuffer();
  if (!assemblySlot) return;
  assemblyFrameSize = header.frameSize;
  assemblyTotalChunks = header.totalChunks;
  assemblyStartedMs = millis();
  receivedChunks = 0;
  receivedBytes = 0;
}

static void processPacket(uint8_t *packet, size_t packetLength) {
  constexpr size_t payloadCapacity = UDP_PACKET_SIZE - sizeof(UdpFrameHeader);
  if (packetLength < sizeof(UdpFrameHeader)) { ++packetErrors; return; }

  UdpFrameHeader header;
  memcpy(&header, packet, sizeof(header));
  if (header.magic != UDP_MAGIC || header.payloadSize != packetLength - sizeof(header) ||
      header.totalChunks == 0 || header.totalChunks > 64 || header.chunkIndex >= header.totalChunks ||
      header.frameSize == 0 || header.frameSize > JPEG_BUFFER_SIZE || header.payloadSize > payloadCapacity) {
    ++packetErrors;
    return;
  }

  if (!haveFrameId || isNewerFrame(header.frameId, latestFrameId)) beginNewestFrame(header);
  else if (header.frameId != latestFrameId) return;
  if (!assemblySlot) return;
  if (header.frameSize != assemblyFrameSize || header.totalChunks != assemblyTotalChunks) {
    discardAssembly(true);
    return;
  }

  const size_t offset = static_cast<size_t>(header.chunkIndex) * payloadCapacity;
  if (offset + header.payloadSize > assemblyFrameSize) {
    discardAssembly(true);
    return;
  }
  const uint64_t bit = 1ULL << header.chunkIndex;
  if (receivedChunks & bit) return;
  memcpy(assemblySlot->data + offset, packet + sizeof(header), header.payloadSize);
  receivedChunks |= bit;
  receivedBytes += header.payloadSize;

  const uint64_t completeMask = assemblyTotalChunks == 64 ? UINT64_MAX : ((1ULL << assemblyTotalChunks) - 1ULL);
  if (receivedChunks != completeMask) return;
  if (receivedBytes != assemblyFrameSize || assemblySlot->data[0] != 0xFF || assemblySlot->data[1] != 0xD8) {
    discardAssembly(true);
    return;
  }

  assemblySlot->length = assemblyFrameSize;
  FrameSlot *completed = assemblySlot;
  assemblySlot = nullptr;
  ++framesReceived;
  udpLive = true;
  publishLatestFrame(completed);
}

static void udpReceiverTask(void *) {
  uint8_t packet[UDP_PACKET_SIZE];
  uint32_t nextReconnectMs = 0;
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      udpLive = false;
      if (assemblySlot) discardAssembly(false);
      if (millis() >= nextReconnectMs) {
        if (!connectWiFi()) nextReconnectMs = millis() + RECONNECT_DELAY_MS;
        else nextReconnectMs = 0;
      }
      vTaskDelay(1);
      continue;
    }

    const int packetLength = udp.parsePacket();
    if (packetLength <= 0) {
      if (assemblySlot && millis() - assemblyStartedMs > FRAME_TIMEOUT_MS) discardAssembly(true);
      vTaskDelay(1);
      continue;
    }
    if (packetLength > UDP_PACKET_SIZE) {
      while (udp.available()) udp.read();
      ++packetErrors;
      continue;
    }
    const int bytesRead = udp.read(packet, packetLength);
    if (bytesRead != packetLength) { ++packetErrors; continue; }
    processPacket(packet, bytesRead);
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
  Serial.println("[BOOT] FPV Receiver S3 UDP V2");
  initDisplay();
  if (!allocateFrameBuffers()) {
    drawStatusScreen("NO FRAME BUFFERS", ST77XX_RED);
    return;
  }
  fpsWindowMs = millis();
  xTaskCreatePinnedToCore(udpReceiverTask, "fpv-udp", 6144, nullptr, UDP_TASK_PRIORITY, nullptr, 0);
}

void loop() {
  if (!frameQueue) { delay(1000); return; }
  FrameSlot *slot = nullptr;
  if (xQueueReceive(frameQueue, &slot, pdMS_TO_TICKS(2)) == pdTRUE) {
    if (!decodeAndDraw(slot)) {
      ++packetErrors;
      Serial.println("[JPEG] Decode error");
    } else {
      ++framesDisplayed;
      ++fpsFrames;
      drawOverlay();
    }
    returnFreeBuffer(slot);
  }

  const uint32_t now = millis();
  if (now - fpsWindowMs >= 1000) {
    currentFps = fpsFrames * 1000UL / (now - fpsWindowMs);
    fpsFrames = 0;
    fpsWindowMs = now;
  }
  if (now - lastFpsLogMs >= 5000) {
    lastFpsLogMs = now;
    Serial.printf("[FPS] %lu, rx %lu, drop %lu, err %lu\n", currentFps, framesReceived, framesDropped, packetErrors);
  }
  vTaskDelay(1);
}

