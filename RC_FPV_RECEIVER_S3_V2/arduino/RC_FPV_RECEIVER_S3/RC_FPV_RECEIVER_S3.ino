#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <fcntl.h>
#include <errno.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <JPEGDEC.h>
#include <Preferences.h>

#include "config.h"
#include "boot_splash.h"

struct __attribute__((packed)) UdpFrameHeader {
  uint32_t magic;
  uint32_t frameId;
  uint32_t timestampMs;
  uint32_t frameSize;
  uint16_t chunkIndex;
  uint16_t totalChunks;
  uint16_t payloadSize;
  uint8_t mode;
  uint8_t version;
};

struct FrameSlot {
  uint8_t *data;
  size_t length;
  uint32_t timestampMs;
  uint8_t mode;
};

struct __attribute__((packed)) ControlPacket {
  uint32_t magic;
  uint8_t version;
  uint8_t command;
  uint8_t value;
  uint8_t reserved;
};

static_assert(sizeof(UdpFrameHeader) == 24, "Unexpected UDP header size");
static_assert(sizeof(ControlPacket) == 8, "Unexpected control packet size");
static_assert(FRAME_QUEUE_SIZE == 1, "V2 requires a one-frame queue");
static_assert(JPEG_BUFFER_COUNT == 2, "One assembly buffer plus one display buffer required");

static Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);
static JPEGDEC jpeg;
static Preferences prefs;
static int udpSocket = -1;
static sockaddr_in cameraControlAddress = {};
static uint8_t packetBuffer[UDP_PACKET_SIZE];
static FrameSlot frameSlots[JPEG_BUFFER_COUNT] = {};
static QueueHandle_t freeBufferQueue = nullptr;
static QueueHandle_t frameQueue = nullptr;

static FrameSlot *assemblySlot = nullptr;
static uint32_t latestFrameId = 0;
static uint32_t assemblyStartedMs = 0;
static uint32_t assemblyTimestampMs = 0;
static uint32_t assemblyFrameSize = 0;
static uint16_t assemblyTotalChunks = 0;
static uint64_t receivedChunks = 0;
static uint32_t receivedBytes = 0;
static uint8_t assemblyMode = DEFAULT_MODE;
static bool haveFrameId = false;

static volatile uint32_t framesReceived = 0;
static volatile uint32_t framesDropped = 0;
static volatile uint32_t udpPacketsReceived = 0;
static volatile uint32_t udpPacketsLost = 0;
static volatile uint32_t incompleteFrames = 0;
static volatile uint32_t packetErrors = 0;
static volatile uint32_t decodeErrors = 0;
static volatile uint32_t latencyEstimateMs = 0;
static uint32_t minimumClockOffset = 0;
static bool haveClockOffset = false;

static uint32_t framesDisplayed = 0;
static uint32_t fpsDecode = 0;
static uint32_t fpsDisplay = 0;
static uint32_t decodeWindowFrames = 0;
static uint32_t displayWindowFrames = 0;
static uint32_t fpsWindowMs = 0;
static uint32_t lastStatsLogMs = 0;
static uint32_t lastOverlayFastMs = 0;
static uint32_t lastOverlayStatsMs = 0;
static uint32_t lastModeSendMs = 0;
static uint8_t displayedMode = DEFAULT_MODE;
static uint8_t selectedMode = DEFAULT_MODE;
static bool ledEnabled = false;
static bool overlayNeedsFullPaint = true;
static bool modeButtonWasDown = false;
static bool modeButtonLongHandled = false;
static uint32_t modeButtonDownMs = 0;
static uint32_t lastModeButtonEventMs = 0;
static int imageOffsetX = 0;
static int imageOffsetY = 0;
static int videoX = 0;
static int videoY = 0;
static int videoW = DISPLAY_WIDTH;
static int videoH = DISPLAY_HEIGHT;
static char fpsText[16] = "FPS:0";
static char topRightText[18] = "FPS:0";
static char bottomLeftText[24] = "RSSI:--";
static char bottomRightText[28] = "ERR:0";
static char modeText[16] = "FAST";
static char ledText[10] = "LED:OFF";
static char drawnTopRightText[18] = "";
static char drawnModeText[16] = "";
static char drawnLedText[10] = "";
static char drawnBottomLeftText[24] = "";
static char drawnBottomRightText[28] = "";

static const char *modeName(uint8_t mode) {
#if ENABLE_TURBO_USER_MODE
  if (mode == MODE_TURBO) return "TURBO";
#endif
  if (mode == MODE_QUALITY) return "QUALITY";
  return "FAST";
}

static uint8_t nextMode(uint8_t mode) {
#if ENABLE_TURBO_USER_MODE
  if (mode == MODE_TURBO) return MODE_FAST;
  if (mode == MODE_FAST) return MODE_QUALITY;
  return MODE_TURBO;
#else
  return mode == MODE_FAST ? MODE_QUALITY : MODE_FAST;
#endif
}

static uint8_t sanitizeMode(uint8_t mode) {
#if ENABLE_TURBO_USER_MODE
  if (mode == MODE_TURBO) return MODE_TURBO;
#endif
  return mode == MODE_QUALITY ? MODE_QUALITY : MODE_FAST;
}

static void drawCentered(const char *text, int16_t y, uint16_t color) {
  int16_t x1, y1;
  uint16_t width, height;
  tft.getTextBounds(text, 0, y, &x1, &y1, &width, &height);
  tft.setCursor((DISPLAY_WIDTH - width) / 2, y);
  tft.setTextColor(color);
  tft.print(text);
}

static void drawBootSplash() {
  tft.fillScreen(UI_COLOR_BG);
  const int16_t x = (DISPLAY_WIDTH - BOOT_SPLASH_WIDTH) / 2;
  const int16_t y = (DISPLAY_HEIGHT - BOOT_SPLASH_HEIGHT) / 2;
  tft.drawRGBBitmap(x, y, bootSplash565, BOOT_SPLASH_WIDTH, BOOT_SPLASH_HEIGHT);
  delay(BOOT_SPLASH_MS);
}

static void drawStatusScreen(const char *message, uint16_t color) {
  tft.fillScreen(UI_COLOR_BG);
  tft.setTextWrap(false);
  tft.drawFastHLine(42, 70, DISPLAY_WIDTH - 84, UI_COLOR_FRAME);
  tft.drawFastHLine(68, 166, DISPLAY_WIDTH - 136, UI_COLOR_FRAME);
  tft.drawFastVLine(38, 74, 12, UI_COLOR_ACCENT);
  tft.drawFastVLine(DISPLAY_WIDTH - 39, 74, 12, UI_COLOR_SECONDARY);
  tft.setTextSize(1);
  drawCentered("RC FPV CAMERA", 54, UI_COLOR_TEXT);
  tft.setTextSize(1);
  drawCentered("LINK STATUS", 86, UI_COLOR_MUTED);
  drawCentered(message, 108, color);
  char line[32];
  snprintf(line, sizeof(line), "MODE %s", modeName(selectedMode));
  drawCentered(line, 136, UI_COLOR_ACCENT);
  drawCentered("WAITING UDP VIDEO", 154, UI_COLOR_MUTED);
}

static void initDisplay() {
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(DISPLAY_WIDTH, DISPLAY_HEIGHT);
  tft.setRotation(DISPLAY_ROTATION);
  tft.setSPISpeed(DISPLAY_SPI_HZ);
  tft.setTextWrap(false);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
  drawBootSplash();
  drawStatusScreen("STARTING LINK", UI_COLOR_ACCENT);
}

static void updateOverlayValues() {
  const uint32_t now = millis();
  if (now - lastOverlayFastMs >= OVERLAY_FAST_UPDATE_MS) {
    lastOverlayFastMs = now;
    snprintf(fpsText, sizeof(fpsText), "FPS:%lu", fpsDisplay);
    snprintf(topRightText, sizeof(topRightText), "%s", fpsText);
  }
  if (now - lastOverlayStatsMs < OVERLAY_STATS_UPDATE_MS) return;
  lastOverlayStatsMs = now;
  const uint32_t totalErrors = packetErrors + decodeErrors + incompleteFrames;
  snprintf(bottomLeftText, sizeof(bottomLeftText), "RSSI:%d", WiFi.RSSI());
  snprintf(bottomRightText, sizeof(bottomRightText), "ERR:%lu", totalErrors);
  snprintf(modeText, sizeof(modeText), "Q:%s", modeName(selectedMode));
  snprintf(ledText, sizeof(ledText), "LED:%s", ledEnabled ? "ON" : "OFF");
}

static void printFixedCell(int16_t x, int16_t y, int16_t w, const char *text, char *lastText,
                           size_t lastTextSize, uint16_t color, bool force) {
  if (!force && strncmp(text, lastText, lastTextSize) == 0) return;
  tft.fillRect(x, y, w, 8, UI_COLOR_PANEL);
  tft.setTextSize(1);
  tft.setTextColor(color, UI_COLOR_PANEL);
  tft.setCursor(x, y);
  tft.print(text);
  snprintf(lastText, lastTextSize, "%s", text);
}

static void drawReticle() {
  const int16_t cx = videoX + videoW / 2;
  const int16_t cy = videoY + videoH / 2;
  tft.drawPixel(cx, cy, UI_COLOR_TEXT);
  tft.drawFastHLine(cx - 12, cy, 7, UI_COLOR_ACCENT);
  tft.drawFastHLine(cx + 6, cy, 7, UI_COLOR_ACCENT);
  tft.drawFastVLine(cx, cy - 12, 7, UI_COLOR_ACCENT);
  tft.drawFastVLine(cx, cy + 6, 7, UI_COLOR_ACCENT);
}

static void drawOverlayBars(bool force) {
  if (!ENABLE_OVERLAY) return;
  updateOverlayValues();

  if (force || overlayNeedsFullPaint) {
    tft.fillRect(0, 0, DISPLAY_WIDTH, HUD_TOP_H, UI_COLOR_PANEL);
    tft.fillRect(0, DISPLAY_HEIGHT - HUD_BOTTOM_H, DISPLAY_WIDTH, HUD_BOTTOM_H, UI_COLOR_PANEL);
    tft.drawFastHLine(0, HUD_TOP_H - 1, DISPLAY_WIDTH, UI_COLOR_FRAME);
    tft.drawFastHLine(0, DISPLAY_HEIGHT - HUD_BOTTOM_H, DISPLAY_WIDTH, UI_COLOR_FRAME);
    tft.setTextSize(1);
    tft.setTextColor(UI_COLOR_ACCENT, UI_COLOR_PANEL);
    tft.setCursor(4, 3);
    tft.print("LIVE");
    tft.setTextColor(UI_COLOR_TEXT, UI_COLOR_PANEL);
    drawCentered("RC FPV CAMERA", 3, UI_COLOR_TEXT);
    drawnTopRightText[0] = '\0';
    drawnModeText[0] = '\0';
    drawnLedText[0] = '\0';
    drawnBottomLeftText[0] = '\0';
    drawnBottomRightText[0] = '\0';
  }

  printFixedCell(DISPLAY_WIDTH - 50, 3, 48, topRightText, drawnTopRightText,
                 sizeof(drawnTopRightText), UI_COLOR_TEXT, force);
  printFixedCell(4, DISPLAY_HEIGHT - 13, 58, modeText, drawnModeText,
                 sizeof(drawnModeText), UI_COLOR_ACCENT, force);
  printFixedCell(74, DISPLAY_HEIGHT - 13, 58, bottomLeftText, drawnBottomLeftText,
                 sizeof(drawnBottomLeftText), UI_COLOR_TEXT, force);
  printFixedCell(146, DISPLAY_HEIGHT - 13, 38, bottomRightText, drawnBottomRightText,
                 sizeof(drawnBottomRightText), UI_COLOR_MUTED, force);
  printFixedCell(192, DISPLAY_HEIGHT - 13, 46, ledText, drawnLedText,
                 sizeof(drawnLedText), ledEnabled ? UI_COLOR_ACCENT : UI_COLOR_MUTED, force);
  overlayNeedsFullPaint = false;
}

static void drawOverlayReticle() {
  if (!ENABLE_OVERLAY) return;
  drawReticle();
}

static void closeUdpSocket() {
  if (udpSocket >= 0) close(udpSocket);
  udpSocket = -1;
}

static bool openUdpSocket() {
  closeUdpSocket();
  udpSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (udpSocket < 0) return false;
  const int flags = fcntl(udpSocket, F_GETFL, 0);
  if (flags >= 0) fcntl(udpSocket, F_SETFL, flags | O_NONBLOCK);
  const int receiveBufferSize = UDP_RECEIVE_BUFFER_BYTES;
  setsockopt(udpSocket, SOL_SOCKET, SO_RCVBUF, &receiveBufferSize, sizeof(receiveBufferSize));
  sockaddr_in localAddress = {};
  localAddress.sin_family = AF_INET;
  localAddress.sin_port = htons(UDP_PORT);
  localAddress.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(udpSocket, reinterpret_cast<const sockaddr *>(&localAddress), sizeof(localAddress)) < 0) {
    closeUdpSocket();
    return false;
  }
  cameraControlAddress.sin_family = AF_INET;
  cameraControlAddress.sin_port = htons(UDP_CONTROL_PORT);
  cameraControlAddress.sin_addr.s_addr = inet_addr("192.168.4.1");
  return true;
}

static void sendControlCommand(uint8_t command, uint8_t value, bool force) {
  if (udpSocket < 0) return;
  const uint32_t now = millis();
  if (!force && now - lastModeSendMs < 500) return;
  lastModeSendMs = now;
  const ControlPacket packet = { CONTROL_MAGIC, CONTROL_PROTOCOL_VERSION, command, value, 0 };
  sendto(udpSocket, &packet, sizeof(packet), MSG_DONTWAIT,
         reinterpret_cast<const sockaddr *>(&cameraControlAddress), sizeof(cameraControlAddress));
}

static void sendModeCommand(uint8_t mode, bool force) {
  sendControlCommand(CONTROL_CMD_MODE, sanitizeMode(mode), force);
}

static void sendLedCommand(bool enabled, bool force) {
  sendControlCommand(CONTROL_CMD_LED, enabled ? 1 : 0, force);
}

static void setSelectedMode(uint8_t mode, bool save) {
  mode = sanitizeMode(mode);
  if (mode == selectedMode) return;
  selectedMode = mode;
  displayedMode = mode;
  if (save) prefs.putUChar("mode", selectedMode);
  overlayNeedsFullPaint = true;
  sendModeCommand(selectedMode, true);
}

static void toggleLed() {
  ledEnabled = !ledEnabled;
  prefs.putBool("led", ledEnabled);
  overlayNeedsFullPaint = true;
  sendLedCommand(ledEnabled, true);
}

static void loadSelectedMode() {
  prefs.begin("fpv", false);
  const uint8_t stored = prefs.getUChar("mode", DEFAULT_MODE);
  selectedMode = sanitizeMode(stored);
  displayedMode = selectedMode;
  ledEnabled = prefs.getBool("led", false);
}

static void pollModeButton() {
  if (!ENABLE_MODE_BUTTON) return;
  const uint32_t now = millis();
  const bool down = digitalRead(MODE_BUTTON_PIN) == LOW;
  if (now - lastModeButtonEventMs < MODE_BUTTON_DEBOUNCE_MS) return;
  if (down && !modeButtonWasDown) {
    lastModeButtonEventMs = now;
    modeButtonDownMs = now;
    modeButtonLongHandled = false;
  } else if (down && !modeButtonLongHandled && now - modeButtonDownMs >= MODE_BUTTON_LONG_PRESS_MS) {
    lastModeButtonEventMs = now;
    modeButtonLongHandled = true;
    toggleLed();
  } else if (!down && modeButtonWasDown && !modeButtonLongHandled) {
    lastModeButtonEventMs = now;
    setSelectedMode(nextMode(selectedMode), true);
  }
  modeButtonWasDown = down;
}

static bool connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  if (WIFI_SLEEP_OFF) {
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
  }
  const IPAddress local(192, 168, 4, 2);
  const IPAddress gateway(192, 168, 4, 1);
  const IPAddress subnet(255, 255, 255, 0);
  WiFi.config(local, gateway, subnet);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD, WIFI_AP_CHANNEL);
  const uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < WIFI_CONNECT_TIMEOUT_MS) vTaskDelay(pdMS_TO_TICKS(25));
  if (WiFi.status() != WL_CONNECTED) return false;
  if (WIFI_MAX_TX_POWER) WiFi.setTxPower(WIFI_POWER_19_5dBm);
  if (!openUdpSocket()) return false;
  Serial.println("[LINK] WiFi+UDP ready");
  sendModeCommand(selectedMode, true);
  sendLedCommand(ledEnabled, true);
  return true;
}

static void returnFreeBuffer(FrameSlot *slot) {
  if (slot) xQueueSend(freeBufferQueue, &slot, portMAX_DELAY);
}

static uint16_t countReceivedChunks() {
  return static_cast<uint16_t>(__builtin_popcountll(receivedChunks));
}

static void discardAssembly(bool incomplete) {
  if (incomplete && assemblySlot) {
    ++framesDropped;
    ++incompleteFrames;
    if (assemblyTotalChunks > 0) udpPacketsLost += assemblyTotalChunks - countReceivedChunks();
  }
  if (assemblySlot) returnFreeBuffer(assemblySlot);
  assemblySlot = nullptr;
  assemblyTotalChunks = 0;
  receivedChunks = 0;
  receivedBytes = 0;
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
  assemblyTimestampMs = header.timestampMs;
  assemblyMode = header.mode;
  assemblyStartedMs = millis();
  receivedChunks = 0;
  receivedBytes = 0;
}

static void completeAssembly() {
  const uint32_t now = millis();
  const uint32_t clockOffset = now - assemblyTimestampMs;
  if (!haveClockOffset || clockOffset < minimumClockOffset) {
    minimumClockOffset = clockOffset;
    haveClockOffset = true;
  }
  const uint32_t relativeDelay = clockOffset - minimumClockOffset;
  latencyEstimateMs = (now - assemblyStartedMs) + relativeDelay;
  assemblySlot->length = assemblyFrameSize;
  assemblySlot->timestampMs = assemblyTimestampMs;
  assemblySlot->mode = assemblyMode;
  FrameSlot *completed = assemblySlot;
  assemblySlot = nullptr;
  ++framesReceived;
  publishLatestFrame(completed);
}

static void processPacket(const uint8_t *packet, size_t packetLength) {
  constexpr size_t payloadCapacity = UDP_PACKET_SIZE - sizeof(UdpFrameHeader);
  ++udpPacketsReceived;
  if (packetLength < sizeof(UdpFrameHeader)) { ++packetErrors; return; }

  UdpFrameHeader header;
  memcpy(&header, packet, sizeof(header));
  if (header.magic != UDP_MAGIC || header.version != UDP_PROTOCOL_VERSION ||
      header.payloadSize != packetLength - sizeof(header) || header.totalChunks == 0 ||
      header.totalChunks > 64 || header.chunkIndex >= header.totalChunks ||
      header.frameSize < 4 || header.frameSize > JPEG_BUFFER_SIZE || header.payloadSize > payloadCapacity ||
      header.mode > MODE_QUALITY) {
    ++packetErrors;
    return;
  }

  if (!haveFrameId || isNewerFrame(header.frameId, latestFrameId)) beginNewestFrame(header);
  else if (header.frameId != latestFrameId) return;
  if (!assemblySlot) return;
  if (header.frameSize != assemblyFrameSize || header.totalChunks != assemblyTotalChunks ||
      header.timestampMs != assemblyTimestampMs || header.mode != assemblyMode) {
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
  if (receivedBytes != assemblyFrameSize || assemblySlot->data[0] != 0xFF || assemblySlot->data[1] != 0xD8 ||
      assemblySlot->data[assemblyFrameSize - 2] != 0xFF || assemblySlot->data[assemblyFrameSize - 1] != 0xD9) {
    discardAssembly(true);
    return;
  }
  completeAssembly();
}

static void udpReceiverTask(void *) {
  uint32_t nextReconnectMs = 0;
  for (;;) {
    if (WiFi.status() != WL_CONNECTED || udpSocket < 0) {
      if (assemblySlot) discardAssembly(false);
      closeUdpSocket();
      if (millis() >= nextReconnectMs) {
        if (!connectWiFi()) nextReconnectMs = millis() + RECONNECT_DELAY_MS;
        else nextReconnectMs = 0;
      }
      vTaskDelay(1);
      continue;
    }

    bool receivedAny = false;
    for (;;) {
      const ssize_t packetLength = recvfrom(udpSocket, packetBuffer, sizeof(packetBuffer), MSG_DONTWAIT, nullptr, nullptr);
      if (packetLength <= 0) break;
      receivedAny = true;
      processPacket(packetBuffer, static_cast<size_t>(packetLength));
    }
    if (assemblySlot && millis() - assemblyStartedMs > FRAME_TIMEOUT_MS) discardAssembly(true);
    if (!receivedAny) vTaskDelay(1);
    else taskYIELD();
  }
}

static int drawJpegBlock(JPEGDRAW *block) {
  int sourceX = 0;
  int sourceY = 0;
  int targetX = block->x + imageOffsetX;
  int targetY = block->y + imageOffsetY;
  int width = block->iWidth;
  int height = block->iHeight;
  if (targetX < videoX) { sourceX = videoX - targetX; width -= sourceX; targetX = videoX; }
  if (targetY < videoY) { sourceY = videoY - targetY; height -= sourceY; targetY = videoY; }
  if (targetX + width > videoX + videoW) width = videoX + videoW - targetX;
  if (targetY + height > videoY + videoH) height = videoY + videoH - targetY;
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
  if (ENABLE_OVERLAY) {
    videoX = 0;
    videoY = HUD_TOP_H;
    videoW = DISPLAY_WIDTH;
    videoH = DISPLAY_HEIGHT - HUD_TOP_H - HUD_BOTTOM_H;
  } else {
    videoX = 0;
    videoY = 0;
    videoW = DISPLAY_WIDTH;
    videoH = DISPLAY_HEIGHT;
  }
  imageOffsetX = videoX + (videoW - jpeg.getWidth()) / 2;
  imageOffsetY = videoY + (videoH - jpeg.getHeight()) / 2;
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
  Serial.printf("[BOOT] %s %s\n", FW_NAME, FW_VERSION);
  loadSelectedMode();
  if (ENABLE_MODE_BUTTON) pinMode(MODE_BUTTON_PIN, INPUT_PULLUP);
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
  pollModeButton();
  const uint32_t now = millis();

  FrameSlot *slot = nullptr;
  if (xQueueReceive(frameQueue, &slot, pdMS_TO_TICKS(1)) == pdTRUE) {
    ++decodeWindowFrames;
    displayedMode = slot->mode;
    if (!decodeAndDraw(slot)) {
      ++decodeErrors;
    } else {
      ++framesDisplayed;
      ++displayWindowFrames;
      if (ENABLE_OVERLAY && (overlayNeedsFullPaint || now - lastOverlayFastMs >= OVERLAY_FAST_UPDATE_MS ||
          now - lastOverlayStatsMs >= OVERLAY_STATS_UPDATE_MS)) {
        drawOverlayBars(overlayNeedsFullPaint);
      }
      drawOverlayReticle();
    }
    returnFreeBuffer(slot);
  }

  if (ENABLE_OVERLAY && overlayNeedsFullPaint) {
    drawOverlayBars(true);
  }

  if (now - fpsWindowMs >= 1000) {
    fpsDecode = decodeWindowFrames * 1000UL / (now - fpsWindowMs);
    fpsDisplay = displayWindowFrames * 1000UL / (now - fpsWindowMs);
    decodeWindowFrames = 0;
    displayWindowFrames = 0;
    fpsWindowMs = now;
  }
  if (now - lastStatsLogMs >= DEBUG_STATS_INTERVAL_MS) {
    lastStatsLogMs = now;
    Serial.printf("[STAT] %s dec:%lu dsp:%lu rx:%lu drop:%lu lost:%lu inc:%lu err:%lu rssi:%d lat~:%lums\n",
                  modeName(displayedMode), fpsDecode, fpsDisplay, framesReceived, framesDropped,
                  udpPacketsLost, incompleteFrames, packetErrors + decodeErrors, WiFi.RSSI(), latencyEstimateMs);
  }
  vTaskDelay(1);
}
