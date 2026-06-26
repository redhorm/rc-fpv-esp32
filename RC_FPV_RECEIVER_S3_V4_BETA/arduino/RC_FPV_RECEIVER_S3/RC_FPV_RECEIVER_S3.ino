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
#include <Adafruit_NeoPixel.h>

#include "config.h"
#include "boot_splash.h"
#include "ctrl_protocol.h"
#include "imu_packet.h"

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

static_assert(sizeof(UdpFrameHeader) == 24, "Unexpected UDP header size");
static_assert(FRAME_QUEUE_SIZE == 1, "V2 requires a one-frame queue");
static_assert(JPEG_BUFFER_COUNT == 2, "One assembly buffer plus one display buffer required");

static Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);
static JPEGDEC jpeg;
static Preferences prefs;
#if ENABLE_RGB_STATUS_LED
static Adafruit_NeoPixel rgbStatusLed(1, RGB_STATUS_PIN, NEO_GRB + NEO_KHZ800);
#endif
static int udpSocket = -1;
static int ctrlSocket = -1;
static int imuSocket = -1;
static sockaddr_in cameraControlAddress = {};
static uint8_t packetBuffer[UDP_PACKET_SIZE];
static uint8_t ctrlBuffer[128];
static uint8_t imuBuffer[64];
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
static uint32_t lastPingMs = 0;
static uint32_t lastTelemetryMs = 0;
static uint32_t lastControlRxMs = 0;
static uint32_t lastSafeTickMs = 0;
static uint8_t displayedMode = DEFAULT_MODE;
static uint8_t selectedMode = DEFAULT_MODE;
static uint8_t sensorProfile = SENSOR_PROFILE_DEFAULT;
static uint8_t viewRotation = DEFAULT_ROTATION;
static uint8_t fitMode = DEFAULT_FIT_MODE;
static uint8_t hudMode = DEFAULT_HUD_MODE;
static uint8_t lkgMode = DEFAULT_MODE;
static uint8_t lkgHudMode = DEFAULT_HUD_MODE;
static bool ledEnabled = false;
static bool safeRestoreNotice = false;
static bool inProbation = false;
static uint32_t probationStartedMs = 0;
static uint8_t probationBadCount = 0;
static uint16_t ctrlSeq = 1;
static uint32_t cameraSessionId = 0;
static uint16_t lastPingSeq = 0;
static uint32_t lastPingSentMs = 0;
static uint32_t ctrlRttMs = 0;
static uint32_t ctrlAckTimeouts = 0;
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
static char imuText[24] = "";
static char modeText[16] = "FAST";
static char ledText[10] = "LED:OFF";
static char imgText[14] = "IMG:DEF";
static char drawnTopRightText[18] = "";
static char drawnModeText[16] = "";
static char drawnLedText[10] = "";
static char drawnBottomLeftText[24] = "";
static char drawnBottomRightText[28] = "";
static char drawnImuText[24] = "";

#if ENABLE_V4_IMU_HUD
enum ImuRxStatus : uint8_t {
  IMU_RX_OFF,
  IMU_RX_OK,
  IMU_RX_TIMEOUT,
  IMU_RX_NOT_FOUND,
  IMU_RX_BAD_PACKET
};

static bool imuHudEnabled = true;
static bool imuTiltWarnEnabled = true;
static ImuRxStatus imuStatus = IMU_RX_OFF;
static int16_t imuRollDeg10 = 0;
static int16_t imuPitchDeg10 = 0;
static int16_t imuTempDeg10 = 0;
static int16_t imuZeroRollDeg10 = 0;
static int16_t imuZeroPitchDeg10 = 0;
static uint8_t imuMountMode = 0;
static bool imuSwapAxes = false;
static bool imuInvertRoll = false;
static bool imuInvertPitch = false;
static uint16_t imuLastSeq = 0;
static uint32_t lastImuPacketMs = 0;
static uint32_t lastImuHudMs = 0;
static uint32_t lastImuFullDrawMs = 0;
static uint32_t imuPacketsReceived = 0;
static uint32_t imuPacketsWindow = 0;
static uint32_t imuPacketHz = 0;
static uint32_t imuHzWindowMs = 0;
static int16_t lastDrawnOffroadRollDeg10 = 32767;
static int16_t lastDrawnOffroadPitchDeg10 = 32767;
static bool offroadStaticDrawn = false;
static bool imuSmoothReady = false;
static float imuSmoothRollDeg10 = 0.0f;
static float imuSmoothPitchDeg10 = 0.0f;
#endif

// =========================
// V3.1 additive premium layer
// Receiver-only, 1 Hz, never inside UDP/JPEG/frame critical path.
// =========================

enum LinkBadge : uint8_t {
  LINK_GOOD,
  LINK_WEAK,
  LINK_CRITICAL
};

struct V31SessionStats {
  uint32_t startedMs;
  uint32_t samples;
  uint32_t fpsSum;
  uint32_t minFps;
  uint32_t maxFps;
  int8_t minRssi;
  uint32_t startFramesReceived;
  uint32_t startFramesDropped;
  uint32_t startUdpPacketsLost;
  uint32_t startIncompleteFrames;
  uint32_t startPacketErrors;
  uint32_t startDecodeErrors;
  uint16_t menuOpens;
  uint16_t modeChanges;
  uint16_t safeRestores;
};

static bool v31LinkBadgeEnabled = true;
static LinkBadge v31LinkBadge = LINK_CRITICAL;
static LinkBadge v31CandidateBadge = LINK_CRITICAL;
static uint8_t v31LinkScore = 0;
static char v31LinkShortText[8] = "CRIT";
static uint32_t v31LastLinkMs = 0;
static uint32_t v31PrevFramesDropped = 0;
static uint32_t v31PrevUdpPacketsLost = 0;
static uint32_t v31PrevIncompleteFrames = 0;
static uint32_t v31PrevPacketErrors = 0;
static uint32_t v31PrevDecodeErrors = 0;
static uint8_t v31BadgeTrendSamples = 0;
static V31SessionStats v31Session = {};
static LinkBadge rgbStatusBadge = LINK_CRITICAL;
static bool rgbStatusLedReady = false;

static uint8_t backlightPercent = DEFAULT_BACKLIGHT_PERCENT;
static bool idleDimEnabled = BACKLIGHT_IDLE_DIM_DEFAULT;
static bool backlightDimmed = false;
static uint32_t lastUserInputMs = 0;

struct PendingControl {
  bool active;
  uint16_t seq;
  uint16_t cmd;
  uint8_t value;
  uint8_t retries;
  uint32_t lastSentMs;
};

static PendingControl pendingControl = {};

static void servicePendingControl();

enum ButtonEvent : uint8_t {
  BTN_NONE,
  BTN_SHORT,
  BTN_DOUBLE,
  BTN_LONG,
  BTN_VERY_LONG
};

enum PitState : uint8_t {
  NORMAL_VIEW,
  MENU_OPEN,
  MENU_SUBPAGE,
  MENU_REPORT,
  MENU_OFFROAD_LEVEL,
  MENU_IMU_STATUS
};

enum PitItem : uint8_t {
  PIT_DRIVE,
  PIT_OFFROAD,
  PIT_DISPLAY,
  PIT_DIAG,
  PIT_SYSTEM,
  PIT_BACK,
  PIT_ITEM_COUNT
};

enum PitSubpage : uint8_t {
  SUB_NONE,
  SUB_QUALITY,
  SUB_IMAGE,
  SUB_HUD,
  SUB_VIEW,
  SUB_OFFROAD,
  SUB_MOUNT,
  SUB_DISPLAY,
  SUB_LED,
  SUB_DIAG,
  SUB_SYSTEM
};

enum QuickItem : uint8_t {
  QUICK_OFFROAD_LEVEL,
  QUICK_ZERO_LEVEL,
  QUICK_IMU_HUD,
  QUICK_QUALITY,
  QUICK_LED,
  QUICK_DISPLAY,
  QUICK_DIAG,
  QUICK_EXIT,
  QUICK_ITEM_COUNT
};

static PitState pitState = NORMAL_VIEW;
static PitSubpage pitSubpage = SUB_NONE;
static uint8_t pitSelected = 0;
static uint8_t pitOption = 0;
static bool quickMenuActive = false;
static uint32_t pitLastInputMs = 0;
static bool pitNeedsRedraw = false;
static bool buttonStableDown = false;
static bool buttonRawDown = false;
static uint32_t buttonRawChangedMs = 0;
static uint32_t buttonPressedMs = 0;
static bool pendingSingleClick = false;
static uint32_t pendingSingleClickMs = 0;
static bool suppressNextRelease = false;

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

static const char *sensorProfileName(uint8_t profile) {
  if (profile == SENSOR_PROFILE_DAY) return "DAY";
  if (profile == SENSOR_PROFILE_INDOOR) return "IN";
  if (profile == SENSOR_PROFILE_NIGHT) return "NIGHT";
  if (profile == SENSOR_PROFILE_SETUP) return "SET";
  return "DEF";
}

static const char *pitItemName(uint8_t item) {
  switch (item) {
    case PIT_DRIVE: return "DRIVE";
    case PIT_OFFROAD: return "OFFROAD";
    case PIT_DISPLAY: return "DISPLAY";
    case PIT_DIAG: return "DIAG";
    case PIT_SYSTEM: return "SYSTEM";
    case PIT_BACK: return "BACK";
    default: return "";
  }
}

static bool imuUiAvailable();

static uint8_t fullMenuCount() {
  return imuUiAvailable() ? 6 : 5;
}

static uint8_t fullMenuItemAt(uint8_t index) {
  if (imuUiAvailable()) {
    static const uint8_t items[] = { PIT_DRIVE, PIT_OFFROAD, PIT_DISPLAY, PIT_DIAG, PIT_SYSTEM, PIT_BACK };
    return items[index < sizeof(items) ? index : sizeof(items) - 1];
  }
  static const uint8_t items[] = { PIT_DRIVE, PIT_DISPLAY, PIT_DIAG, PIT_SYSTEM, PIT_BACK };
  return items[index < sizeof(items) ? index : sizeof(items) - 1];
}

static const char *quickItemName(uint8_t item) {
  switch (item) {
    case QUICK_OFFROAD_LEVEL: return "OFFROAD LEVEL";
    case QUICK_ZERO_LEVEL: return "ZERO LEVEL";
    case QUICK_IMU_HUD: return "IMU HUD";
    case QUICK_QUALITY: return "QUALITY";
    case QUICK_LED: return "LED";
    case QUICK_DISPLAY: return "DISPLAY";
    case QUICK_DIAG: return "DIAG";
    case QUICK_EXIT: return "BACK";
    default: return "";
  }
}

static uint8_t quickMenuCount() {
  return imuUiAvailable() ? 6 : 5;
}

static uint8_t quickMenuItemAt(uint8_t index) {
  if (imuUiAvailable()) {
    static const uint8_t items[] = { QUICK_OFFROAD_LEVEL, QUICK_ZERO_LEVEL, QUICK_IMU_HUD, QUICK_QUALITY, QUICK_LED, QUICK_EXIT };
    return items[index < sizeof(items) ? index : sizeof(items) - 1];
  }
  static const uint8_t items[] = { QUICK_QUALITY, QUICK_LED, QUICK_DISPLAY, QUICK_DIAG, QUICK_EXIT };
  return items[index < sizeof(items) ? index : sizeof(items) - 1];
}

static uint8_t currentQualityOption() {
  return selectedMode == MODE_QUALITY ? 1 : 0;
}

static uint8_t currentImageOption() {
  return sensorProfile <= SENSOR_PROFILE_SETUP ? sensorProfile : SENSOR_PROFILE_DEFAULT;
}

static uint8_t currentHudOption() {
  if (hudMode == HUD_OFF) return 0;
  if (hudMode == HUD_FULL) return 2;
  if (hudMode == HUD_DEBUG) return 3;
  return 1;
}

static uint8_t currentViewOption() {
  if (fitMode == FIT_NATIVE) return 3;
  if (viewRotation == 0) return 0;
  if (viewRotation == 2) return 1;
  return 2;
}

static uint8_t currentDisplayOption() {
  if (backlightPercent >= 95) return 0;
  if (backlightPercent >= 70) return 1;
  if (backlightPercent >= 50) return 2;
  if (backlightPercent >= 30) return 3;
  return 4;
}

static uint8_t currentOffroadOption() {
  return 0;
}

static uint8_t currentDiagOption() {
  return 1;
}

static const char *qualityOptionName(uint8_t option) {
  return option == 1 ? "QUALITY" : "FAST";
}

static const char *imageOptionName(uint8_t option) {
  if (option == SENSOR_PROFILE_DAY) return "DAY";
  if (option == SENSOR_PROFILE_INDOOR) return "INDOOR";
  if (option == SENSOR_PROFILE_NIGHT) return "NIGHT";
  if (option == SENSOR_PROFILE_SETUP) return "SETUP";
  return "DEFAULT";
}

static const char *hudOptionName(uint8_t option) {
  if (option == 0) return "OFF";
  if (option == 2) return "FULL";
  if (option == 3) return "DEBUG";
  return "LIGHT";
}

static const char *viewOptionName(uint8_t option) {
  if (option == 0) return "ROTATION 0";
  if (option == 1) return "ROTATION 180";
  if (option == 3) return "FIT NATIVE";
  return "FIT CROP";
}

static const char *ledOptionName(uint8_t option) {
  if (option == 0) return "LED ON";
  if (option == 1) return "LED OFF";
  return "TOGGLE LED";
}

static const char *displayOptionName(uint8_t option) {
  if (option == 0) return "BRIGHT 100";
  if (option == 1) return "BRIGHT 80";
  if (option == 2) return "BRIGHT 60";
  if (option == 3) return "BRIGHT 35";
  static char idleLine[18];
  snprintf(idleLine, sizeof(idleLine), "IDLE DIM %s", idleDimEnabled ? "ON" : "OFF");
  return idleLine;
}

static const char *offroadOptionName(uint8_t option) {
#if ENABLE_V4_IMU_HUD
  if (option == 0) return "OFFROAD LEVEL";
  if (option == 1) return "ZERO LEVEL";
  if (option == 2) return "MOUNT SETUP";
  if (option == 3) {
    static char hudLine[18];
    snprintf(hudLine, sizeof(hudLine), "IMU HUD %s", imuHudEnabled ? "ON" : "OFF");
    return hudLine;
  }
  if (option == 4) {
    static char tiltLine[20];
    snprintf(tiltLine, sizeof(tiltLine), "TILT WARN %s", imuTiltWarnEnabled ? "ON" : "OFF");
    return tiltLine;
  }
  return "BACK";
#else
  return option == 0 ? "BACK" : "";
#endif
}

static const char *mountOptionName(uint8_t option) {
#if ENABLE_V4_IMU_HUD
  if (option == 0) return "NORMAL";
  if (option == 1) return "ROTATE 180";
  if (option == 2) {
    static char swapLine[20];
    snprintf(swapLine, sizeof(swapLine), "SWAP AXES %s", imuSwapAxes ? "ON" : "OFF");
    return swapLine;
  }
  if (option == 3) {
    static char rollLine[22];
    snprintf(rollLine, sizeof(rollLine), "INVERT ROLL %s", imuInvertRoll ? "ON" : "OFF");
    return rollLine;
  }
  if (option == 4) {
    static char pitchLine[23];
    snprintf(pitchLine, sizeof(pitchLine), "INVERT PITCH %s", imuInvertPitch ? "ON" : "OFF");
    return pitchLine;
  }
  return "BACK";
#else
  return option == 0 ? "BACK" : "";
#endif
}

static const char *diagOptionName(uint8_t option) {
  if (option == 0) {
    static char badgeLine[22];
    snprintf(badgeLine, sizeof(badgeLine), "LINK BADGE %s", v31LinkBadgeEnabled ? "ON" : "OFF");
    return badgeLine;
  }
  if (option == 1) return "SESSION REPORT";
  if (option == 2) return "RESET SESSION";
#if ENABLE_V4_IMU_HUD
  if (option == 3 && imuUiAvailable()) return "IMU STATUS";
  if (option == 3) return "VERSION INFO";
  return "BACK";
#else
  return "";
#endif
}

static const char *systemOptionName(uint8_t option) {
  if (option == 0) return "SAFE RESTORE";
  if (option == 1) return "RESET SESSION";
  return "BACK";
}

static uint8_t subpageOptionCount(PitSubpage page) {
  if (page == SUB_QUALITY) return 2;
  if (page == SUB_IMAGE) return 5;
  if (page == SUB_HUD) return 4;
  if (page == SUB_VIEW) return 4;
  if (page == SUB_OFFROAD) return ENABLE_V4_IMU_HUD ? 6 : 1;
  if (page == SUB_MOUNT) return ENABLE_V4_IMU_HUD ? 6 : 1;
  if (page == SUB_DISPLAY) return 5;
  if (page == SUB_LED) return 3;
  if (page == SUB_DIAG) return (ENABLE_V4_IMU_HUD && imuUiAvailable()) ? 5 : 4;
  if (page == SUB_SYSTEM) return 3;
  return 0;
}

static const char *subpageTitle(PitSubpage page) {
  if (page == SUB_QUALITY) return "QUALITY";
  if (page == SUB_IMAGE) return "IMAGE";
  if (page == SUB_HUD) return "HUD";
  if (page == SUB_VIEW) return "VIEW";
  if (page == SUB_OFFROAD) return "OFFROAD";
  if (page == SUB_MOUNT) return "MOUNT SETUP";
  if (page == SUB_DISPLAY) return "DISPLAY";
  if (page == SUB_LED) return "LED";
  if (page == SUB_DIAG) return "DIAG";
  if (page == SUB_SYSTEM) return "SYSTEM";
  return "PIT STOP MENU";
}

static const char *subpageOptionName(PitSubpage page, uint8_t option) {
  if (page == SUB_QUALITY) return qualityOptionName(option);
  if (page == SUB_IMAGE) return imageOptionName(option);
  if (page == SUB_HUD) return hudOptionName(option);
  if (page == SUB_VIEW) return viewOptionName(option);
  if (page == SUB_OFFROAD) return offroadOptionName(option);
  if (page == SUB_MOUNT) return mountOptionName(option);
  if (page == SUB_DISPLAY) return displayOptionName(option);
  if (page == SUB_LED) return ledOptionName(option);
  if (page == SUB_DIAG) return diagOptionName(option);
  if (page == SUB_SYSTEM) return systemOptionName(option);
  return "";
}

static bool hudVisible() {
  return ENABLE_OVERLAY && hudMode != HUD_OFF;
}

static void drawCentered(const char *text, int16_t y, uint16_t color) {
  int16_t x1, y1;
  uint16_t width, height;
  tft.getTextBounds(text, 0, y, &x1, &y1, &width, &height);
  tft.setCursor((DISPLAY_WIDTH - width) / 2, y);
  tft.setTextColor(color);
  tft.print(text);
}

static void drawMenuConfirm(const char *message) {
  tft.fillRoundRect(38, 176, DISPLAY_WIDTH - 76, 28, 5, UI_COLOR_PANEL);
  tft.drawRoundRect(38, 176, DISPLAY_WIDTH - 76, 28, 5, UI_COLOR_ACCENT);
  tft.setTextSize(1);
  drawCentered(message, 186, UI_COLOR_ACCENT);
  vTaskDelay(pdMS_TO_TICKS(220));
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

static const char *v31LinkBadgeName(LinkBadge badge) {
  if (badge == LINK_GOOD) return "GOOD";
  if (badge == LINK_WEAK) return "WEAK";
  return "CRIT";
}

static const char *v31LinkBadgeShort(LinkBadge badge) {
  if (badge == LINK_GOOD) return "GOOD";
  if (badge == LINK_WEAK) return "WEAK";
  return "CRIT";
}

static LinkBadge v31CalculateRawLinkBadge(bool linkReady, int8_t rssi, uint32_t fps, uint32_t badDelta, uint8_t *outScore) {
  if (!linkReady) {
    if (outScore) *outScore = 0;
    return LINK_CRITICAL;
  }

  int score = 100;
  if (rssi <= -80) score -= 45;
  else if (rssi <= -72) score -= 28;
  else if (rssi <= -65) score -= 15;
  else if (rssi <= -58) score -= 6;

  if (fps < 8) score -= 35;
  else if (fps < 12) score -= 20;
  else if (fps < 16) score -= 8;

  if (badDelta >= 8) score -= 30;
  else if (badDelta >= 4) score -= 18;
  else if (badDelta >= 1) score -= 8;

  score = constrain(score, 0, 100);
  if (outScore) *outScore = static_cast<uint8_t>(score);
  if (score >= 70) return LINK_GOOD;
  if (score >= 45) return LINK_WEAK;
  return LINK_CRITICAL;
}

static void updateV31LinkBadge(LinkBadge rawBadge) {
  if (rawBadge == v31LinkBadge) {
    v31CandidateBadge = rawBadge;
    v31BadgeTrendSamples = 0;
    return;
  }

  if (rawBadge != v31CandidateBadge) {
    v31CandidateBadge = rawBadge;
    v31BadgeTrendSamples = 1;
  } else if (v31BadgeTrendSamples < 255) {
    ++v31BadgeTrendSamples;
  }

  const bool degrading = rawBadge > v31LinkBadge;
  const uint8_t requiredSamples = degrading ? 2 : 4;
  if (v31BadgeTrendSamples >= requiredSamples) {
    v31LinkBadge = rawBadge;
    snprintf(v31LinkShortText, sizeof(v31LinkShortText), "%s", v31LinkBadgeShort(v31LinkBadge));
    v31BadgeTrendSamples = 0;
  }
}

static uint32_t v31SessionDurationSec() {
  if (!v31Session.startedMs) return 0;
  return (millis() - v31Session.startedMs) / 1000UL;
}

static void resetV31SessionStats() {
  v31Session = {};
  v31Session.startedMs = millis();
  v31Session.minFps = 999;
  v31Session.minRssi = 127;
  v31Session.startFramesReceived = framesReceived;
  v31Session.startFramesDropped = framesDropped;
  v31Session.startUdpPacketsLost = udpPacketsLost;
  v31Session.startIncompleteFrames = incompleteFrames;
  v31Session.startPacketErrors = packetErrors;
  v31Session.startDecodeErrors = decodeErrors;
}

static void saveBoolIfChanged(const char *key, bool currentValue, bool newValue) {
  if (currentValue != newValue) prefs.putBool(key, newValue);
}

static void saveU8IfChanged(const char *key, uint8_t currentValue, uint8_t newValue) {
  if (currentValue != newValue) prefs.putUChar(key, newValue);
}

static void saveI16IfChanged(const char *key, int16_t currentValue, int16_t newValue) {
  if (currentValue != newValue) prefs.putShort(key, newValue);
}

static uint8_t scaleRgb(uint8_t value) {
  return static_cast<uint8_t>((static_cast<uint16_t>(value) * RGB_STATUS_BRIGHTNESS) / 255);
}

static void setRgbStatusColor(uint8_t red, uint8_t green, uint8_t blue) {
#if ENABLE_RGB_STATUS_LED
  rgbStatusLed.setPixelColor(0, rgbStatusLed.Color(scaleRgb(red), scaleRgb(green), scaleRgb(blue)));
  rgbStatusLed.show();
#else
  (void)red;
  (void)green;
  (void)blue;
#endif
}

static void initRgbStatusLed() {
#if ENABLE_RGB_STATUS_LED
  rgbStatusLed.begin();
  rgbStatusLed.setBrightness(RGB_STATUS_BRIGHTNESS);
  rgbStatusLed.clear();
  rgbStatusLed.show();
  rgbStatusLedReady = true;
  setRgbStatusColor(255, 0, 0);
  delay(RGB_STATUS_BOOT_TEST_MS);
  setRgbStatusColor(255, 95, 0);
  delay(RGB_STATUS_BOOT_TEST_MS);
  setRgbStatusColor(0, 255, 0);
  delay(RGB_STATUS_BOOT_TEST_MS);
  setRgbStatusColor(255, 0, 0);
#endif
}

static void applyRgbStatusBadge(LinkBadge badge) {
#if ENABLE_RGB_STATUS_LED
  if (!rgbStatusLedReady || badge == rgbStatusBadge) return;
  rgbStatusBadge = badge;
  if (badge == LINK_GOOD) setRgbStatusColor(0, 255, 0);
  else if (badge == LINK_WEAK) setRgbStatusColor(255, 95, 0);
  else setRgbStatusColor(255, 0, 0);
#else
  (void)badge;
#endif
}

static void updateV31Metrics1Hz() {
#if ENABLE_V31_LINK_QUALITY || ENABLE_V31_SESSION_BLACKBOX
  const uint32_t now = millis();
  if (now - v31LastLinkMs < LINK_QUALITY_UPDATE_MS) return;
  v31LastLinkMs = now;

  const uint32_t framesDroppedNow = framesDropped;
  const uint32_t udpPacketsLostNow = udpPacketsLost;
  const uint32_t incompleteFramesNow = incompleteFrames;
  const uint32_t packetErrorsNow = packetErrors;
  const uint32_t decodeErrorsNow = decodeErrors;

  const uint32_t badDelta =
    (framesDroppedNow - v31PrevFramesDropped) +
    (udpPacketsLostNow - v31PrevUdpPacketsLost) +
    (incompleteFramesNow - v31PrevIncompleteFrames) +
    (packetErrorsNow - v31PrevPacketErrors) +
    (decodeErrorsNow - v31PrevDecodeErrors);

  v31PrevFramesDropped = framesDroppedNow;
  v31PrevUdpPacketsLost = udpPacketsLostNow;
  v31PrevIncompleteFrames = incompleteFramesNow;
  v31PrevPacketErrors = packetErrorsNow;
  v31PrevDecodeErrors = decodeErrorsNow;

  const int8_t rssi = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : -127;
  const bool linkReady = WiFi.status() == WL_CONNECTED && framesReceived > 0;
  const LinkBadge rawBadge = v31CalculateRawLinkBadge(linkReady, rssi, fpsDisplay, badDelta, &v31LinkScore);
  updateV31LinkBadge(rawBadge);
  applyRgbStatusBadge(v31LinkBadge);

#if ENABLE_V31_SESSION_BLACKBOX
  if (!v31Session.startedMs) resetV31SessionStats();
  if (linkReady) {
    ++v31Session.samples;
    v31Session.fpsSum += fpsDisplay;
    if (fpsDisplay < v31Session.minFps) v31Session.minFps = fpsDisplay;
    if (fpsDisplay > v31Session.maxFps) v31Session.maxFps = fpsDisplay;
    if (rssi < v31Session.minRssi) v31Session.minRssi = rssi;
  }
#endif

  if (hudMode == HUD_DEBUG) {
    Serial.printf("[V31] link=%s score=%u fps=%lu rssi=%d bad=%lu\n",
                  v31LinkBadgeName(v31LinkBadge), v31LinkScore, fpsDisplay, rssi, badDelta);
  }
#endif
}

static void drawV31SessionReport() {
  tft.fillScreen(UI_COLOR_BG);
  tft.setTextWrap(false);
  tft.setTextSize(1);
  drawCentered("RC FPV CAMERA", 18, UI_COLOR_MUTED);
  drawCentered("SESSION REPORT", 38, UI_COLOR_TEXT);
  tft.drawFastHLine(45, 56, DISPLAY_WIDTH - 90, UI_COLOR_FRAME);

  const uint32_t duration = v31SessionDurationSec();
  const uint32_t avgFps = v31Session.samples ? v31Session.fpsSum / v31Session.samples : 0;
  const uint32_t dropTotal = framesDropped - v31Session.startFramesDropped;
  const uint32_t lostTotal = udpPacketsLost - v31Session.startUdpPacketsLost;
  const uint32_t incTotal = incompleteFrames - v31Session.startIncompleteFrames;
  const uint32_t errTotal = (packetErrors - v31Session.startPacketErrors) + (decodeErrors - v31Session.startDecodeErrors);
  const uint32_t minFps = v31Session.minFps == 999 ? 0 : v31Session.minFps;
  const int rssiMin = v31Session.minRssi == 127 ? 0 : v31Session.minRssi;

  char line[34];
  tft.setTextColor(UI_COLOR_TEXT, UI_COLOR_BG);
  snprintf(line, sizeof(line), "TIME %02lu:%02lu", duration / 60, duration % 60);
  drawCentered(line, 72, UI_COLOR_TEXT);
  snprintf(line, sizeof(line), "LINK %s", v31LinkBadgeName(v31LinkBadge));
  drawCentered(line, 90, UI_COLOR_ACCENT);
  snprintf(line, sizeof(line), "FPS MIN %lu AVG %lu MAX %lu", minFps, avgFps, v31Session.maxFps);
  drawCentered(line, 108, UI_COLOR_TEXT);
  snprintf(line, sizeof(line), "RSSI MIN %d", rssiMin);
  drawCentered(line, 126, UI_COLOR_MUTED);
  snprintf(line, sizeof(line), "DROP %lu  LOST %lu", dropTotal, lostTotal);
  drawCentered(line, 144, UI_COLOR_TEXT);
  snprintf(line, sizeof(line), "INC %lu  ERR %lu", incTotal, errTotal);
  drawCentered(line, 162, UI_COLOR_MUTED);
  snprintf(line, sizeof(line), "MENU %u  QCHG %u  SAFE %u", v31Session.menuOpens, v31Session.modeChanges, v31Session.safeRestores);
  drawCentered(line, 180, UI_COLOR_TEXT);
  tft.drawFastHLine(36, DISPLAY_HEIGHT - 30, DISPLAY_WIDTH - 72, UI_COLOR_FRAME);
  drawCentered("SHORT/LONG: BACK  DOUBLE: EXIT", DISPLAY_HEIGHT - 18, UI_COLOR_MUTED);
}

static void enterReportScreen() {
  pitState = MENU_REPORT;
  pitSubpage = SUB_NONE;
  pitLastInputMs = millis();
  pitNeedsRedraw = true;
}

static void applyBacklightPercentNow(uint8_t percent) {
  percent = constrain(percent, BACKLIGHT_MIN_PERCENT, 100);
#if ENABLE_V31_BACKLIGHT_PWM
  const uint32_t maxDuty = (1UL << BACKLIGHT_PWM_BITS) - 1UL;
  const uint32_t duty = (maxDuty * percent + 50UL) / 100UL;
  ledcWrite(BACKLIGHT_PWM_CHANNEL, duty);
#else
  digitalWrite(TFT_BL, percent > 0 ? HIGH : LOW);
#endif
}

static void setBacklightPercent(uint8_t percent, bool save) {
  percent = constrain(percent, BACKLIGHT_MIN_PERCENT, 100);
  if (backlightPercent == percent && !backlightDimmed) return;
  backlightPercent = percent;
  backlightDimmed = false;
  applyBacklightPercentNow(backlightPercent);
  if (save) prefs.putUChar("bl_pct", backlightPercent);
}

static void setIdleDimEnabled(bool enabled, bool save) {
  if (idleDimEnabled == enabled) return;
  idleDimEnabled = enabled;
  if (save) prefs.putBool("bl_dim", idleDimEnabled);
}

static void initBacklight() {
#if ENABLE_V31_BACKLIGHT_PWM
  ledcSetup(BACKLIGHT_PWM_CHANNEL, BACKLIGHT_PWM_HZ, BACKLIGHT_PWM_BITS);
  ledcAttachPin(TFT_BL, BACKLIGHT_PWM_CHANNEL);
  applyBacklightPercentNow(backlightPercent);
#else
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
#endif
  lastUserInputMs = millis();
}

static void noteUserInput() {
  lastUserInputMs = millis();
  if (backlightDimmed) {
    backlightDimmed = false;
    applyBacklightPercentNow(backlightPercent);
  }
}

static void serviceBacklight() {
#if ENABLE_V31_BACKLIGHT_PWM
  if (!idleDimEnabled || pitState != NORMAL_VIEW || backlightDimmed) return;
  if (millis() - lastUserInputMs >= BACKLIGHT_IDLE_DIM_MS) {
    backlightDimmed = true;
    applyBacklightPercentNow(BACKLIGHT_MIN_PERCENT);
  }
#endif
}

static void drawPitHeader(const char *section) {
  tft.fillScreen(UI_COLOR_BG);
  tft.setTextWrap(false);
  tft.setTextSize(1);
  drawCentered("RC FPV CAMERA", 22, UI_COLOR_MUTED);
  drawCentered(section, 43, UI_COLOR_TEXT);
  tft.drawFastHLine(54, 62, DISPLAY_WIDTH - 108, UI_COLOR_FRAME);
}

static void drawMenuRow(int16_t y, const char *label, bool selected) {
  if (selected) {
    tft.fillRoundRect(28, y - 3, DISPLAY_WIDTH - 56, 15, 4, UI_COLOR_PANEL);
    tft.drawFastVLine(35, y, 7, UI_COLOR_ACCENT);
  }
  tft.setTextSize(1);
  tft.setTextColor(selected ? UI_COLOR_TEXT : UI_COLOR_MUTED, selected ? UI_COLOR_PANEL : UI_COLOR_BG);
  tft.setCursor(48, y);
  tft.print(label);
}

static void drawPitHelp() {
  tft.drawFastHLine(36, DISPLAY_HEIGHT - 32, DISPLAY_WIDTH - 72, UI_COLOR_FRAME);
  tft.setTextSize(1);
  tft.setTextColor(UI_COLOR_MUTED, UI_COLOR_BG);
  tft.setCursor(22, DISPLAY_HEIGHT - 21);
  tft.print("SHORT: NEXT");
  tft.setCursor(22, DISPLAY_HEIGHT - 11);
  tft.print("LONG: SELECT");
  tft.setCursor(136, DISPLAY_HEIGHT - 11);
  tft.print("DOUBLE: EXIT");
}

#if ENABLE_V4_IMU_HUD
static bool imuTimedOut(uint32_t now);
static bool imuTiltWarning();
static void drawMiniTruckFront(int16_t cx, int16_t cy, uint16_t color);
static void drawMiniTruckSide(int16_t cx, int16_t cy, uint16_t color);

static const char *imuStatusName() {
  if (imuStatus == IMU_RX_OK && !imuTimedOut(millis())) return "OK";
  if (imuStatus == IMU_RX_BAD_PACKET) return "BAD";
  if (lastImuPacketMs == 0) return "OFF";
  return "TIMEOUT";
}

static void getMountedImuDeg10(int16_t *rollOut, int16_t *pitchOut) {
  int16_t roll = imuRollDeg10;
  int16_t pitch = imuPitchDeg10;
  if (imuSwapAxes) {
    const int16_t tmp = roll;
    roll = pitch;
    pitch = tmp;
  }
  if (imuMountMode == 1) {
    roll = -roll;
    pitch = -pitch;
  }
  if (imuInvertRoll) roll = -roll;
  if (imuInvertPitch) pitch = -pitch;
  *rollOut = roll;
  *pitchOut = pitch;
}

static void getDisplayImuDeg10(int16_t *rollOut, int16_t *pitchOut) {
  int16_t mountedRoll = 0;
  int16_t mountedPitch = 0;
  getMountedImuDeg10(&mountedRoll, &mountedPitch);
  *rollOut = mountedRoll - imuZeroRollDeg10;
  *pitchOut = mountedPitch - imuZeroPitchDeg10;
}

static bool zeroCurrentLevel() {
  if (imuTimedOut(millis())) return false;
  int16_t mountedRoll = 0;
  int16_t mountedPitch = 0;
  getMountedImuDeg10(&mountedRoll, &mountedPitch);
  saveI16IfChanged("imu_zr", imuZeroRollDeg10, mountedRoll);
  saveI16IfChanged("imu_zp", imuZeroPitchDeg10, mountedPitch);
  imuZeroRollDeg10 = mountedRoll;
  imuZeroPitchDeg10 = mountedPitch;
  imuSmoothRollDeg10 = 0.0f;
  imuSmoothPitchDeg10 = 0.0f;
  imuSmoothReady = true;
  lastDrawnOffroadRollDeg10 = 32767;
  lastDrawnOffroadPitchDeg10 = 32767;
  return true;
}

static const char *imuMountName() {
  if (imuMountMode == 1) return "ROT180";
  if (imuSwapAxes) return "SWAP";
  if (imuInvertRoll && imuInvertPitch) return "INV R/P";
  if (imuInvertRoll) return "INV R";
  if (imuInvertPitch) return "INV P";
  return "NORMAL";
}

static void rotatedPoint(int16_t cx, int16_t cy, int16_t x, int16_t y,
                         float c, float s, int16_t *outX, int16_t *outY) {
  *outX = cx + static_cast<int16_t>(x * c - y * s);
  *outY = cy + static_cast<int16_t>(x * s + y * c);
}

static void drawRotatedLine(int16_t cx, int16_t cy, int16_t x1, int16_t y1,
                            int16_t x2, int16_t y2, float c, float s, uint16_t color) {
  int16_t ax, ay, bx, by;
  rotatedPoint(cx, cy, x1, y1, c, s, &ax, &ay);
  rotatedPoint(cx, cy, x2, y2, c, s, &bx, &by);
  tft.drawLine(ax, ay, bx, by, color);
}

static void drawPremiumTruckFrontTilt(int16_t cx, int16_t cy, int16_t rollDeg10, uint16_t color) {
  const float angle = constrain(rollDeg10, -450, 450) * 0.00174532925f;
  const float c = cosf(angle);
  const float s = sinf(angle);
  drawRotatedLine(cx, cy, -18, -9, 18, -9, c, s, color);
  drawRotatedLine(cx, cy, -20, -8, -15, 10, c, s, color);
  drawRotatedLine(cx, cy, 20, -8, 15, 10, c, s, color);
  drawRotatedLine(cx, cy, -15, 10, 15, 10, c, s, color);
  drawRotatedLine(cx, cy, -10, -3, 10, -3, c, s, color);
  int16_t wx, wy;
  rotatedPoint(cx, cy, -12, 12, c, s, &wx, &wy);
  tft.fillCircle(wx, wy, 3, color);
  rotatedPoint(cx, cy, 12, 12, c, s, &wx, &wy);
  tft.fillCircle(wx, wy, 3, color);
}

static void drawPremiumTruckSidePitch(int16_t cx, int16_t cy, int16_t pitchDeg10, uint16_t color) {
  const float angle = constrain(pitchDeg10, -450, 450) * 0.00174532925f;
  const float c = cosf(angle);
  const float s = sinf(angle);
  drawRotatedLine(cx, cy, -22, 4, 20, 4, c, s, color);
  drawRotatedLine(cx, cy, -17, -7, 9, -7, c, s, color);
  drawRotatedLine(cx, cy, -22, 4, -17, -7, c, s, color);
  drawRotatedLine(cx, cy, 9, -7, 20, 4, c, s, color);
  drawRotatedLine(cx, cy, -8, -7, -2, -14, c, s, color);
  drawRotatedLine(cx, cy, -2, -14, 9, -7, c, s, color);
  int16_t wx, wy;
  rotatedPoint(cx, cy, -13, 7, c, s, &wx, &wy);
  tft.fillCircle(wx, wy, 3, color);
  rotatedPoint(cx, cy, 12, 7, c, s, &wx, &wy);
  tft.fillCircle(wx, wy, 3, color);
}

static void drawOffroadStatic() {
  tft.fillScreen(0x0008);
  tft.setTextWrap(false);
  tft.setTextSize(1);
  drawCentered("RC FPV CAMERA", 8, UI_COLOR_TEXT);
  drawCentered("OFFROAD LEVEL", 24, UI_COLOR_ACCENT);
  tft.drawFastHLine(32, 41, DISPLAY_WIDTH - 64, 0x05FF);
  tft.drawRoundRect(10, 50, 104, 146, 7, 0x05FF);
  tft.drawRoundRect(126, 50, 104, 146, 7, 0x05FF);
  tft.drawRoundRect(13, 53, 98, 140, 5, UI_COLOR_FRAME);
  tft.drawRoundRect(129, 53, 98, 140, 5, UI_COLOR_FRAME);
  tft.drawFastVLine(120, 61, 118, UI_COLOR_FRAME);
  drawCentered("DOUBLE BACK   LONG ZERO", 218, UI_COLOR_MUTED);
  offroadStaticDrawn = true;
}

static void drawOffroadPanel(int16_t x, int16_t y, bool rollPanel, int16_t valueDeg10, uint16_t valueColor) {
  tft.fillRect(x + 4, y + 16, 96, 110, 0x018C);
  const int16_t cx = x + 52;
  const int16_t cy = y + 64;
  tft.drawCircle(cx, cy, 40, UI_COLOR_FRAME);
  tft.drawCircle(cx, cy, 34, 0x041F);
  for (int8_t i = -3; i <= 3; ++i) {
    const int16_t tx = cx + i * 12;
    tft.drawFastVLine(tx, cy - 37, (i == 0) ? 10 : 6, UI_COLOR_ACCENT);
    tft.drawFastVLine(tx, cy + 31, (i == 0) ? 10 : 6, UI_COLOR_ACCENT);
  }

  const int16_t clamped = constrain(valueDeg10, -450, 450);
  const float angle = clamped * 0.00174532925f;
  const int16_t half = 36;
  const int16_t rx = static_cast<int16_t>(cosf(angle) * half);
  const int16_t ry = static_cast<int16_t>(sinf(angle) * half);
  if (rollPanel) {
    tft.drawLine(cx - rx, cy - ry, cx + rx, cy + ry, valueColor);
    drawPremiumTruckFrontTilt(cx, cy, clamped, UI_COLOR_TEXT);
  } else {
    tft.drawLine(cx - rx, cy - ry, cx + rx, cy + ry, valueColor);
    drawPremiumTruckSidePitch(cx, cy, clamped, UI_COLOR_TEXT);
  }

  char line[18];
  snprintf(line, sizeof(line), "%s %+d", rollPanel ? "ROLL" : "PITCH", valueDeg10 / 10);
  tft.fillRoundRect(x + 14, y + 121, 76, 16, 4, UI_COLOR_PANEL);
  tft.setTextColor(0x07E0, UI_COLOR_PANEL);
  tft.setTextSize(1);
  tft.setCursor(x + 21, y + 125);
  tft.print(line);
}

static void drawOffroadLevelScreen(bool force) {
  const uint32_t now = millis();
  int16_t roll = 0;
  int16_t pitch = 0;
  getDisplayImuDeg10(&roll, &pitch);
  if (!imuSmoothReady || force) {
    imuSmoothRollDeg10 = roll;
    imuSmoothPitchDeg10 = pitch;
    imuSmoothReady = true;
  } else {
    imuSmoothRollDeg10 = IMU_SMOOTH_ALPHA * roll + (1.0f - IMU_SMOOTH_ALPHA) * imuSmoothRollDeg10;
    imuSmoothPitchDeg10 = IMU_SMOOTH_ALPHA * pitch + (1.0f - IMU_SMOOTH_ALPHA) * imuSmoothPitchDeg10;
  }
  roll = static_cast<int16_t>(imuSmoothRollDeg10);
  pitch = static_cast<int16_t>(imuSmoothPitchDeg10);
  if (!force && now - lastImuFullDrawMs < IMU_DRAW_FULL_UPDATE_MS &&
      abs(roll - lastDrawnOffroadRollDeg10) < IMU_DRAW_MIN_DELTA_DEG10 &&
      abs(pitch - lastDrawnOffroadPitchDeg10) < IMU_DRAW_MIN_DELTA_DEG10) {
    return;
  }
  lastImuFullDrawMs = now;
  lastDrawnOffroadRollDeg10 = roll;
  lastDrawnOffroadPitchDeg10 = pitch;

  if (force || !offroadStaticDrawn) drawOffroadStatic();
  const uint16_t stateColor = imuTiltWarning() ? UI_COLOR_SECONDARY : UI_COLOR_ACCENT;
  drawOffroadPanel(10, 52, true, roll, stateColor);
  drawOffroadPanel(126, 52, false, pitch, stateColor);

  tft.fillRect(40, 198, DISPLAY_WIDTH - 80, 14, 0x0008);
  drawCentered(imuTiltWarning() ? "TILT WARN" : "LEVEL OK", 200, stateColor);
}

static void drawImuStatusScreen(bool force) {
  static uint32_t lastStatusDrawMs = 0;
  const uint32_t now = millis();
  if (!force && now - lastStatusDrawMs < 1000) return;
  lastStatusDrawMs = now;

  tft.fillScreen(UI_COLOR_BG);
  tft.setTextWrap(false);
  tft.setTextSize(1);
  drawCentered("RC FPV CAMERA", 18, UI_COLOR_MUTED);
  drawCentered("IMU STATUS", 38, UI_COLOR_TEXT);
  tft.drawFastHLine(45, 56, DISPLAY_WIDTH - 90, UI_COLOR_FRAME);

  char line[34];
  snprintf(line, sizeof(line), "STATUS %s", imuStatusName());
  drawCentered(line, 76, UI_COLOR_ACCENT);
  const uint32_t age = lastImuPacketMs ? now - lastImuPacketMs : 0;
  snprintf(line, sizeof(line), "SEQ %u  AGE %lums", imuLastSeq, age);
  drawCentered(line, 96, UI_COLOR_TEXT);
  snprintf(line, sizeof(line), "ROLL %+d.%d", imuRollDeg10 / 10, abs(imuRollDeg10 % 10));
  drawCentered(line, 116, UI_COLOR_TEXT);
  snprintf(line, sizeof(line), "PITCH %+d.%d", imuPitchDeg10 / 10, abs(imuPitchDeg10 % 10));
  drawCentered(line, 136, UI_COLOR_TEXT);
  snprintf(line, sizeof(line), "ZERO R%+d P%+d", imuZeroRollDeg10 / 10, imuZeroPitchDeg10 / 10);
  drawCentered(line, 156, UI_COLOR_MUTED);
  snprintf(line, sizeof(line), "HZ %lu  MNT %s", imuPacketHz, imuMountName());
  drawCentered(line, 176, UI_COLOR_MUTED);
  tft.drawFastHLine(36, DISPLAY_HEIGHT - 30, DISPLAY_WIDTH - 72, UI_COLOR_FRAME);
  drawCentered("DOUBLE: BACK", DISPLAY_HEIGHT - 18, UI_COLOR_MUTED);
}
#endif

static void drawPitStopMenu() {
  if (pitState == NORMAL_VIEW || !pitNeedsRedraw) return;
  if (pitState == MENU_REPORT) {
    drawV31SessionReport();
  } else if (pitState == MENU_OFFROAD_LEVEL) {
#if ENABLE_V4_IMU_HUD
    drawOffroadLevelScreen(true);
#endif
  } else if (pitState == MENU_IMU_STATUS) {
#if ENABLE_V4_IMU_HUD
    drawImuStatusScreen(true);
#endif
  } else if (pitState == MENU_OPEN) {
    drawPitHeader(quickMenuActive ? "QUICK MENU" : "PIT STOP MENU");
    const uint8_t count = quickMenuActive ? quickMenuCount() : fullMenuCount();
    const int16_t rowStart = count > 7 ? 70 : 78;
    const int16_t rowStep = count > 7 ? 15 : 16;
    for (uint8_t i = 0; i < count; ++i) {
      const uint8_t item = quickMenuActive ? quickMenuItemAt(i) : fullMenuItemAt(i);
      drawMenuRow(rowStart + i * rowStep, quickMenuActive ? quickItemName(item) : pitItemName(item), i == pitSelected);
    }
    drawPitHelp();
  } else if (pitState == MENU_SUBPAGE) {
    drawPitHeader(subpageTitle(pitSubpage));
    const uint8_t count = subpageOptionCount(pitSubpage);
    const int16_t startY = count <= 3 ? 94 : 78;
    for (uint8_t i = 0; i < count; ++i) {
      drawMenuRow(startY + i * 18, subpageOptionName(pitSubpage, i), i == pitOption);
    }
    drawPitHelp();
  }
  pitNeedsRedraw = false;
}

static void initDisplay() {
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(DISPLAY_WIDTH, DISPLAY_HEIGHT);
  tft.setRotation(viewRotation);
  tft.setSPISpeed(DISPLAY_SPI_HZ);
  tft.setTextWrap(false);
  initBacklight();
  drawBootSplash();
  drawStatusScreen("STARTING LINK", UI_COLOR_ACCENT);
}

static void updateOverlayValues() {
  const uint32_t now = millis();
  if (now - lastOverlayFastMs >= OVERLAY_FAST_UPDATE_MS) {
    lastOverlayFastMs = now;
    snprintf(fpsText, sizeof(fpsText), "FPS:%lu", fpsDisplay);
#if ENABLE_V31_LINK_QUALITY
    if (v31LinkBadgeEnabled) snprintf(topRightText, sizeof(topRightText), "%s %lu", v31LinkShortText, fpsDisplay);
    else snprintf(topRightText, sizeof(topRightText), "%s", fpsText);
#else
    snprintf(topRightText, sizeof(topRightText), "%s", fpsText);
#endif
  }
  if (now - lastOverlayStatsMs < OVERLAY_STATS_UPDATE_MS) return;
  lastOverlayStatsMs = now;
  const uint32_t totalErrors = packetErrors + decodeErrors + incompleteFrames;
  snprintf(bottomLeftText, sizeof(bottomLeftText), "R%d T%lu", WiFi.RSSI(), ctrlRttMs);
  snprintf(bottomRightText, sizeof(bottomRightText), "ERR:%lu", totalErrors);
  snprintf(modeText, sizeof(modeText), "Q:%s", modeName(selectedMode));
  snprintf(ledText, sizeof(ledText), "LED:%s", ledEnabled ? "ON" : "OFF");
  snprintf(imgText, sizeof(imgText), "IMG:%s", sensorProfileName(sensorProfile));
}

#if ENABLE_V4_IMU_HUD
static bool imuTimedOut(uint32_t now) {
  return lastImuPacketMs == 0 || now - lastImuPacketMs > IMU_PACKET_TIMEOUT_MS;
}

static bool imuUiAvailable() {
  return ENABLE_V4_IMU_HUD && !imuTimedOut(millis());
}

static bool imuTiltWarning() {
  if (!imuTiltWarnEnabled) return false;
  int16_t roll = 0;
  int16_t pitch = 0;
  getDisplayImuDeg10(&roll, &pitch);
  const int16_t rollAbs = abs(roll);
  const int16_t pitchAbs = abs(pitch);
  return rollAbs >= IMU_TILT_ROLL_WARN_DEG * 10 || pitchAbs >= IMU_TILT_PITCH_WARN_DEG * 10;
}

static bool imuHudDue(uint32_t now) {
  return imuHudEnabled && now - lastImuHudMs >= IMU_HUD_UPDATE_MS;
}

static void updateImuHudText(bool force) {
  const uint32_t now = millis();
  if (!force && !imuHudDue(now)) return;
  lastImuHudMs = now;

  if (!imuHudEnabled || hudMode == HUD_OFF) {
    imuText[0] = '\0';
    return;
  }

  if (imuTimedOut(now)) {
    imuStatus = lastImuPacketMs == 0 ? IMU_RX_OFF : IMU_RX_TIMEOUT;
    imuText[0] = '\0';
    return;
  }

  int16_t rollDeg10 = 0;
  int16_t pitchDeg10 = 0;
  getDisplayImuDeg10(&rollDeg10, &pitchDeg10);
  const int16_t roll = rollDeg10 / 10;
  const int16_t pitch = pitchDeg10 / 10;
  if (imuTiltWarning() && hudMode == HUD_LIGHT) {
    snprintf(imuText, sizeof(imuText), "TILT");
  } else {
    snprintf(imuText, sizeof(imuText), "ANG R:%+d P:%+d", roll, pitch);
  }
}
#else
static bool imuHudDue(uint32_t) { return false; }
static void updateImuHudText(bool) {}
#endif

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

#if ENABLE_V4_IMU_HUD
static void drawMiniTruckFront(int16_t cx, int16_t cy, uint16_t color) {
  tft.drawRoundRect(cx - 14, cy - 9, 28, 17, 3, color);
  tft.drawFastHLine(cx - 9, cy - 4, 18, color);
  tft.drawFastVLine(cx, cy - 8, 7, color);
  tft.fillCircle(cx - 9, cy + 9, 3, color);
  tft.fillCircle(cx + 9, cy + 9, 3, color);
}

static void drawMiniTruckSide(int16_t cx, int16_t cy, uint16_t color) {
  tft.drawRect(cx - 17, cy - 7, 25, 11, color);
  tft.drawLine(cx + 8, cy - 7, cx + 16, cy - 1, color);
  tft.drawFastHLine(cx - 14, cy - 11, 12, color);
  tft.fillCircle(cx - 10, cy + 6, 3, color);
  tft.fillCircle(cx + 9, cy + 6, 3, color);
}

static void drawGaugeTicks(int16_t cx, int16_t cy, int16_t r, uint16_t color) {
  tft.drawCircle(cx, cy, r, color);
  tft.drawFastVLine(cx, cy - r - 2, 8, color);
  tft.drawFastVLine(cx, cy + r - 5, 8, color);
  tft.drawFastHLine(cx - r - 2, cy, 8, color);
  tft.drawFastHLine(cx + r - 5, cy, 8, color);
  tft.drawLine(cx - 25, cy - 25, cx - 19, cy - 19, color);
  tft.drawLine(cx + 25, cy - 25, cx + 19, cy - 19, color);
  tft.drawLine(cx - 25, cy + 25, cx - 19, cy + 19, color);
  tft.drawLine(cx + 25, cy + 25, cx + 19, cy + 19, color);
}

static void drawDrivingImuOverlay() {
  if (!imuHudEnabled || hudMode == HUD_OFF) return;
  const uint32_t now = millis();
  const int16_t y = DISPLAY_HEIGHT - HUD_BOTTOM_H - 15;
  if (imuTimedOut(now)) {
    return;
  }

  int16_t roll = 0;
  int16_t pitch = 0;
  getDisplayImuDeg10(&roll, &pitch);
  const uint16_t mainColor = imuTiltWarning() ? UI_COLOR_SECONDARY : UI_COLOR_ACCENT;
  char line[24];
  tft.setTextSize(1);
  tft.fillRoundRect(64, y, 112, 12, 3, UI_COLOR_PANEL);
  if (imuTiltWarning() && hudMode == HUD_LIGHT) snprintf(line, sizeof(line), "TILT");
  else snprintf(line, sizeof(line), "R%+d P%+d", roll / 10, pitch / 10);
  tft.setTextColor(mainColor, UI_COLOR_PANEL);
  tft.setCursor(92, y + 2);
  tft.print(line);
}
#endif

static void drawOverlayBars(bool force) {
  if (!hudVisible()) return;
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
    drawnImuText[0] = '\0';
  }

  updateImuHudText(force);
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
#if ENABLE_V4_IMU_HUD
  if (hudMode == HUD_FULL || hudMode == HUD_DEBUG || (imuText[0] == 'T' && imuText[1] == 'I')) {
    printFixedCell(74, 16, 92, imuText, drawnImuText,
                   sizeof(drawnImuText), imuTiltWarning() ? UI_COLOR_SECONDARY : UI_COLOR_ACCENT, force);
  }
#endif
  overlayNeedsFullPaint = false;
}

static void drawOverlayReticle() {
  if (!hudVisible()) return;
  drawReticle();
#if ENABLE_V4_IMU_HUD
  drawDrivingImuOverlay();
#endif
}

static void closeUdpSocket() {
  if (udpSocket >= 0) close(udpSocket);
  udpSocket = -1;
  if (ctrlSocket >= 0) close(ctrlSocket);
  ctrlSocket = -1;
  if (imuSocket >= 0) close(imuSocket);
  imuSocket = -1;
}

static bool openImuSocket() {
#if ENABLE_V4_IMU_HUD
  imuSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (imuSocket < 0) return false;
  const int flags = fcntl(imuSocket, F_GETFL, 0);
  if (flags >= 0) fcntl(imuSocket, F_SETFL, flags | O_NONBLOCK);
  sockaddr_in localAddress = {};
  localAddress.sin_family = AF_INET;
  localAddress.sin_port = htons(IMU_UDP_PORT);
  localAddress.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(imuSocket, reinterpret_cast<const sockaddr *>(&localAddress), sizeof(localAddress)) < 0) {
    close(imuSocket);
    imuSocket = -1;
    return false;
  }
#endif
  return true;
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
  cameraControlAddress.sin_port = htons(CTRL_UDP_PORT);
  cameraControlAddress.sin_addr.s_addr = inet_addr("192.168.4.1");
  if (ENABLE_V3_RELIABLE_CONTROL) {
    ctrlSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (ctrlSocket < 0) return false;
    const int ctrlFlags = fcntl(ctrlSocket, F_GETFL, 0);
    if (ctrlFlags >= 0) fcntl(ctrlSocket, F_SETFL, ctrlFlags | O_NONBLOCK);
    sockaddr_in ctrlLocal = {};
    ctrlLocal.sin_family = AF_INET;
    ctrlLocal.sin_port = htons(CTRL_UDP_PORT);
    ctrlLocal.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(ctrlSocket, reinterpret_cast<const sockaddr *>(&ctrlLocal), sizeof(ctrlLocal)) < 0) {
      close(ctrlSocket);
      ctrlSocket = -1;
      return false;
    }
  }
  if (!openImuSocket()) Serial.println("[IMU] UDP socket unavailable, HUD disabled");
  return true;
}

#if ENABLE_V4_IMU_HUD
static bool imuPacketSane(const ImuPacket &packet) {
  if (packet.magic != IMU_MAGIC || packet.version != IMU_PACKET_VERSION) return false;
  if (packet.rollDeg10 < -1800 || packet.rollDeg10 > 1800) return false;
  if (packet.pitchDeg10 < -1800 || packet.pitchDeg10 > 1800) return false;
  return true;
}

static void pollImuSocket() {
  if (imuSocket < 0) return;
  for (;;) {
    const ssize_t len = recvfrom(imuSocket, imuBuffer, sizeof(imuBuffer), MSG_DONTWAIT, nullptr, nullptr);
    if (len <= 0) break;
    if (len != static_cast<ssize_t>(sizeof(ImuPacket))) {
      imuStatus = IMU_RX_BAD_PACKET;
      continue;
    }
    ImuPacket packet;
    memcpy(&packet, imuBuffer, sizeof(packet));
    if (!imuPacketSane(packet)) {
      imuStatus = IMU_RX_BAD_PACKET;
      continue;
    }
    imuRollDeg10 = packet.rollDeg10;
    imuPitchDeg10 = packet.pitchDeg10;
    imuTempDeg10 = packet.tempDeg10;
    imuLastSeq = packet.seq;
    lastImuPacketMs = millis();
    imuStatus = IMU_RX_OK;
    ++imuPacketsReceived;
    ++imuPacketsWindow;
    const uint32_t now = millis();
    if (!imuHzWindowMs) imuHzWindowMs = now;
    if (now - imuHzWindowMs >= 1000) {
      imuPacketHz = imuPacketsWindow * 1000UL / (now - imuHzWindowMs);
      imuPacketsWindow = 0;
      imuHzWindowMs = now;
    }
  }
}

static const char *imuPerfStatus(uint32_t now) {
  return (lastImuPacketMs && now - lastImuPacketMs <= IMU_PACKET_TIMEOUT_MS) ? "on" : "off";
}

static uint32_t imuPerfPackets() {
  return imuPacketsReceived;
}
#else
static void pollImuSocket() {}
static const char *imuPerfStatus(uint32_t) { return "off"; }
static uint32_t imuPerfPackets() { return 0; }
#endif

static void sendCtrlPacket(uint8_t type, uint16_t seq, uint16_t cmd, const void *payload, uint16_t len) {
  if (ctrlSocket < 0 || len > sizeof(ctrlBuffer) - sizeof(CtrlHdr)) return;
  CtrlHdr header = { CTRL_MAGIC, CTRL_VER, type, seq, cameraSessionId, cmd, len };
  memcpy(ctrlBuffer, &header, sizeof(header));
  if (payload && len) memcpy(ctrlBuffer + sizeof(header), payload, len);
  sendto(ctrlSocket, ctrlBuffer, sizeof(header) + len, MSG_DONTWAIT,
         reinterpret_cast<const sockaddr *>(&cameraControlAddress), sizeof(cameraControlAddress));
}

static void queueControlCommand(uint16_t command, uint8_t value) {
  if (!ENABLE_V3_RELIABLE_CONTROL) return;
  if (pendingControl.active) servicePendingControl();
  if (pendingControl.active) return;
  pendingControl.active = true;
  pendingControl.seq = ctrlSeq++;
  if (ctrlSeq == 0) ctrlSeq = 1;
  pendingControl.cmd = command;
  pendingControl.value = value;
  pendingControl.retries = 0;
  pendingControl.lastSentMs = 0;
}

static void servicePendingControl() {
  if (!pendingControl.active || ctrlSocket < 0) return;
  const uint32_t now = millis();
  if (pendingControl.lastSentMs && now - pendingControl.lastSentMs < CTRL_RETRY_MS) return;
  if (pendingControl.lastSentMs && pendingControl.retries >= CTRL_MAX_RETRIES) {
    ++ctrlAckTimeouts;
    pendingControl.active = false;
    return;
  }
  sendCtrlPacket(CTRL_TYPE_CMD, pendingControl.seq, pendingControl.cmd, &pendingControl.value, 1);
  pendingControl.lastSentMs = now;
  ++pendingControl.retries;
}

static void processControlPacket(const uint8_t *data, size_t len) {
  if (len < sizeof(CtrlHdr)) return;
  CtrlHdr header;
  memcpy(&header, data, sizeof(header));
  if (header.magic != CTRL_MAGIC || header.ver != CTRL_VER ||
      header.len > len - sizeof(CtrlHdr)) return;
  if (header.session_id != 0 && header.session_id != cameraSessionId) {
    cameraSessionId = header.session_id;
    pendingControl.active = false;
  }
  lastControlRxMs = millis();
  if (header.type == CTRL_TYPE_ACK && pendingControl.active && header.seq == pendingControl.seq) {
    pendingControl.active = false;
    return;
  }
  if (header.type == CTRL_TYPE_TEL && header.len == sizeof(CameraTelemetry)) {
    CameraTelemetry tel;
    memcpy(&tel, data + sizeof(CtrlHdr), sizeof(tel));
    displayedMode = sanitizeMode(tel.q_mode);
    selectedMode = displayedMode;
    ledEnabled = tel.led_on != 0;
    sensorProfile = tel.sensor_profile <= SENSOR_PROFILE_SETUP ? tel.sensor_profile : SENSOR_PROFILE_DEFAULT;
    lastTelemetryMs = millis();
    overlayNeedsFullPaint = true;
    return;
  }
  if (header.type == CTRL_TYPE_PONG && header.seq == lastPingSeq && lastPingSentMs) {
    ctrlRttMs = millis() - lastPingSentMs;
  }
}

static void pollControlSocket() {
  if (!ENABLE_V3_RELIABLE_CONTROL || ctrlSocket < 0) return;
  for (;;) {
    const ssize_t len = recvfrom(ctrlSocket, ctrlBuffer, sizeof(ctrlBuffer), MSG_DONTWAIT, nullptr, nullptr);
    if (len <= 0) break;
    processControlPacket(ctrlBuffer, static_cast<size_t>(len));
  }
}

static void sendPing() {
  if (!ENABLE_V3_TELEMETRY || ctrlSocket < 0) return;
  const uint32_t now = millis();
  if (now - lastPingMs < PING_INTERVAL_MS) return;
  lastPingMs = now;
  lastPingSeq = ctrlSeq++;
  if (ctrlSeq == 0) ctrlSeq = 1;
  lastPingSentMs = now;
  const uint32_t stamp = now;
  sendCtrlPacket(CTRL_TYPE_PING, lastPingSeq, 0, &stamp, sizeof(stamp));
}

static void sendModeCommand(uint8_t mode, bool force) {
  (void)force;
  queueControlCommand(CMD_SET_QMODE, sanitizeMode(mode));
}

static void sendLedCommand(bool enabled, bool force) {
  (void)force;
  queueControlCommand(CMD_SET_LED, enabled ? 1 : 0);
}

static void sendImageProfileCommand(uint8_t profile) {
  if (profile > SENSOR_PROFILE_SETUP) profile = SENSOR_PROFILE_DEFAULT;
  queueControlCommand(CMD_SET_SENSOR_PROFILE, profile);
}

static void setSelectedMode(uint8_t mode, bool save) {
  mode = sanitizeMode(mode);
  if (mode == selectedMode) return;
  selectedMode = mode;
  displayedMode = mode;
#if ENABLE_V31_SESSION_BLACKBOX
  ++v31Session.modeChanges;
#endif
  if (save) {
    prefs.putUChar("mode", selectedMode);
    inProbation = ENABLE_V3_LAST_KNOWN_GOOD;
    probationStartedMs = millis();
    probationBadCount = 0;
  }
  overlayNeedsFullPaint = true;
  sendModeCommand(selectedMode, true);
}

static void setSensorProfile(uint8_t profile, bool save) {
  if (profile > SENSOR_PROFILE_SETUP) profile = SENSOR_PROFILE_DEFAULT;
  if (profile == sensorProfile) return;
  sensorProfile = profile;
  if (save) prefs.putUChar("img_prof", sensorProfile);
  overlayNeedsFullPaint = true;
  sendImageProfileCommand(sensorProfile);
}

static void setHudMode(uint8_t mode, bool save) {
  if (mode > HUD_DEBUG) mode = HUD_LIGHT;
  if (mode == hudMode) return;
  hudMode = mode;
  if (save) {
    prefs.putUChar("hud", hudMode);
    inProbation = ENABLE_V3_LAST_KNOWN_GOOD;
    probationStartedMs = millis();
    probationBadCount = 0;
  }
  overlayNeedsFullPaint = true;
}

static void applyViewOption(uint8_t option) {
  if (option == 0 && viewRotation != 0) {
    viewRotation = 0;
    prefs.putUChar("rot", viewRotation);
    tft.setRotation(viewRotation);
  } else if (option == 1 && viewRotation != 2) {
    viewRotation = 2;
    prefs.putUChar("rot", viewRotation);
    tft.setRotation(viewRotation);
  } else if (option == 2 && fitMode != FIT_CROP) {
    fitMode = FIT_CROP;
    prefs.putUChar("fit", fitMode);
  } else if (option == 3 && fitMode != FIT_NATIVE) {
    fitMode = FIT_NATIVE;
    prefs.putUChar("fit", fitMode);
  }
  overlayNeedsFullPaint = true;
}

static void toggleLed() {
  ledEnabled = !ledEnabled;
  prefs.putBool("led", ledEnabled);
  overlayNeedsFullPaint = true;
  sendLedCommand(ledEnabled, true);
}

static void restoreLocalLastKnownGood() {
  selectedMode = sanitizeMode(lkgMode);
  displayedMode = selectedMode;
  hudMode = HUD_LIGHT;
  ledEnabled = false;
  viewRotation = DEFAULT_ROTATION;
  fitMode = DEFAULT_FIT_MODE;
  tft.setRotation(viewRotation);
  prefs.putUChar("mode", selectedMode);
  prefs.putUChar("hud", hudMode);
  prefs.putUChar("rot", viewRotation);
  prefs.putUChar("fit", fitMode);
  prefs.putBool("led", ledEnabled);
  safeRestoreNotice = true;
  inProbation = false;
  overlayNeedsFullPaint = true;
  pendingControl.active = false;
#if ENABLE_V31_SESSION_BLACKBOX
  ++v31Session.safeRestores;
#endif
  queueControlCommand(CMD_RESTORE_LKG, 1);
}

static void serviceLastKnownGood() {
  if (!ENABLE_V3_LAST_KNOWN_GOOD || !inProbation) return;
  const uint32_t now = millis();
  if (now - lastSafeTickMs < 1000) return;
  lastSafeTickMs = now;
  const bool linkLost = ENABLE_V3_TELEMETRY && lastTelemetryMs && now - lastTelemetryMs > 3000;
  const bool fpsBad = fpsDisplay > 0 && fpsDisplay < LKG_MIN_FPS;
  if (linkLost || fpsBad) ++probationBadCount;
  if (probationBadCount >= LKG_MAX_BAD_COUNT) {
    restoreLocalLastKnownGood();
    return;
  }
  if (now - probationStartedMs >= LKG_PROBATION_MS) {
    lkgMode = selectedMode;
    lkgHudMode = hudMode;
    prefs.putUChar("lkg_qmode", lkgMode);
    prefs.putUChar("lkg_hud", lkgHudMode);
    inProbation = false;
  }
}

static void enterPitMenu(bool quick) {
  pitState = MENU_OPEN;
  pitSubpage = SUB_NONE;
  quickMenuActive = quick;
  pitSelected = 0;
  pitLastInputMs = millis();
  pitNeedsRedraw = true;
#if ENABLE_V31_SESSION_BLACKBOX
  ++v31Session.menuOpens;
#endif
}

static void exitPitMenu() {
  pitState = NORMAL_VIEW;
  pitSubpage = SUB_NONE;
  quickMenuActive = false;
  pitNeedsRedraw = false;
#if ENABLE_V4_IMU_HUD
  offroadStaticDrawn = false;
#endif
  overlayNeedsFullPaint = true;
}

static void enterSubpage(PitSubpage page) {
  pitState = MENU_SUBPAGE;
  pitSubpage = page;
  if (page == SUB_QUALITY) pitOption = currentQualityOption();
  else if (page == SUB_IMAGE) pitOption = currentImageOption();
  else if (page == SUB_HUD) pitOption = currentHudOption();
  else if (page == SUB_VIEW) pitOption = currentViewOption();
  else if (page == SUB_OFFROAD) pitOption = currentOffroadOption();
  else if (page == SUB_MOUNT) pitOption = imuMountMode == 1 ? 1 : 0;
  else if (page == SUB_DISPLAY) pitOption = currentDisplayOption();
  else if (page == SUB_LED) pitOption = 2;
  else if (page == SUB_DIAG) pitOption = currentDiagOption();
  else if (page == SUB_SYSTEM) pitOption = 0;
  else pitOption = 0;
  pitLastInputMs = millis();
  pitNeedsRedraw = true;
}

static void nextPitItem() {
  if (pitState == MENU_OPEN) {
    const uint8_t count = quickMenuActive ? quickMenuCount() : fullMenuCount();
    pitSelected = (pitSelected + 1) % count;
  } else if (pitState == MENU_SUBPAGE) {
    const uint8_t count = subpageOptionCount(pitSubpage);
    if (count) pitOption = (pitOption + 1) % count;
  }
  pitLastInputMs = millis();
  pitNeedsRedraw = true;
}

static void applyPitSubpage() {
  char confirm[28] = "OK";
  if (pitSubpage == SUB_QUALITY) {
    setSelectedMode(pitOption == 1 ? MODE_QUALITY : MODE_FAST, true);
    snprintf(confirm, sizeof(confirm), "OK %s", modeName(selectedMode));
  } else if (pitSubpage == SUB_IMAGE) {
    setSensorProfile(pitOption, true);
    snprintf(confirm, sizeof(confirm), "OK IMG %s", sensorProfileName(sensorProfile));
  } else if (pitSubpage == SUB_HUD) {
    const uint8_t hud = pitOption == 0 ? HUD_OFF : (pitOption == 2 ? HUD_FULL : (pitOption == 3 ? HUD_DEBUG : HUD_LIGHT));
    setHudMode(hud, true);
    snprintf(confirm, sizeof(confirm), "OK HUD %s", hudOptionName(pitOption));
  } else if (pitSubpage == SUB_VIEW) {
    applyViewOption(pitOption);
    snprintf(confirm, sizeof(confirm), "OK VIEW");
  } else if (pitSubpage == SUB_OFFROAD) {
#if ENABLE_V4_IMU_HUD
    if (pitOption == 0) {
      pitState = MENU_OFFROAD_LEVEL;
      pitSubpage = SUB_NONE;
      offroadStaticDrawn = false;
      pitLastInputMs = millis();
      pitNeedsRedraw = true;
      return;
    } else if (pitOption == 1) {
      if (zeroCurrentLevel()) {
        snprintf(confirm, sizeof(confirm), "LEVEL ZEROED");
      } else {
        snprintf(confirm, sizeof(confirm), "IMU NOT READY");
      }
    } else if (pitOption == 2) {
      enterSubpage(SUB_MOUNT);
      return;
    } else if (pitOption == 3) {
      const bool newValue = !imuHudEnabled;
      saveBoolIfChanged("imu_hud_en", imuHudEnabled, newValue);
      imuHudEnabled = newValue;
      overlayNeedsFullPaint = true;
      snprintf(confirm, sizeof(confirm), "OK IMU HUD %s", imuHudEnabled ? "ON" : "OFF");
    } else if (pitOption == 4) {
      const bool newValue = !imuTiltWarnEnabled;
      saveBoolIfChanged("imu_tilt_en", imuTiltWarnEnabled, newValue);
      imuTiltWarnEnabled = newValue;
      overlayNeedsFullPaint = true;
      snprintf(confirm, sizeof(confirm), "OK TILT %s", imuTiltWarnEnabled ? "ON" : "OFF");
    }
#endif
  } else if (pitSubpage == SUB_MOUNT) {
#if ENABLE_V4_IMU_HUD
    if (pitOption == 0) {
      saveU8IfChanged("imu_mount", imuMountMode, 0);
      saveBoolIfChanged("imu_swap", imuSwapAxes, false);
      saveBoolIfChanged("imu_inv_r", imuInvertRoll, false);
      saveBoolIfChanged("imu_inv_p", imuInvertPitch, false);
      imuMountMode = 0;
      imuSwapAxes = false;
      imuInvertRoll = false;
      imuInvertPitch = false;
      snprintf(confirm, sizeof(confirm), "OK NORMAL");
    } else if (pitOption == 1) {
      saveU8IfChanged("imu_mount", imuMountMode, 1);
      saveBoolIfChanged("imu_swap", imuSwapAxes, false);
      saveBoolIfChanged("imu_inv_r", imuInvertRoll, false);
      saveBoolIfChanged("imu_inv_p", imuInvertPitch, false);
      imuMountMode = 1;
      imuSwapAxes = false;
      imuInvertRoll = false;
      imuInvertPitch = false;
      snprintf(confirm, sizeof(confirm), "OK ROTATE 180");
    } else if (pitOption == 2) {
      const bool newValue = !imuSwapAxes;
      saveBoolIfChanged("imu_swap", imuSwapAxes, newValue);
      imuSwapAxes = newValue;
      snprintf(confirm, sizeof(confirm), "OK SWAP %s", imuSwapAxes ? "ON" : "OFF");
    } else if (pitOption == 3) {
      const bool newValue = !imuInvertRoll;
      saveBoolIfChanged("imu_inv_r", imuInvertRoll, newValue);
      imuInvertRoll = newValue;
      snprintf(confirm, sizeof(confirm), "OK INV R %s", imuInvertRoll ? "ON" : "OFF");
    } else if (pitOption == 4) {
      const bool newValue = !imuInvertPitch;
      saveBoolIfChanged("imu_inv_p", imuInvertPitch, newValue);
      imuInvertPitch = newValue;
      snprintf(confirm, sizeof(confirm), "OK INV P %s", imuInvertPitch ? "ON" : "OFF");
    } else {
      pitState = MENU_OPEN;
      pitSubpage = SUB_NONE;
      pitNeedsRedraw = true;
      return;
    }
    imuSmoothReady = false;
    lastDrawnOffroadRollDeg10 = 32767;
    lastDrawnOffroadPitchDeg10 = 32767;
#endif
  } else if (pitSubpage == SUB_DISPLAY) {
    if (pitOption == 0) setBacklightPercent(100, true);
    else if (pitOption == 1) setBacklightPercent(80, true);
    else if (pitOption == 2) setBacklightPercent(60, true);
    else if (pitOption == 3) setBacklightPercent(35, true);
    else if (pitOption == 4) setIdleDimEnabled(!idleDimEnabled, true);
    snprintf(confirm, sizeof(confirm), "OK DISPLAY");
  } else if (pitSubpage == SUB_LED) {
    if (pitOption == 0 && !ledEnabled) toggleLed();
    else if (pitOption == 1 && ledEnabled) toggleLed();
    else if (pitOption == 2) toggleLed();
    snprintf(confirm, sizeof(confirm), "OK LED %s", ledEnabled ? "ON" : "OFF");
  } else if (pitSubpage == SUB_DIAG) {
    if (pitOption == 0) {
      v31LinkBadgeEnabled = !v31LinkBadgeEnabled;
      prefs.putBool("lq_en", v31LinkBadgeEnabled);
      overlayNeedsFullPaint = true;
      snprintf(confirm, sizeof(confirm), "OK BADGE %s", v31LinkBadgeEnabled ? "ON" : "OFF");
    } else if (pitOption == 1) {
      enterReportScreen();
      return;
    } else if (pitOption == 2) {
      resetV31SessionStats();
      enterReportScreen();
      return;
#if ENABLE_V4_IMU_HUD
    } else if (pitOption == 3 && imuUiAvailable()) {
      pitState = MENU_IMU_STATUS;
      pitSubpage = SUB_NONE;
      pitLastInputMs = millis();
      pitNeedsRedraw = true;
      return;
    } else if ((pitOption == 3 && !imuUiAvailable()) || pitOption == 4) {
      pitState = MENU_OPEN;
      pitSubpage = SUB_NONE;
      pitNeedsRedraw = true;
      return;
#endif
    }
  } else if (pitSubpage == SUB_SYSTEM) {
    if (pitOption == 0) {
      restoreLocalLastKnownGood();
      snprintf(confirm, sizeof(confirm), "SAFE RESTORED");
    } else if (pitOption == 1) {
      resetV31SessionStats();
      snprintf(confirm, sizeof(confirm), "SESSION RESET");
    } else {
      pitState = MENU_OPEN;
      pitSubpage = SUB_NONE;
      pitNeedsRedraw = true;
      return;
    }
  }
  drawMenuConfirm(confirm);
  pitState = MENU_OPEN;
  pitSubpage = SUB_NONE;
  pitLastInputMs = millis();
  pitNeedsRedraw = true;
}

static void selectPitItem() {
  if (pitState == MENU_OPEN) {
    if (quickMenuActive) {
      char confirm[28] = "OK";
      const uint8_t quickItem = quickMenuItemAt(pitSelected);
      if (quickItem == QUICK_OFFROAD_LEVEL) {
        pitState = MENU_OFFROAD_LEVEL;
        pitSubpage = SUB_NONE;
        offroadStaticDrawn = false;
        pitNeedsRedraw = true;
        return;
      } else if (quickItem == QUICK_ZERO_LEVEL) {
        if (zeroCurrentLevel()) {
          snprintf(confirm, sizeof(confirm), "LEVEL ZEROED");
        } else {
          snprintf(confirm, sizeof(confirm), "IMU NOT READY");
        }
      } else if (quickItem == QUICK_QUALITY) {
        setSelectedMode(nextMode(selectedMode), true);
        snprintf(confirm, sizeof(confirm), "OK %s", modeName(selectedMode));
      }
#if ENABLE_V4_IMU_HUD
      else if (quickItem == QUICK_IMU_HUD) {
        const bool newValue = !imuHudEnabled;
        saveBoolIfChanged("imu_hud_en", imuHudEnabled, newValue);
        imuHudEnabled = newValue;
        overlayNeedsFullPaint = true;
        snprintf(confirm, sizeof(confirm), "OK IMU HUD %s", imuHudEnabled ? "ON" : "OFF");
      }
#endif
      else if (quickItem == QUICK_LED) {
        toggleLed();
        snprintf(confirm, sizeof(confirm), "OK LED %s", ledEnabled ? "ON" : "OFF");
      } else if (quickItem == QUICK_DISPLAY) {
        enterSubpage(SUB_DISPLAY);
        return;
      } else if (quickItem == QUICK_DIAG) {
        enterSubpage(SUB_DIAG);
        return;
      } else if (quickItem == QUICK_EXIT) {
        exitPitMenu();
        return;
      }
      drawMenuConfirm(confirm);
      pitLastInputMs = millis();
      pitNeedsRedraw = true;
      return;
    }

    const uint8_t fullItem = fullMenuItemAt(pitSelected);
    if (fullItem == PIT_DRIVE) enterSubpage(SUB_QUALITY);
    else if (fullItem == PIT_OFFROAD) enterSubpage(SUB_OFFROAD);
    else if (fullItem == PIT_DISPLAY) enterSubpage(SUB_DISPLAY);
    else if (fullItem == PIT_DIAG) enterSubpage(SUB_DIAG);
    else if (fullItem == PIT_SYSTEM) enterSubpage(SUB_SYSTEM);
    else if (fullItem == PIT_BACK) {
      exitPitMenu();
    }
  } else if (pitState == MENU_SUBPAGE) {
    applyPitSubpage();
  }
}

static void updatePitStopMenu() {
  if (pitState == NORMAL_VIEW) return;
  if (pitState == MENU_OFFROAD_LEVEL) {
#if ENABLE_V4_IMU_HUD
    drawOffroadLevelScreen(false);
#endif
    return;
  }
  if (millis() - pitLastInputMs >= PIT_MENU_TIMEOUT_MS) {
    exitPitMenu();
    return;
  }
  if (pitState == MENU_IMU_STATUS) {
#if ENABLE_V4_IMU_HUD
    drawImuStatusScreen(false);
#endif
    return;
  }
  drawPitStopMenu();
}

static ButtonEvent updateButton() {
  if (!ENABLE_MODE_BUTTON) return BTN_NONE;

  const uint32_t now = millis();
  const bool rawDown = digitalRead(MODE_BUTTON_PIN) == LOW;

  if (rawDown != buttonRawDown) {
    buttonRawDown = rawDown;
    buttonRawChangedMs = now;
  }

  if (now - buttonRawChangedMs >= MODE_BUTTON_DEBOUNCE_MS && buttonStableDown != buttonRawDown) {
    buttonStableDown = buttonRawDown;

    if (buttonStableDown) {
      if (pendingSingleClick && now - pendingSingleClickMs <= MODE_BUTTON_DOUBLE_CLICK_MS) {
        pendingSingleClick = false;
        suppressNextRelease = true;
        buttonPressedMs = now;
        return BTN_DOUBLE;
      }
      buttonPressedMs = now;
    } else {
      const uint32_t heldMs = now - buttonPressedMs;

      if (suppressNextRelease) {
        suppressNextRelease = false;
        pendingSingleClick = false;
        return BTN_NONE;
      }

      if (heldMs >= MODE_BUTTON_VERY_LONG_PRESS_MS) {
        pendingSingleClick = false;
        return BTN_VERY_LONG;
      }

      if (heldMs >= MODE_BUTTON_LONG_PRESS_MS) {
        pendingSingleClick = false;
        return BTN_LONG;
      }

      pendingSingleClick = true;
      pendingSingleClickMs = now;
    }
  }

  if (pendingSingleClick && now - pendingSingleClickMs > MODE_BUTTON_DOUBLE_CLICK_MS) {
    pendingSingleClick = false;
    return BTN_SHORT;
  }

  return BTN_NONE;
}

static void handleButtonEvent(ButtonEvent event) {
  if (event == BTN_NONE) return;
  noteUserInput();

  if (event == BTN_VERY_LONG) {
    restoreLocalLastKnownGood();
    if (pitState != NORMAL_VIEW) exitPitMenu();
    return;
  }

  if (pitState == MENU_OFFROAD_LEVEL) {
    if (event == BTN_DOUBLE) {
      pitState = MENU_OPEN;
      pitSubpage = SUB_NONE;
      pitLastInputMs = millis();
      pitNeedsRedraw = true;
      offroadStaticDrawn = false;
    } else if (event == BTN_LONG) {
#if ENABLE_V4_IMU_HUD
      if (zeroCurrentLevel()) drawMenuConfirm("LEVEL ZEROED");
      else drawMenuConfirm("IMU NOT READY");
      offroadStaticDrawn = false;
      pitLastInputMs = millis();
      pitNeedsRedraw = true;
#endif
    } else {
      pitState = MENU_OPEN;
      quickMenuActive = false;
      pitLastInputMs = millis();
      pitNeedsRedraw = true;
    }
    return;
  }

  if (pitState == MENU_REPORT || pitState == MENU_OFFROAD_LEVEL || pitState == MENU_IMU_STATUS) {
    if (event == BTN_DOUBLE) {
      exitPitMenu();
    } else {
      pitState = MENU_OPEN;
      quickMenuActive = false;
      pitLastInputMs = millis();
      pitNeedsRedraw = true;
    }
    return;
  }

  if (event == BTN_DOUBLE) {
    if (pitState == NORMAL_VIEW) {
      enterPitMenu(false);
    } else if (pitState == MENU_SUBPAGE) {
      pitState = MENU_OPEN;
      pitSubpage = SUB_NONE;
      pitLastInputMs = millis();
      pitNeedsRedraw = true;
    } else {
      exitPitMenu();
    }
    return;
  }

  if (pitState == NORMAL_VIEW) {
    if (event == BTN_SHORT) {
      setSelectedMode(nextMode(selectedMode), true);
    } else if (event == BTN_LONG) {
      enterPitMenu(true);
    }
    return;
  }

  pitLastInputMs = millis();
  if (event == BTN_SHORT) {
    nextPitItem();
  } else if (event == BTN_LONG) {
    selectPitItem();
  }
}


static void loadSelectedMode() {
  prefs.begin("fpv_rx", false);
  const uint8_t stored = prefs.getUChar("mode", DEFAULT_MODE);
  selectedMode = sanitizeMode(stored);
  displayedMode = selectedMode;
  ledEnabled = prefs.getBool("led", false);
  sensorProfile = prefs.getUChar("img_prof", SENSOR_PROFILE_DEFAULT);
  if (sensorProfile > SENSOR_PROFILE_SETUP) sensorProfile = SENSOR_PROFILE_DEFAULT;
  viewRotation = prefs.getUChar("rot", DEFAULT_ROTATION);
  if (viewRotation > 3) viewRotation = DEFAULT_ROTATION;
  fitMode = prefs.getUChar("fit", DEFAULT_FIT_MODE);
  if (fitMode > FIT_LETTERBOX) fitMode = DEFAULT_FIT_MODE;
  hudMode = prefs.getUChar("hud", DEFAULT_HUD_MODE);
  if (hudMode > HUD_DEBUG) hudMode = DEFAULT_HUD_MODE;
  lkgMode = sanitizeMode(prefs.getUChar("lkg_qmode", selectedMode));
  lkgHudMode = prefs.getUChar("lkg_hud", hudMode);
  if (lkgHudMode > HUD_DEBUG) lkgHudMode = DEFAULT_HUD_MODE;
  v31LinkBadgeEnabled = prefs.getBool("lq_en", true);
  backlightPercent = prefs.getUChar("bl_pct", DEFAULT_BACKLIGHT_PERCENT);
  if (backlightPercent > 100 || backlightPercent < BACKLIGHT_MIN_PERCENT) backlightPercent = DEFAULT_BACKLIGHT_PERCENT;
  idleDimEnabled = prefs.getBool("bl_dim", BACKLIGHT_IDLE_DIM_DEFAULT);
#if ENABLE_V4_IMU_HUD
  imuHudEnabled = prefs.getBool("imu_hud_en", true);
  imuTiltWarnEnabled = prefs.getBool("imu_tilt_en", true);
  imuZeroRollDeg10 = prefs.getShort("imu_zr", 0);
  imuZeroPitchDeg10 = prefs.getShort("imu_zp", 0);
  imuMountMode = prefs.getUChar("imu_mount", 0);
  if (imuMountMode > 1) imuMountMode = 0;
  imuSwapAxes = prefs.getBool("imu_swap", false);
  imuInvertRoll = prefs.getBool("imu_inv_r", false);
  imuInvertPitch = prefs.getBool("imu_inv_p", false);
#endif
  resetV31SessionStats();
}

static void pollModeButton() {
  handleButtonEvent(updateButton());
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
  if (hudVisible()) {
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
  if (fitMode == FIT_NATIVE) {
    imageOffsetX = videoX;
    imageOffsetY = videoY;
  } else {
    imageOffsetX = videoX + (videoW - jpeg.getWidth()) / 2;
    imageOffsetY = videoY + (videoH - jpeg.getHeight()) / 2;
  }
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
  Serial.printf("[BOOT] %s\n", FW_NAME);
  Serial.printf("[BOOT] FW_VERSION=%s\n", FW_VERSION);
  Serial.printf("[BOOT] BUILD=%s\n", BUILD_TAG);
  Serial.printf("[BOOT] DISPLAY=%dx%d ROT=%d\n", DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_ROTATION);
  Serial.printf("[BOOT] MODE_BUTTON_PIN=%d\n", MODE_BUTTON_PIN);
  Serial.printf("[BOOT] FEATURES overlay=%d linkBadge=%d session=%d backlight=%d imuHud=%d\n",
                ENABLE_OVERLAY, ENABLE_V31_LINK_QUALITY, ENABLE_V31_SESSION_BLACKBOX, ENABLE_V31_BACKLIGHT_PWM, ENABLE_V4_IMU_HUD);
  loadSelectedMode();
  if (ENABLE_MODE_BUTTON) {
    pinMode(MODE_BUTTON_PIN, INPUT_PULLUP);
  }
  initRgbStatusLed();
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
  pollControlSocket();
  pollImuSocket();
  sendPing();
  servicePendingControl();
  serviceLastKnownGood();
  serviceBacklight();
  updatePitStopMenu();

  FrameSlot *slot = nullptr;
  if (pitState != NORMAL_VIEW) {
    if (xQueueReceive(frameQueue, &slot, 0) == pdTRUE) returnFreeBuffer(slot);
    vTaskDelay(1);
    return;
  }

  if (xQueueReceive(frameQueue, &slot, pdMS_TO_TICKS(1)) == pdTRUE) {
    ++decodeWindowFrames;
    displayedMode = slot->mode;
    if (!decodeAndDraw(slot)) {
      ++decodeErrors;
    } else {
      ++framesDisplayed;
      ++displayWindowFrames;
      if (hudVisible() && (overlayNeedsFullPaint || now - lastOverlayFastMs >= OVERLAY_FAST_UPDATE_MS ||
          now - lastOverlayStatsMs >= OVERLAY_STATS_UPDATE_MS || imuHudDue(now))) {
        drawOverlayBars(overlayNeedsFullPaint);
      }
      drawOverlayReticle();
    }
    returnFreeBuffer(slot);
  }

  if (hudVisible() && (overlayNeedsFullPaint || imuHudDue(now))) {
    drawOverlayBars(true);
  }

  if (now - fpsWindowMs >= 1000) {
    fpsDecode = decodeWindowFrames * 1000UL / (now - fpsWindowMs);
    fpsDisplay = displayWindowFrames * 1000UL / (now - fpsWindowMs);
    decodeWindowFrames = 0;
    displayWindowFrames = 0;
    fpsWindowMs = now;
  }
  updateV31Metrics1Hz();
  if (now - lastStatsLogMs >= DEBUG_STATS_INTERVAL_MS) {
    lastStatsLogMs = now;
    Serial.printf("[PERF] %s dec=%lu dsp=%lu rx=%lu drop=%lu lost=%lu inc=%lu err=%lu rssi=%d lat=%lums imu=%s imuRx=%lu\n",
                  modeName(displayedMode), fpsDecode, fpsDisplay, framesReceived, framesDropped,
                  udpPacketsLost, incompleteFrames, packetErrors + decodeErrors, WiFi.RSSI(), latencyEstimateMs,
                  imuPerfStatus(now), imuPerfPackets());
  }
  vTaskDelay(1);
}
