#include <Arduino.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <fcntl.h>
#include <errno.h>
#include <Preferences.h>

#include "config.h"
#include "camera_pins.h"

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

static_assert(sizeof(UdpFrameHeader) == 24, "Unexpected UDP header size");
static_assert(UDP_PACKET_SIZE > sizeof(UdpFrameHeader), "UDP packet too small");

static int udpSocket = -1;
static int controlSocket = -1;
static sockaddr_in receiverAddress = {};
static uint8_t packetBuffer[UDP_PACKET_SIZE];
static Preferences prefs;
static uint32_t frameId = 0;
static uint32_t sentFrames = 0;
static uint32_t droppedFrames = 0;
static uint32_t sendErrors = 0;
static uint32_t measuredFps = 0;
static uint8_t activeMode = DEFAULT_MODE;
static bool ledEnabled = false;

struct __attribute__((packed)) ControlPacket {
  uint32_t magic;
  uint8_t version;
  uint8_t command;
  uint8_t value;
  uint8_t reserved;
};
static_assert(sizeof(ControlPacket) == 8, "Unexpected control packet size");

static const char *modeName() {
#if ENABLE_TURBO_USER_MODE
  if (activeMode == MODE_TURBO) return "TURBO";
#endif
  if (activeMode == MODE_QUALITY) return "QUALITY";
  return "FAST";
}

static framesize_t selectedFrameSize() {
#if ENABLE_TURBO_USER_MODE
  if (activeMode == MODE_TURBO) return FRAMESIZE_QQVGA;
#endif
  return DEFAULT_FRAME_SIZE;
}

static int selectedJpegQuality() {
#if ENABLE_TURBO_USER_MODE
  if (activeMode == MODE_TURBO) return TURBO_JPEG_QUALITY;
#endif
  if (activeMode == MODE_QUALITY) return QUALITY_JPEG_QUALITY;
  return FAST_JPEG_QUALITY;
}

static uint8_t sanitizeMode(uint8_t mode) {
#if ENABLE_TURBO_USER_MODE
  if (mode == MODE_TURBO) return MODE_TURBO;
#endif
  if (mode == MODE_QUALITY) return MODE_QUALITY;
  return MODE_FAST;
}

static bool openUdpSocket() {
  udpSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (udpSocket < 0) return false;
  const int flags = fcntl(udpSocket, F_GETFL, 0);
  if (flags >= 0) fcntl(udpSocket, F_SETFL, flags | O_NONBLOCK);
  const int sendBufferSize = UDP_SEND_BUFFER_BYTES;
  setsockopt(udpSocket, SOL_SOCKET, SO_SNDBUF, &sendBufferSize, sizeof(sendBufferSize));
  receiverAddress.sin_family = AF_INET;
  receiverAddress.sin_port = htons(UDP_PORT);
  receiverAddress.sin_addr.s_addr = inet_addr(RECEIVER_IP);
  return true;
}

static bool openControlSocket() {
  controlSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (controlSocket < 0) return false;
  const int flags = fcntl(controlSocket, F_GETFL, 0);
  if (flags >= 0) fcntl(controlSocket, F_SETFL, flags | O_NONBLOCK);
  sockaddr_in localAddress = {};
  localAddress.sin_family = AF_INET;
  localAddress.sin_port = htons(UDP_CONTROL_PORT);
  localAddress.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(controlSocket, reinterpret_cast<const sockaddr *>(&localAddress), sizeof(localAddress)) < 0) {
    close(controlSocket);
    controlSocket = -1;
    return false;
  }
  return true;
}

static bool startAccessPoint() {
  WiFi.mode(WIFI_AP);
  if (WIFI_SLEEP_OFF) {
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
  }
  const IPAddress ip(AP_IP_1, AP_IP_2, AP_IP_3, AP_IP_4);
  if (!WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0))) return false;
  if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, WIFI_AP_CHANNEL, false, WIFI_AP_MAX_CLIENTS)) return false;
  if (WIFI_MAX_TX_POWER) WiFi.setTxPower(WIFI_POWER_19_5dBm);
  return openUdpSocket() && openControlSocket();
}

static bool initCamera() {
  camera_config_t camera = {};
  camera.ledc_channel = LEDC_CHANNEL_0;
  camera.ledc_timer = LEDC_TIMER_0;
  camera.pin_d0 = Y2_GPIO_NUM;
  camera.pin_d1 = Y3_GPIO_NUM;
  camera.pin_d2 = Y4_GPIO_NUM;
  camera.pin_d3 = Y5_GPIO_NUM;
  camera.pin_d4 = Y6_GPIO_NUM;
  camera.pin_d5 = Y7_GPIO_NUM;
  camera.pin_d6 = Y8_GPIO_NUM;
  camera.pin_d7 = Y9_GPIO_NUM;
  camera.pin_xclk = XCLK_GPIO_NUM;
  camera.pin_pclk = PCLK_GPIO_NUM;
  camera.pin_vsync = VSYNC_GPIO_NUM;
  camera.pin_href = HREF_GPIO_NUM;
  camera.pin_sccb_sda = SIOD_GPIO_NUM;
  camera.pin_sccb_scl = SIOC_GPIO_NUM;
  camera.pin_pwdn = PWDN_GPIO_NUM;
  camera.pin_reset = RESET_GPIO_NUM;
  camera.xclk_freq_hz = DEFAULT_XCLK_FREQ;
  camera.pixel_format = PIXFORMAT_JPEG;
  camera.frame_size = selectedFrameSize();
  camera.jpeg_quality = selectedJpegQuality();
  camera.fb_count = 1;
  camera.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  camera.grab_mode = CAMERA_GRAB_LATEST;

  if (esp_camera_init(&camera) != ESP_OK) return false;
  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor) {
    sensor->set_framesize(sensor, camera.frame_size);
    sensor->set_quality(sensor, camera.jpeg_quality);
  }
  return true;
}

static void loadMode() {
  prefs.begin("fpv", false);
  const uint8_t storedMode = prefs.getUChar("mode", DEFAULT_MODE);
  activeMode = sanitizeMode(storedMode);
  ledEnabled = prefs.getBool("led", false);
}

static void applyMode(uint8_t mode, bool save) {
  mode = sanitizeMode(mode);
  if (mode == activeMode) return;
  activeMode = mode;
  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor) {
    sensor->set_framesize(sensor, selectedFrameSize());
    sensor->set_quality(sensor, selectedJpegQuality());
  }
  if (save) prefs.putUChar("mode", activeMode);
  Serial.printf("[CTRL] Mode %s, quality %d\n", modeName(), selectedJpegQuality());
}

static void applyLed(bool enabled, bool save) {
  ledEnabled = enabled;
  digitalWrite(FLASH_LED_PIN, ledEnabled ? HIGH : LOW);
  if (save) prefs.putBool("led", ledEnabled);
  Serial.printf("[CTRL] LED %s\n", ledEnabled ? "ON" : "OFF");
}

static void pollControlSocket() {
  if (controlSocket < 0) return;
  ControlPacket packet;
  for (;;) {
    const ssize_t readBytes = recvfrom(controlSocket, &packet, sizeof(packet), MSG_DONTWAIT, nullptr, nullptr);
    if (readBytes <= 0) return;
    if (readBytes != sizeof(packet) || packet.magic != CONTROL_MAGIC ||
        packet.version != CONTROL_PROTOCOL_VERSION) {
      continue;
    }
    if (packet.command == CONTROL_CMD_MODE) {
      applyMode(packet.value, true);
    } else if (packet.command == CONTROL_CMD_LED) {
      applyLed(packet.value != 0, true);
    }
  }
}

static bool sendFrame(const camera_fb_t *frame) {
  constexpr size_t payloadCapacity = UDP_PACKET_SIZE - sizeof(UdpFrameHeader);
  if (udpSocket < 0 || !frame || frame->len < 4 || frame->len > JPEG_MAX_FRAME_SIZE) return false;
  const uint16_t totalChunks = (frame->len + payloadCapacity - 1) / payloadCapacity;
  const uint32_t id = ++frameId;
  const uint32_t timestamp = millis();

  for (uint16_t chunk = 0; chunk < totalChunks; ++chunk) {
    const size_t offset = static_cast<size_t>(chunk) * payloadCapacity;
    const uint16_t payloadSize = min(payloadCapacity, frame->len - offset);
    const UdpFrameHeader header = {
      UDP_MAGIC, id, timestamp, static_cast<uint32_t>(frame->len), chunk, totalChunks,
      payloadSize, activeMode, UDP_PROTOCOL_VERSION
    };
    memcpy(packetBuffer, &header, sizeof(header));
    memcpy(packetBuffer + sizeof(header), frame->buf + offset, payloadSize);
    const ssize_t sent = sendto(udpSocket, packetBuffer, sizeof(header) + payloadSize, MSG_DONTWAIT,
                                reinterpret_cast<const sockaddr *>(&receiverAddress), sizeof(receiverAddress));
    if (sent != static_cast<ssize_t>(sizeof(header) + payloadSize)) {
      ++sendErrors;
      return false;
    }
  }
  return true;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(120);
  Serial.printf("\n[BOOT] %s %s\n", FW_NAME, FW_VERSION);
  loadMode();
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, ledEnabled ? HIGH : LOW);
  if (!startAccessPoint()) Serial.println("[WIFI] AP/socket start failed");
  else Serial.printf("[WIFI] AP %s ch%d, UDP %s:%u ctrl:%u\n", WIFI_AP_SSID, WIFI_AP_CHANNEL, RECEIVER_IP, UDP_PORT, UDP_CONTROL_PORT);
  if (!initCamera()) Serial.println("[CAM] Init failed");
  else Serial.printf("[CAM] Mode %s, quality %d\n", modeName(), selectedJpegQuality());
}

void loop() {
  static uint32_t fpsStarted = millis();
  static uint32_t fpsFrames = 0;
  static uint32_t lastLog = 0;
  const uint32_t now = millis();
  pollControlSocket();

  if (WiFi.softAPgetStationNum() == 0) {
    if (now - lastLog >= DEBUG_STATS_INTERVAL_MS) {
      lastLog = now;
      Serial.printf("[STAT] %s waiting receiver, tx:%lu drop:%lu err:%lu\n",
                    modeName(), sentFrames, droppedFrames, sendErrors);
    }
    taskYIELD();
    return;
  }

  camera_fb_t *frame = esp_camera_fb_get();
  if (!frame) {
    ++droppedFrames;
    taskYIELD();
    return;
  }
  if (sendFrame(frame)) {
    ++sentFrames;
    ++fpsFrames;
  } else {
    ++droppedFrames;
  }
  esp_camera_fb_return(frame);

  if (now - fpsStarted >= 1000) {
    measuredFps = fpsFrames * 1000UL / (now - fpsStarted);
    fpsFrames = 0;
    fpsStarted = now;
  }
  if (now - lastLog >= DEBUG_STATS_INTERVAL_MS) {
    lastLog = now;
    Serial.printf("[STAT] %s fps:%lu tx:%lu drop:%lu err:%lu\n",
                  modeName(), measuredFps, sentFrames, droppedFrames, sendErrors);
  }
  taskYIELD();
}
