#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_camera.h>
#include <esp_wifi.h>

#include "config.h"
#include "camera_pins.h"

struct __attribute__((packed)) UdpFrameHeader {
  uint32_t magic;
  uint32_t frameId;
  uint16_t chunkIndex;
  uint16_t totalChunks;
  uint16_t payloadSize;
  uint32_t frameSize;
};

static_assert(sizeof(UdpFrameHeader) == 18, "Unexpected UDP header size");
static_assert(UDP_PACKET_SIZE > sizeof(UdpFrameHeader), "UDP packet too small");

static WiFiUDP udp;
static const IPAddress receiverIp(RECEIVER_IP_1, RECEIVER_IP_2, RECEIVER_IP_3, RECEIVER_IP_4);
static uint32_t frameId = 0;
static uint32_t sentFrames = 0;
static uint32_t droppedFrames = 0;
static uint32_t sendErrors = 0;
static uint32_t measuredFps = 0;

static bool startAccessPoint() {
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  const IPAddress ip(AP_IP_1, AP_IP_2, AP_IP_3, AP_IP_4);
  if (!WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0))) return false;
  if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, WIFI_AP_CHANNEL, false, WIFI_AP_MAX_CLIENTS)) return false;
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  return udp.begin(UDP_PORT);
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
  camera.frame_size = DEFAULT_MODE_QQVGA ? FRAMESIZE_QQVGA : DEFAULT_FRAME_SIZE;
  camera.jpeg_quality = DEFAULT_JPEG_QUALITY;
  camera.fb_count = 1;
  camera.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  camera.grab_mode = CAMERA_GRAB_LATEST;

  if (esp_camera_init(&camera) != ESP_OK) return false;
  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor) {
    sensor->set_framesize(sensor, camera.frame_size);
    sensor->set_quality(sensor, DEFAULT_JPEG_QUALITY);
  }
  return true;
}

static bool sendFrame(const camera_fb_t *frame) {
  constexpr size_t payloadCapacity = UDP_PACKET_SIZE - sizeof(UdpFrameHeader);
  if (!frame || frame->len == 0 || frame->len > JPEG_MAX_FRAME_SIZE) return false;
  const uint16_t totalChunks = (frame->len + payloadCapacity - 1) / payloadCapacity;
  const uint32_t id = ++frameId;

  for (uint16_t chunk = 0; chunk < totalChunks; ++chunk) {
    const size_t offset = static_cast<size_t>(chunk) * payloadCapacity;
    const uint16_t payloadSize = min(payloadCapacity, frame->len - offset);
    const UdpFrameHeader header = {
      UDP_MAGIC, id, chunk, totalChunks, payloadSize, static_cast<uint32_t>(frame->len)
    };
    if (!udp.beginPacket(receiverIp, UDP_PORT) ||
        udp.write(reinterpret_cast<const uint8_t *>(&header), sizeof(header)) != sizeof(header) ||
        udp.write(frame->buf + offset, payloadSize) != payloadSize ||
        !udp.endPacket()) {
      ++sendErrors;
      return false;
    }
  }
  return true;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(150);
  Serial.printf("\n[BOOT] %s %s\n", FW_NAME, FW_VERSION);
  if (!startAccessPoint()) Serial.println("[WIFI] AP start failed");
  else Serial.printf("[WIFI] AP %s, UDP target %s:%u\n", WIFI_AP_SSID, receiverIp.toString().c_str(), UDP_PORT);
  if (!initCamera()) Serial.println("[CAM] Init failed");
  else Serial.println("[CAM] Init OK");
}

void loop() {
  static uint32_t fpsStarted = millis();
  static uint32_t fpsFrames = 0;
  static uint32_t lastLog = 0;

  if (WiFi.softAPgetStationNum() == 0) {
    delay(1);
    return;
  }

  camera_fb_t *frame = esp_camera_fb_get();
  if (!frame) {
    ++droppedFrames;
    delay(1);
    return;
  }
  if (sendFrame(frame)) {
    ++sentFrames;
    ++fpsFrames;
  } else {
    ++droppedFrames;
  }
  esp_camera_fb_return(frame);

  const uint32_t now = millis();
  if (now - fpsStarted >= 1000) {
    measuredFps = fpsFrames * 1000UL / (now - fpsStarted);
    fpsFrames = 0;
    fpsStarted = now;
  }
  if (now - lastLog >= 5000) {
    lastLog = now;
    Serial.printf("[UDP] fps %lu, sent %lu, drop %lu, err %lu\n", measuredFps, sentFrames, droppedFrames, sendErrors);
  }
  taskYIELD();
}

