#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <lwip/sockets.h>
#include <lwip/tcp.h>

#include "config.h"
#include "camera_pins.h"
#include "HtmlPage.h"

static httpd_handle_t controlServer = nullptr;
static httpd_handle_t streamServer = nullptr;
static camera_config_t cameraConfig = {};
static SemaphoreHandle_t cameraMutex = nullptr;

static volatile uint32_t streamClients = 0;
static volatile uint32_t captureErrors = 0;
static volatile uint32_t measuredFps = 0;
static volatile bool cameraReady = false;
static bool hasPsram = false;
static bool ledOn = FLASH_LED_DEFAULT;
static bool flipOn = false;
static bool mirrorOn = false;
static framesize_t currentFrameSize = DEFAULT_FRAME_SIZE;
static int currentJpegQuality = DEFAULT_JPEG_QUALITY;
static char lastCommand[32] = "boot";
static char lastError[64] = "";

static const char *frameSizeName(framesize_t size) {
  return size == FRAMESIZE_QQVGA ? "QQVGA" : "QVGA";
}

static void setLastCommand(const char *command) {
  snprintf(lastCommand, sizeof(lastCommand), "%s", command);
}

static void setLastError(const char *error) {
  snprintf(lastError, sizeof(lastError), "%s", error);
}

static void fillCameraConfig() {
  cameraConfig.ledc_channel = LEDC_CHANNEL_0;
  cameraConfig.ledc_timer = LEDC_TIMER_0;
  cameraConfig.pin_d0 = Y2_GPIO_NUM;
  cameraConfig.pin_d1 = Y3_GPIO_NUM;
  cameraConfig.pin_d2 = Y4_GPIO_NUM;
  cameraConfig.pin_d3 = Y5_GPIO_NUM;
  cameraConfig.pin_d4 = Y6_GPIO_NUM;
  cameraConfig.pin_d5 = Y7_GPIO_NUM;
  cameraConfig.pin_d6 = Y8_GPIO_NUM;
  cameraConfig.pin_d7 = Y9_GPIO_NUM;
  cameraConfig.pin_xclk = XCLK_GPIO_NUM;
  cameraConfig.pin_pclk = PCLK_GPIO_NUM;
  cameraConfig.pin_vsync = VSYNC_GPIO_NUM;
  cameraConfig.pin_href = HREF_GPIO_NUM;
  cameraConfig.pin_sccb_sda = SIOD_GPIO_NUM;
  cameraConfig.pin_sccb_scl = SIOC_GPIO_NUM;
  cameraConfig.pin_pwdn = PWDN_GPIO_NUM;
  cameraConfig.pin_reset = RESET_GPIO_NUM;
  cameraConfig.xclk_freq_hz = DEFAULT_XCLK_FREQ;
  cameraConfig.pixel_format = PIXFORMAT_JPEG;
  cameraConfig.frame_size = FRAMESIZE_QVGA;
  cameraConfig.jpeg_quality = hasPsram ? DEFAULT_JPEG_QUALITY : 20;
  cameraConfig.fb_count = 1;
  cameraConfig.fb_location = hasPsram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  cameraConfig.grab_mode = CAMERA_GRAB_LATEST;
}

static bool initCamera() {
  fillCameraConfig();
  esp_err_t error = ESP_FAIL;
  for (uint8_t attempt = 1; attempt <= 3; ++attempt) {
    error = esp_camera_init(&cameraConfig);
    if (error == ESP_OK) break;
    Serial.printf("[CAM] Init attempt %u failed: 0x%x\n", attempt, error);
    esp_camera_deinit();
    pinMode(PWDN_GPIO_NUM, OUTPUT);
    digitalWrite(PWDN_GPIO_NUM, HIGH);
    delay(60);
    digitalWrite(PWDN_GPIO_NUM, LOW);
    delay(140);
  }
  if (error != ESP_OK) {
    cameraReady = false;
    snprintf(lastError, sizeof(lastError), "camera init 0x%x", error);
    Serial.printf("[CAM] Init failed: 0x%x\n", error);
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor) {
    sensor->set_framesize(sensor, FRAMESIZE_QVGA);
    sensor->set_quality(sensor, cameraConfig.jpeg_quality);
    sensor->set_brightness(sensor, 0);
    sensor->set_contrast(sensor, 0);
    sensor->set_saturation(sensor, 0);
    sensor->set_whitebal(sensor, 1);
    sensor->set_exposure_ctrl(sensor, 1);
    sensor->set_gain_ctrl(sensor, 1);
    sensor->set_vflip(sensor, flipOn);
    sensor->set_hmirror(sensor, mirrorOn);
  }
  currentFrameSize = FRAMESIZE_QVGA;
  currentJpegQuality = cameraConfig.jpeg_quality;
  cameraReady = true;
  lastError[0] = '\0';
  Serial.println("[CAM] Init OK");
  Serial.printf("[CAM] PSRAM %s\n", hasPsram ? "YES" : "NO");
  Serial.printf("[CAM] Frame size: %s\n", frameSizeName(currentFrameSize));
  Serial.printf("[CAM] JPEG quality: %d\n", currentJpegQuality);
  return true;
}

static esp_err_t sendJson(httpd_req_t *req, bool ok, const char *message, bool restartStream = false) {
  char body[160];
  snprintf(body, sizeof(body), "{\"ok\":%s,\"message\":\"%s\",\"restartStream\":%s}", ok ? "true" : "false", message, restartStream ? "true" : "false");
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t rootHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, HTML_PAGE, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t statusHandler(httpd_req_t *req) {
  char body[512];
  snprintf(body, sizeof(body),
           "{\"ok\":true,\"uptime\":%lu,\"heap\":%u,\"psram\":%s,\"cameraReady\":%s,\"streamClients\":%lu,\"fps\":%lu,\"captureErrors\":%lu,\"frameSize\":\"%s\",\"jpegQuality\":%d,\"wifiClients\":%u,\"led\":%s,\"flip\":%s,\"mirror\":%s,\"lastCommand\":\"%s\",\"lastError\":\"%s\"}",
           millis() / 1000UL, ESP.getFreeHeap(), hasPsram ? "true" : "false", cameraReady ? "true" : "false",
           streamClients, measuredFps, captureErrors, frameSizeName(currentFrameSize), currentJpegQuality,
           WiFi.softAPgetStationNum(), ledOn ? "true" : "false", flipOn ? "true" : "false", mirrorOn ? "true" : "false", lastCommand, lastError);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t sensorCommand(httpd_req_t *req, const char *command) {
  if (!cameraReady || xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(500)) != pdTRUE) return sendJson(req, false, "Camera busy");
  sensor_t *sensor = esp_camera_sensor_get();
  int result = -1;
  if (sensor) {
    if (!strcmp(command, "qvga")) {
      result = sensor->set_framesize(sensor, FRAMESIZE_QVGA) | sensor->set_quality(sensor, DEFAULT_JPEG_QUALITY);
      if (result == 0) { currentFrameSize = FRAMESIZE_QVGA; currentJpegQuality = DEFAULT_JPEG_QUALITY; }
    } else if (!strcmp(command, "qqvga")) {
      result = sensor->set_framesize(sensor, FRAMESIZE_QQVGA) | sensor->set_quality(sensor, QQVGA_JPEG_QUALITY);
      if (result == 0) { currentFrameSize = FRAMESIZE_QQVGA; currentJpegQuality = QQVGA_JPEG_QUALITY; }
    } else if (!strcmp(command, "flip")) {
      result = sensor->set_vflip(sensor, !flipOn); if (result == 0) flipOn = !flipOn;
    } else if (!strcmp(command, "mirror")) {
      result = sensor->set_hmirror(sensor, !mirrorOn); if (result == 0) mirrorOn = !mirrorOn;
    }
  }
  xSemaphoreGive(cameraMutex);
  if (result != 0) { setLastError("sensor command failed"); return sendJson(req, false, "Command failed"); }
  setLastCommand(command); lastError[0] = '\0';
  return sendJson(req, true, "Command applied");
}

static esp_err_t qvgaHandler(httpd_req_t *req) { return sensorCommand(req, "qvga"); }
static esp_err_t qqvgaHandler(httpd_req_t *req) { return sensorCommand(req, "qqvga"); }
static esp_err_t flipHandler(httpd_req_t *req) { return sensorCommand(req, "flip"); }
static esp_err_t mirrorHandler(httpd_req_t *req) { return sensorCommand(req, "mirror"); }

static esp_err_t ledHandler(httpd_req_t *req) {
  ledOn = !ledOn;
  digitalWrite(FLASH_LED_PIN, ledOn ? HIGH : LOW);
  setLastCommand("led");
  return sendJson(req, true, "Command applied");
}

static esp_err_t restartCameraHandler(httpd_req_t *req) {
  if (xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(2000)) != pdTRUE) return sendJson(req, false, "Camera busy");
  cameraReady = false;
  esp_camera_deinit();
  delay(40);
  const bool ok = initCamera();
  xSemaphoreGive(cameraMutex);
  setLastCommand("restart-camera");
  return sendJson(req, ok, ok ? "Camera restarted" : "Camera restart failed", true);
}

static esp_err_t rebootHandler(httpd_req_t *req) {
  setLastCommand("reboot");
  sendJson(req, true, "Rebooting", true);
  delay(120);
  ESP.restart();
  return ESP_OK;
}

static esp_err_t streamHandler(httpd_req_t *req) {
  static const char boundary[] = "\r\n--frame\r\n";
  static const char contentType[] = "multipart/x-mixed-replace;boundary=frame";
  const size_t jpegCapacity = hasPsram ? 96 * 1024 : 48 * 1024;
  uint8_t *jpegBuffer = hasPsram ? static_cast<uint8_t *>(ps_malloc(jpegCapacity))
                                 : static_cast<uint8_t *>(malloc(jpegCapacity));
  if (!jpegBuffer) {
    ++captureErrors;
    setLastError("stream buffer allocation failed");
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No stream buffer");
  }

  char header[80];
  esp_err_t result = httpd_resp_set_type(req, contentType);
  if (result != ESP_OK) { free(jpegBuffer); return result; }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  const int socketFd = httpd_req_to_sockfd(req);
  const int enabled = 1;
  const timeval sendTimeout = {1, 0};
  setsockopt(socketFd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled));
  setsockopt(socketFd, SOL_SOCKET, SO_SNDTIMEO, &sendTimeout, sizeof(sendTimeout));
  ++streamClients;
  Serial.println("[STREAM] Client connected");
  uint32_t frames = 0;
  uint32_t fpsStart = millis();

  while (result == ESP_OK) {
    if (!cameraReady || xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(250)) != pdTRUE) { vTaskDelay(1); continue; }
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      xSemaphoreGive(cameraMutex);
      ++captureErrors;
      setLastError("frame capture failed");
      vTaskDelay(1);
      continue;
    }
    if (fb->len > jpegCapacity) {
      esp_camera_fb_return(fb);
      xSemaphoreGive(cameraMutex);
      ++captureErrors;
      setLastError("jpeg exceeds stream buffer");
      vTaskDelay(1);
      continue;
    }
    const size_t jpegLength = fb->len;
    memcpy(jpegBuffer, fb->buf, jpegLength);
    esp_camera_fb_return(fb);
    xSemaphoreGive(cameraMutex);

    result = httpd_resp_send_chunk(req, boundary, sizeof(boundary) - 1);
    if (result == ESP_OK) {
      const int length = snprintf(header, sizeof(header), "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", jpegLength);
      result = httpd_resp_send_chunk(req, header, length);
    }
    size_t offset = 0;
    while (result == ESP_OK && offset < jpegLength) {
      const size_t bytesToSend = min(static_cast<size_t>(4096), jpegLength - offset);
      result = httpd_resp_send_chunk(req, reinterpret_cast<const char *>(jpegBuffer + offset), bytesToSend);
      offset += bytesToSend;
      vTaskDelay(1);
    }
    ++frames;
    const uint32_t now = millis();
    if (now - fpsStart >= 1000) {
      measuredFps = frames * 1000UL / (now - fpsStart);
      frames = 0;
      fpsStart = now;
    }
  }

  if (streamClients) --streamClients;
  measuredFps = 0;
  free(jpegBuffer);
  Serial.println("[STREAM] Client disconnected");
  Serial.printf("[STREAM] Capture errors: %lu\n", captureErrors);
  return result;
}

static bool startServers() {
  httpd_config_t controlConfig = HTTPD_DEFAULT_CONFIG();
  controlConfig.server_port = CONTROL_PORT;
  controlConfig.ctrl_port = 32768;
  controlConfig.max_uri_handlers = 10;
  if (httpd_start(&controlServer, &controlConfig) != ESP_OK) return false;

  const httpd_uri_t routes[] = {
    {"/", HTTP_GET, rootHandler, nullptr}, {"/status", HTTP_GET, statusHandler, nullptr},
    {"/qvga", HTTP_POST, qvgaHandler, nullptr}, {"/qqvga", HTTP_POST, qqvgaHandler, nullptr},
    {"/flip", HTTP_POST, flipHandler, nullptr}, {"/mirror", HTTP_POST, mirrorHandler, nullptr},
    {"/led", HTTP_POST, ledHandler, nullptr}, {"/restart-camera", HTTP_POST, restartCameraHandler, nullptr},
    {"/reboot", HTTP_POST, rebootHandler, nullptr}
  };
  for (const auto &route : routes) httpd_register_uri_handler(controlServer, &route);

  httpd_config_t streamConfig = HTTPD_DEFAULT_CONFIG();
  streamConfig.server_port = STREAM_PORT;
  streamConfig.ctrl_port = 32769;
  streamConfig.max_open_sockets = 2;
  streamConfig.lru_purge_enable = true;
  streamConfig.send_wait_timeout = 2;
  if (httpd_start(&streamServer, &streamConfig) != ESP_OK) return false;
  const httpd_uri_t streamRoute = {"/stream", HTTP_GET, streamHandler, nullptr};
  httpd_register_uri_handler(streamServer, &streamRoute);
  Serial.printf("[STREAM] Stream server port %d\n", STREAM_PORT);
  return true;
}

static bool startAccessPoint() {
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  const IPAddress ip(AP_IP_1, AP_IP_2, AP_IP_3, AP_IP_4);
  if (!WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0))) return false;
  if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, WIFI_AP_CHANNEL, false, WIFI_AP_MAX_CLIENTS)) return false;
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  Serial.printf("[WIFI] AP started: %s\n", WIFI_AP_SSID);
  Serial.printf("[WIFI] IP: %s\n", WiFi.softAPIP().toString().c_str());
  Serial.println("[WIFI] Sleep disabled");
  Serial.printf("[WIFI] Channel: %d\n", WIFI_AP_CHANNEL);
  Serial.printf("[WIFI] Max clients: %d\n", WIFI_AP_MAX_CLIENTS);
  return true;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(250);
  Serial.printf("\n[BOOT] %s v%s\n", FW_NAME, FW_VERSION);
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);
  ledOn = false;
  hasPsram = psramFound();
  cameraMutex = xSemaphoreCreateMutex();
  if (!cameraMutex) { Serial.println("[BOOT] Mutex allocation failed"); return; }
  initCamera();
  if (!startAccessPoint()) Serial.println("[WIFI] AP start failed");
  if (!startServers()) Serial.println("[HTTP] Server start failed");
}

void loop() {
  static uint32_t lastDebug = 0;
  const uint32_t now = millis();
  if (now - lastDebug >= 5000) {
    lastDebug = now;
    Serial.printf("[SYS] Heap %u, clients %lu, fps %lu\n", ESP.getFreeHeap(), streamClients, measuredFps);
  }
  delay(1);
}
