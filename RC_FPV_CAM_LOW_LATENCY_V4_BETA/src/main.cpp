#include <Arduino.h>
#include "config.h"

#include <WiFi.h>
#include <esp_camera.h>
#include <esp_wifi.h>
#if ENABLE_V4_IMU_TELEMETRY
#include <Wire.h>
#include <math.h>
#endif
#include <lwip/sockets.h>
#include <fcntl.h>
#include <errno.h>
#include <Preferences.h>

#include "camera_pins.h"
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

static_assert(sizeof(UdpFrameHeader) == 24, "Unexpected UDP header size");
static_assert(UDP_PACKET_SIZE > sizeof(UdpFrameHeader), "UDP packet too small");

static int udpSocket = -1;
static int controlSocket = -1;
static int imuSocket = -1;
static sockaddr_in receiverAddress = {};
static sockaddr_in receiverControlAddress = {};
static sockaddr_in receiverImuAddress = {};
static uint8_t packetBuffer[UDP_PACKET_SIZE];
static uint8_t ctrlBuffer[128];
static Preferences prefs;
static uint32_t frameId = 0;
static uint32_t sentFrames = 0;
static uint32_t sentChunks = 0;
static uint32_t droppedFrames = 0;
static uint32_t sendErrors = 0;
static uint32_t measuredFps = 0;
static uint8_t activeMode = DEFAULT_MODE;
static bool ledEnabled = false;
static uint8_t sensorProfile = DEFAULT_SENSOR_PROFILE;
static uint8_t lkgMode = DEFAULT_MODE;
static uint8_t lkgSensorProfile = DEFAULT_SENSOR_PROFILE;
static bool cameraProbation = false;
static uint32_t cameraProbationStartedMs = 0;
static uint32_t lastCameraSafeTickMs = 0;
static uint8_t cameraProbationBadCount = 0;
static uint32_t controlSessionId = 0;
static uint16_t lastProcessedSeq = 0;
static bool haveProcessedSeq = false;
static bool haveControlPeer = false;
static uint32_t lastTelemetryMs = 0;

#if ENABLE_V4_IMU_TELEMETRY
static constexpr uint8_t MPU6050_ADDR_LOW = 0x68;
static constexpr uint8_t MPU6050_ADDR_HIGH = 0x69;
static constexpr uint8_t MPU6050_REG_PWR_MGMT_1 = 0x6B;
static constexpr uint8_t MPU6050_REG_CONFIG = 0x1A;
static constexpr uint8_t MPU6050_REG_ACCEL_XOUT_H = 0x3B;
static constexpr uint8_t MPU6050_REG_WHO_AM_I = 0x75;
static constexpr uint8_t MPU6050_FLAG_OK = 0x01;

static uint8_t imuAddress = MPU6050_ADDR_LOW;
static bool imuAvailable = false;
static bool imuNotFoundLogged = false;
static bool imuHaveFilteredAngles = false;
static bool imuWasFoundOnce = false;
static float imuRollFiltered = 0.0f;
static float imuPitchFiltered = 0.0f;
static int16_t imuRollDeg10 = 0;
static int16_t imuPitchDeg10 = 0;
static int16_t imuTempDeg10 = 0;
static uint16_t imuSeq = 0;
static uint32_t lastImuSampleMs = 0;
static uint32_t lastImuSendMs = 0;
static uint32_t imuSamples = 0;
static uint32_t imuSentPackets = 0;
static uint8_t imuConsecutiveErrors = 0;
static uint32_t lastImuRetryMs = 0;
static int imuSdaPin = IMU_I2C_SDA;
static int imuSclPin = IMU_I2C_SCL;
#endif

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

static bool openImuSocket() {
#if ENABLE_V4_IMU_TELEMETRY
  imuSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (imuSocket < 0) return false;
  const int flags = fcntl(imuSocket, F_GETFL, 0);
  if (flags >= 0) fcntl(imuSocket, F_SETFL, flags | O_NONBLOCK);
  receiverImuAddress.sin_family = AF_INET;
  receiverImuAddress.sin_port = htons(IMU_UDP_PORT);
  receiverImuAddress.sin_addr.s_addr = inet_addr(RECEIVER_IP);
#endif
  return true;
}

static bool openControlSocket() {
  controlSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (controlSocket < 0) return false;
  const int flags = fcntl(controlSocket, F_GETFL, 0);
  if (flags >= 0) fcntl(controlSocket, F_SETFL, flags | O_NONBLOCK);
  sockaddr_in localAddress = {};
  localAddress.sin_family = AF_INET;
  localAddress.sin_port = htons(CTRL_UDP_PORT);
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
  if (!openUdpSocket() || !openControlSocket()) return false;
  return true;
}

#if ENABLE_V4_IMU_TELEMETRY
static bool imuWriteRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission(true) == 0;
}

static bool imuReadRegisters(uint8_t reg, uint8_t *data, size_t len) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(static_cast<int>(imuAddress), static_cast<int>(len), static_cast<int>(true)) != len) return false;
  for (size_t i = 0; i < len; ++i) data[i] = Wire.read();
  return true;
}

static bool imuProbeAddress(uint8_t address) {
  imuAddress = address;
  uint8_t who = 0;
  if (!imuReadRegisters(MPU6050_REG_WHO_AM_I, &who, 1)) return false;
  return (who & 0x7E) == 0x68;
}

static bool imuProbePins(int sda, int scl) {
  Wire.end();
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  Wire.begin(sda, scl, IMU_I2C_HZ);
  Wire.setTimeOut(IMU_WIRE_TIMEOUT_MS);
  if (imuProbeAddress(MPU6050_ADDR_LOW) || imuProbeAddress(MPU6050_ADDR_HIGH)) {
    imuSdaPin = sda;
    imuSclPin = scl;
    return true;
  }
  return false;
}

static void initImuTelemetry() {
  Serial.printf("[IMU] init sda=%d scl=%d\n", IMU_I2C_SDA, IMU_I2C_SCL);
#if IMU_I2C_AUTOPROBE_PINS
  const int pinPairs[][2] = {
    { IMU_I2C_SDA, IMU_I2C_SCL },
    { IMU_I2C_SDA, IMU_I2C_FALLBACK_SCL },
    { IMU_I2C_SCL, IMU_I2C_SDA },
    { IMU_I2C_FALLBACK_SCL, IMU_I2C_SDA }
  };
  bool found = false;
  for (uint8_t i = 0; i < sizeof(pinPairs) / sizeof(pinPairs[0]); ++i) {
    if (imuProbePins(pinPairs[i][0], pinPairs[i][1])) {
      found = true;
      break;
    }
  }
#else
  const bool found = imuProbePins(IMU_I2C_SDA, IMU_I2C_SCL);
#endif
  if (!found) {
    imuAvailable = false;
    if (!imuNotFoundLogged) {
      imuNotFoundLogged = true;
      Serial.println("[IMU] not found, disabled");
    }
    lastImuRetryMs = millis();
    return;
  }
  if (!imuWriteRegister(MPU6050_REG_PWR_MGMT_1, 0x00) || !imuWriteRegister(MPU6050_REG_CONFIG, 0x03)) {
    imuAvailable = false;
    if (!imuNotFoundLogged) {
      imuNotFoundLogged = true;
      Serial.println("[IMU] init failed, disabled");
    }
    lastImuRetryMs = millis();
    return;
  }
  imuAvailable = true;
  imuWasFoundOnce = true;
  imuNotFoundLogged = false;
  imuConsecutiveErrors = 0;
  if (imuSocket < 0 && !openImuSocket()) {
    imuAvailable = false;
    Serial.println("[IMU] UDP socket unavailable, telemetry disabled");
    return;
  }
  Serial.printf("[IMU] found addr=0x%02X sda=%d scl=%d\n", imuAddress, imuSdaPin, imuSclPin);
}

static int16_t readBe16(const uint8_t *data) {
  return static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
}

static int16_t clampDeg10(float value) {
  if (value > 1800.0f) return 1800;
  if (value < -1800.0f) return -1800;
  return static_cast<int16_t>(lroundf(value));
}

static void sampleImu() {
  const uint32_t now = millis();
  if (!imuAvailable) {
    if (now - lastImuRetryMs >= IMU_RETRY_MS) initImuTelemetry();
    return;
  }
  if (now - lastImuSampleMs < IMU_SAMPLE_MS) return;
  lastImuSampleMs = now;

  uint8_t data[14] = {};
  if (!imuReadRegisters(MPU6050_REG_ACCEL_XOUT_H, data, sizeof(data))) {
    if (imuConsecutiveErrors < 255) ++imuConsecutiveErrors;
    if (imuConsecutiveErrors >= IMU_MAX_CONSECUTIVE_ERRORS) {
      imuAvailable = false;
      lastImuRetryMs = now;
      Serial.println("[IMU] lost, retry later");
    }
    return;
  }
  imuConsecutiveErrors = 0;
  const float ax = static_cast<float>(readBe16(data));
  const float ay = static_cast<float>(readBe16(data + 2));
  const float az = static_cast<float>(readBe16(data + 4));
  const int16_t tempRaw = readBe16(data + 6);
  const float roll = atan2f(ay, az) * 57.2957795f;
  const float pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2957795f;

  if (!imuHaveFilteredAngles) {
    imuRollFiltered = roll;
    imuPitchFiltered = pitch;
    imuHaveFilteredAngles = true;
  } else {
    imuRollFiltered += IMU_LOW_PASS_ALPHA * (roll - imuRollFiltered);
    imuPitchFiltered += IMU_LOW_PASS_ALPHA * (pitch - imuPitchFiltered);
  }

  imuRollDeg10 = clampDeg10(imuRollFiltered * 10.0f);
  imuPitchDeg10 = clampDeg10(imuPitchFiltered * 10.0f);
  imuTempDeg10 = static_cast<int16_t>(lroundf(((static_cast<float>(tempRaw) / 340.0f) + 36.53f) * 10.0f));
  ++imuSamples;
}

static void sendImuTelemetry() {
  if (!imuAvailable || imuSocket < 0 || WiFi.softAPgetStationNum() == 0) return;
  const uint32_t now = millis();
  if (now - lastImuSendMs < IMU_SEND_MS) return;
  lastImuSendMs = now;

  const ImuPacket packet = {
    IMU_MAGIC,
    IMU_PACKET_VERSION,
    MPU6050_FLAG_OK,
    imuRollDeg10,
    imuPitchDeg10,
    imuTempDeg10,
    ++imuSeq,
    now
  };
  const ssize_t sent = sendto(imuSocket, &packet, sizeof(packet), MSG_DONTWAIT,
                              reinterpret_cast<const sockaddr *>(&receiverImuAddress), sizeof(receiverImuAddress));
  if (sent == static_cast<ssize_t>(sizeof(packet))) {
    ++imuSentPackets;
#if ENABLE_DEBUG_IMU_LOGS
    if (imuSeq % 10 == 0) {
      Serial.printf("[IMU] tx seq=%u roll=%+.1f pitch=%+.1f\n",
                    imuSeq, imuRollDeg10 / 10.0f, imuPitchDeg10 / 10.0f);
    }
#endif
  }
}

static void serviceImuTelemetry() {
  sampleImu();
  sendImuTelemetry();
}

static const char *imuPerfStatus() {
  return imuAvailable ? "on" : "off";
}

static uint32_t imuPerfHz(uint32_t now) {
  return imuSamples / max(1UL, now / 1000UL);
}
#else
static void initImuTelemetry() {}
static void serviceImuTelemetry() {}
static const char *imuPerfStatus() { return "off"; }
static uint32_t imuPerfHz(uint32_t) { return 0; }
#endif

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
  prefs.begin("fpv_cam", false);
  const uint8_t storedMode = prefs.getUChar("mode", DEFAULT_MODE);
  activeMode = sanitizeMode(storedMode);
  lkgMode = sanitizeMode(prefs.getUChar("lkg_qmode", activeMode));
  sensorProfile = prefs.getUChar("img_prof", DEFAULT_SENSOR_PROFILE);
  if (sensorProfile > SENSOR_PROFILE_SETUP) sensorProfile = SENSOR_PROFILE_DEFAULT;
  lkgSensorProfile = prefs.getUChar("lkg_img_prof", sensorProfile);
  if (lkgSensorProfile > SENSOR_PROFILE_SETUP) lkgSensorProfile = SENSOR_PROFILE_DEFAULT;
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
  if (save && ENABLE_V3_LAST_KNOWN_GOOD) {
    cameraProbation = true;
    cameraProbationStartedMs = millis();
    cameraProbationBadCount = 0;
  }
  Serial.printf("[CTRL] Mode %s, quality %d\n", modeName(), selectedJpegQuality());
}

static void applyLed(bool enabled, bool save) {
  ledEnabled = enabled;
  digitalWrite(FLASH_LED_PIN, ledEnabled ? HIGH : LOW);
  if (save) prefs.putBool("led", ledEnabled);
  Serial.printf("[CTRL] LED %s\n", ledEnabled ? "ON" : "OFF");
}

static const char *sensorProfileName(uint8_t profile) {
  if (profile == SENSOR_PROFILE_DAY) return "DAY";
  if (profile == SENSOR_PROFILE_INDOOR) return "INDOOR";
  if (profile == SENSOR_PROFILE_NIGHT) return "NIGHT";
  if (profile == SENSOR_PROFILE_SETUP) return "SETUP";
  return "DEFAULT";
}

static void applySensorProfile(uint8_t profile, bool save) {
  if (!ENABLE_V3_SENSOR_PROFILES) return;
  if (profile > SENSOR_PROFILE_SETUP) profile = SENSOR_PROFILE_DEFAULT;
  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor) return;
  sensor->set_colorbar(sensor, profile == SENSOR_PROFILE_SETUP);
  sensor->set_whitebal(sensor, 1);
  sensor->set_gain_ctrl(sensor, 1);
  sensor->set_exposure_ctrl(sensor, 1);
  if (profile == SENSOR_PROFILE_DAY) {
    sensor->set_brightness(sensor, 0);
    sensor->set_contrast(sensor, 1);
    sensor->set_saturation(sensor, 1);
  } else if (profile == SENSOR_PROFILE_INDOOR) {
    sensor->set_brightness(sensor, 1);
    sensor->set_contrast(sensor, 0);
    sensor->set_saturation(sensor, 0);
  } else if (profile == SENSOR_PROFILE_NIGHT) {
    sensor->set_brightness(sensor, 2);
    sensor->set_contrast(sensor, 1);
    sensor->set_saturation(sensor, -1);
  } else if (profile == SENSOR_PROFILE_SETUP) {
    sensor->set_brightness(sensor, 0);
    sensor->set_contrast(sensor, 0);
    sensor->set_saturation(sensor, 0);
  } else {
    sensor->set_brightness(sensor, 0);
    sensor->set_contrast(sensor, 0);
    sensor->set_saturation(sensor, 0);
  }
  sensorProfile = profile;
  if (save) prefs.putUChar("img_prof", sensorProfile);
  if (save && ENABLE_V3_LAST_KNOWN_GOOD) {
    cameraProbation = true;
    cameraProbationStartedMs = millis();
    cameraProbationBadCount = 0;
  }
  Serial.printf("[CTRL] IMG %s\n", sensorProfileName(sensorProfile));
}

static void restoreLastKnownGood() {
  cameraProbation = false;
  applyMode(lkgMode, false);
  applySensorProfile(lkgSensorProfile, false);
  applyLed(false, false);
  prefs.putUChar("mode", activeMode);
  prefs.putUChar("img_prof", sensorProfile);
  prefs.putBool("led", ledEnabled);
  Serial.println("[SAFE] Restored camera LKG");
}

static void serviceCameraLastKnownGood() {
  if (!ENABLE_V3_LAST_KNOWN_GOOD || !cameraProbation) return;
  const uint32_t now = millis();
  if (now - lastCameraSafeTickMs < 1000) return;
  lastCameraSafeTickMs = now;
  if (measuredFps > 0 && measuredFps < LKG_MIN_FPS) ++cameraProbationBadCount;
  if (cameraProbationBadCount >= LKG_MAX_BAD_COUNT) {
    restoreLastKnownGood();
    return;
  }
  if (now - cameraProbationStartedMs >= LKG_PROBATION_MS) {
    lkgMode = activeMode;
    lkgSensorProfile = sensorProfile;
    prefs.putUChar("lkg_qmode", lkgMode);
    prefs.putUChar("lkg_img_prof", lkgSensorProfile);
    cameraProbation = false;
  }
}

static void sendCtrlPacket(uint8_t type, uint16_t seq, uint16_t cmd, const void *payload, uint16_t len,
                           const sockaddr_in &target) {
  if (controlSocket < 0 || len > sizeof(ctrlBuffer) - sizeof(CtrlHdr)) return;
  CtrlHdr header = { CTRL_MAGIC, CTRL_VER, type, seq, controlSessionId, cmd, len };
  memcpy(ctrlBuffer, &header, sizeof(header));
  if (payload && len) memcpy(ctrlBuffer + sizeof(header), payload, len);
  sendto(controlSocket, ctrlBuffer, sizeof(header) + len, MSG_DONTWAIT,
         reinterpret_cast<const sockaddr *>(&target), sizeof(target));
}

static void sendAck(uint16_t seq, uint16_t cmd, const sockaddr_in &target) {
  sendCtrlPacket(CTRL_TYPE_ACK, seq, cmd, nullptr, 0, target);
}

static void sendTelemetry() {
  if (!ENABLE_V3_TELEMETRY || !haveControlPeer || millis() - lastTelemetryMs < TELEMETRY_INTERVAL_MS) return;
  lastTelemetryMs = millis();
  CameraTelemetry tel = {
    sentFrames,
    sentChunks,
    droppedFrames,
    static_cast<uint16_t>(measuredFps * 10),
    activeMode,
    static_cast<uint8_t>(ledEnabled ? 1 : 0),
    sensorProfile,
    0,
    millis()
  };
  sendCtrlPacket(CTRL_TYPE_TEL, 0, 0, &tel, sizeof(tel), receiverControlAddress);
}

static void pollControlSocket() {
  if (!ENABLE_V3_RELIABLE_CONTROL || controlSocket < 0) return;
  for (;;) {
    sockaddr_in source = {};
    socklen_t sourceLen = sizeof(source);
    const ssize_t readBytes = recvfrom(controlSocket, ctrlBuffer, sizeof(ctrlBuffer), MSG_DONTWAIT,
                                       reinterpret_cast<sockaddr *>(&source), &sourceLen);
    if (readBytes <= 0) return;
    if (readBytes < static_cast<ssize_t>(sizeof(CtrlHdr))) continue;
    CtrlHdr header;
    memcpy(&header, ctrlBuffer, sizeof(header));
    if (header.magic != CTRL_MAGIC || header.ver != CTRL_VER ||
        header.len > readBytes - static_cast<ssize_t>(sizeof(CtrlHdr))) continue;
    receiverControlAddress = source;
    haveControlPeer = true;
    if (header.type == CTRL_TYPE_PING) {
      sendCtrlPacket(CTRL_TYPE_PONG, header.seq, header.cmd, ctrlBuffer + sizeof(CtrlHdr), header.len, source);
      continue;
    }
    if (header.type == CTRL_TYPE_HELLO) {
      sendAck(header.seq, header.cmd, source);
      continue;
    }
    if (header.type != CTRL_TYPE_CMD) continue;
    if (haveProcessedSeq && header.seq == lastProcessedSeq) {
      sendAck(header.seq, header.cmd, source);
      continue;
    }
    haveProcessedSeq = true;
    lastProcessedSeq = header.seq;
    const uint8_t value = header.len >= 1 ? ctrlBuffer[sizeof(CtrlHdr)] : 0;
    if (header.cmd == CMD_SET_QMODE) applyMode(value, true);
    else if (header.cmd == CMD_SET_LED) applyLed(value != 0, true);
    else if (header.cmd == CMD_SET_SENSOR_PROFILE) applySensorProfile(value, true);
    else if (header.cmd == CMD_RESTORE_LKG) restoreLastKnownGood();
    sendAck(header.seq, header.cmd, source);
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
    ++sentChunks;
  }
  return true;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(120);
  Serial.printf("\n[BOOT] %s %s\n", FW_NAME, FW_VERSION);
  Serial.printf("[BOOT] BUILD=%s\n", BUILD_TAG);
  loadMode();
  controlSessionId = esp_random();
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, ledEnabled ? HIGH : LOW);
  if (!startAccessPoint()) Serial.println("[WIFI] AP/socket start failed");
  else Serial.printf("[WIFI] AP %s ch%d, UDP %s:%u ctrl:%u imu:%u\n", WIFI_AP_SSID, WIFI_AP_CHANNEL, RECEIVER_IP, UDP_PORT, CTRL_UDP_PORT, IMU_UDP_PORT);
  if (!initCamera()) Serial.println("[CAM] Init failed");
  else {
    applySensorProfile(sensorProfile, false);
    Serial.printf("[CAM] Mode %s, quality %d, img %s\n", modeName(), selectedJpegQuality(), sensorProfileName(sensorProfile));
  }
  initImuTelemetry();
}

void loop() {
  static uint32_t fpsStarted = millis();
  static uint32_t fpsFrames = 0;
  static uint32_t lastLog = 0;
  const uint32_t now = millis();
  pollControlSocket();
  sendTelemetry();
  serviceImuTelemetry();
  serviceCameraLastKnownGood();

  if (WiFi.softAPgetStationNum() == 0) {
    if (now - lastLog >= DEBUG_STATS_INTERVAL_MS) {
      lastLog = now;
      Serial.printf("[PERF] %s fps=%lu tx=%lu drop=%lu err=%lu imu=%s imuHz=%lu waiting receiver\n",
                    modeName(), measuredFps, sentFrames, droppedFrames, sendErrors,
                    imuPerfStatus(), imuPerfHz(now));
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
    Serial.printf("[PERF] %s fps=%lu tx=%lu drop=%lu err=%lu imu=%s imuHz=%lu\n",
                  modeName(), measuredFps, sentFrames, droppedFrames, sendErrors,
                  imuPerfStatus(), imuPerfHz(now));
  }
  taskYIELD();
}
