#pragma once

#include <Arduino.h>

#define CTRL_MAGIC 0x46505633UL
#define CTRL_VER 1

#define CTRL_TYPE_CMD 1
#define CTRL_TYPE_ACK 2
#define CTRL_TYPE_HELLO 3
#define CTRL_TYPE_TEL 4
#define CTRL_TYPE_PING 5
#define CTRL_TYPE_PONG 6

#define CMD_SET_QMODE 1
#define CMD_SET_LED 2
#define CMD_SET_SENSOR_PROFILE 3
#define CMD_SET_VIEW_PROFILE 4
#define CMD_RESTORE_LKG 5

#define SENSOR_PROFILE_DEFAULT 0
#define SENSOR_PROFILE_DAY 1
#define SENSOR_PROFILE_INDOOR 2
#define SENSOR_PROFILE_NIGHT 3
#define SENSOR_PROFILE_SETUP 4

struct __attribute__((packed)) CtrlHdr {
  uint32_t magic;
  uint8_t ver;
  uint8_t type;
  uint16_t seq;
  uint32_t session_id;
  uint16_t cmd;
  uint16_t len;
};

struct __attribute__((packed)) CameraTelemetry {
  uint32_t tx_frames;
  uint32_t tx_chunks;
  uint32_t tx_drop_cam;
  uint16_t fps_x10;
  uint8_t q_mode;
  uint8_t led_on;
  uint8_t sensor_profile;
  uint8_t reserved;
  uint32_t uptime_ms;
};

static_assert(sizeof(CtrlHdr) == 16, "Unexpected CtrlHdr size");
static_assert(sizeof(CameraTelemetry) == 22, "Unexpected telemetry size");
