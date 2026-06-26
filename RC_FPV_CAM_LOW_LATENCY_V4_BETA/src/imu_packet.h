#pragma once

#include <Arduino.h>

struct __attribute__((packed)) ImuPacket {
  uint32_t magic;
  uint8_t version;
  uint8_t flags;
  int16_t rollDeg10;
  int16_t pitchDeg10;
  int16_t tempDeg10;
  uint16_t seq;
  uint32_t uptimeMs;
};

static_assert(sizeof(ImuPacket) == 18, "Unexpected ImuPacket size");
