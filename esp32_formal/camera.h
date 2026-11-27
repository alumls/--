#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// OpenMV BPV v3: mm, mm/s. valid=false 时坐标和速度不得用于闭环控制。
struct CameraFrame {
  uint16_t seq = 0;
  float xMm = 0.0f;
  float yMm = 0.0f;
  float vxMmS = 0.0f;
  float vyMmS = 0.0f;
  bool valid = false;
  float fps = 0.0f;
  uint16_t ageMs = 0;
  uint32_t captureMs = 0;  // OpenMV 的时钟，不可直接与 ESP32 millis() 相减
  uint32_t receivedMs = 0; // ESP32 收到该帧时的 millis()
};

class Camera {
 public:
  explicit Camera(HardwareSerial& uart = Serial1) : uart_(uart) {}

  // 沿用已验证的 ESP32 UART 示例：RX=18、TX=17。
  void begin(uint32_t baud = 115200, int rxPin = 18, int txPin = 17) {
    uart_.begin(baud, SERIAL_8N1, rxPin, txPin);
  }

  // 在 loop() 中频繁调用。只要解析到至少一帧合格协议帧就返回 true。
  bool poll() {
    bool updated = false;
    while (uart_.available() > 0) {
      const int value = uart_.read();
      if (value < 0) break;
      const char ch = static_cast<char>(value);
      if (ch == '\n') {
        if (!discarding_ && length_ > 0) {
          line_[length_] = '\0';
          CameraFrame parsed;
          if (parseFrame(line_, parsed)) {
            parsed.receivedMs = millis();
            last_ = parsed;
            hasFrame_ = true;
            updated = true;
          }
        }
        length_ = 0;
        discarding_ = false;
      } else if (!discarding_) {
        if (length_ < sizeof(line_) - 1) {
          line_[length_++] = ch;
        } else {
          length_ = 0;
          discarding_ = true; // 舍弃超长行，直到下一个换行符
        }
      }
    }
    return updated;
  }

  bool hasFreshFrame(uint32_t maxAgeMs = 200) const {
    return hasFrame_ && static_cast<uint32_t>(millis() - last_.receivedMs) <= maxAgeMs;
  }

  CameraFrame currentFrame(uint32_t maxAgeMs = 200) const {
    CameraFrame frame = last_;
    if (!hasFreshFrame(maxAgeMs)) frame.valid = false;
    return frame;
  }

  // 原地解析一行，可用于协议测试；失败时不修改 out。
  static bool parseFrame(char* line, CameraFrame& out) {
    if (line == nullptr || line[0] != '$') return false;
    size_t length = strlen(line);
    while (length > 0 && line[length - 1] == '\r') line[--length] = '\0';
    char* star = strchr(line, '*');
    if (star == nullptr || star[1] == '\0' || star[2] == '\0' || star[3] != '\0') return false;
    const int high = hexDigit(star[1]);
    const int low = hexDigit(star[2]);
    if (high < 0 || low < 0) return false;
    uint8_t checksum = 0;
    for (const char* p = line + 1; p < star; ++p) checksum ^= static_cast<uint8_t>(*p);
    if (checksum != static_cast<uint8_t>((high << 4) | low)) return false;

    *star = '\0';
    char* fields[12];
    size_t count = 1;
    fields[0] = line + 1;
    for (char* p = line + 1; *p != '\0'; ++p) {
      if (*p == ',') {
        if (count == 12) return false;
        *p = '\0';
        fields[count++] = p + 1;
      }
    }
    if (count != 12 || strcmp(fields[0], "BPV") != 0 ||
        strcmp(fields[1], "3") != 0 || strcmp(fields[2], "M") != 0) return false;

    uint32_t number;
    CameraFrame parsed;
    if (!parseUnsigned(fields[3], 9999, number)) return false;
    parsed.seq = static_cast<uint16_t>(number);
    if (!parseFloat(fields[4], parsed.xMm) || !parseFloat(fields[5], parsed.yMm) ||
        !parseFloat(fields[6], parsed.vxMmS) || !parseFloat(fields[7], parsed.vyMmS)) return false;
    if (!parseUnsigned(fields[8], 1, number)) return false;
    parsed.valid = number == 1;
    if (!parseFloat(fields[9], parsed.fps) || parsed.fps < 0.0f) return false;
    if (!parseUnsigned(fields[10], 65535, number)) return false;
    parsed.ageMs = static_cast<uint16_t>(number);
    if (!parseUnsigned(fields[11], UINT32_MAX, number)) return false;
    parsed.captureMs = number;
    if (parsed.valid && (fabsf(parsed.xMm) > 90.0f || fabsf(parsed.yMm) > 90.0f)) return false;
    out = parsed;
    return true;
  }

 private:
  static int hexDigit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
  }

  static bool parseUnsigned(const char* text, uint32_t maxValue, uint32_t& result) {
    if (*text == '\0') return false;
    uint32_t value = 0;
    for (const char* p = text; *p != '\0'; ++p) {
      if (*p < '0' || *p > '9') return false;
      const uint32_t digit = static_cast<uint32_t>(*p - '0');
      if (digit > maxValue || value > (maxValue - digit) / 10) return false;
      value = value * 10 + digit;
    }
    result = value;
    return true;
  }

  static bool parseFloat(const char* text, float& result) {
    if (*text == '\0') return false;
    char* end = nullptr;
    const float value = strtof(text, &end);
    if (end == text || *end != '\0' || !isfinite(value)) return false;
    result = value;
    return true;
  }

  HardwareSerial& uart_;
  char line_[128] = {};
  size_t length_ = 0;
  bool discarding_ = false;
  bool hasFrame_ = false;
  CameraFrame last_;
};
