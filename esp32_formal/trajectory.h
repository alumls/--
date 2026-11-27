#pragma once

#include <Arduino.h>
#include <math.h>

struct TrajectoryPoint {
  float xMm;
  float yMm;
  uint32_t timeMs; // 从轨迹开始计时；第一点必须为 0
};

struct TrajectorySample {
  float xMm = 0.0f;
  float yMm = 0.0f;
  float vxMmS = 0.0f;
  float vyMmS = 0.0f;
  float axMmS2 = 0.0f;
  float ayMmS2 = 0.0f;
  bool valid = true;
  bool finished = false;
};

class Trajectory {
 public:
  static constexpr size_t kMaxPoints = 16;

  // 默认与相机协议的有效正方形范围一致；可设置得更保守。
  void setBoundsMm(float halfWidth, float halfHeight) {
    if (halfWidth > 0.0f && halfHeight > 0.0f) {
      boundX_ = halfWidth;
      boundY_ = halfHeight;
    }
  }

  bool hold(float xMm, float yMm) {
    if (!inside(xMm, yMm)) return false;
    holdX_ = xMm;
    holdY_ = yMm;
    mode_ = Mode::Hold;
    return true;
  }

  // 从 A 到 B，五次多项式平滑起停。适合起点附近速度接近 0 的情况。
  bool moveTo(float fromX, float fromY, float toX, float toY, uint32_t durationMs) {
    const TrajectoryPoint points[2] = {{fromX, fromY, 0}, {toX, toY, durationMs}};
    return startPath(points, 2, false);
  }

  // 按时刻通过一组点；每段平滑起停，在各中间点速度为 0。
  // loop=true 时，最后一点须与第一点重合，以免循环时目标跳变。
  bool startPath(const TrajectoryPoint* points, size_t count, bool loop = false) {
    if (points == nullptr || count < 2 || count > kMaxPoints || points[0].timeMs != 0) return false;
    for (size_t i = 0; i < count; ++i) {
      if (!inside(points[i].xMm, points[i].yMm)) return false;
      if (i > 0 && points[i].timeMs <= points[i - 1].timeMs) return false;
    }
    if (loop && (fabsf(points[0].xMm - points[count - 1].xMm) > 0.001f ||
                 fabsf(points[0].yMm - points[count - 1].yMm) > 0.001f)) return false;
    for (size_t i = 0; i < count; ++i) points_[i] = points[i];
    count_ = count;
    loop_ = loop;
    startedMs_ = millis();
    mode_ = Mode::Path;
    return true;
  }

  // 连续圆轨迹；clockwise=true 表示在相机定义的 x-y 坐标图中角度递减。
  bool startCircle(float cx, float cy, float radiusMm, uint32_t periodMs,
                   bool clockwise = false, float startAngleRad = 0.0f) {
    if (!isfinite(cx) || !isfinite(cy) || !isfinite(radiusMm) || !isfinite(startAngleRad) ||
        radiusMm <= 0.0f || periodMs == 0 ||
        fabsf(cx) + radiusMm > boundX_ || fabsf(cy) + radiusMm > boundY_) return false;
    circleX_ = cx;
    circleY_ = cy;
    radius_ = radiusMm;
    periodMs_ = periodMs;
    clockwise_ = clockwise;
    startAngle_ = startAngleRad;
    startedMs_ = millis();
    mode_ = Mode::Circle;
    return true;
  }

  TrajectorySample sample(uint32_t nowMs = millis()) const {
    if (mode_ == Mode::Hold) {
      TrajectorySample result;
      result.xMm = holdX_;
      result.yMm = holdY_;
      return result;
    }
    const uint32_t elapsedMs = nowMs - startedMs_;
    if (mode_ == Mode::Circle) {
      const float direction = clockwise_ ? -1.0f : 1.0f;
      const float omega = direction * 2.0f * PI * 1000.0f / periodMs_;
      const float angle = startAngle_ + omega * (elapsedMs / 1000.0f);
      TrajectorySample result;
      result.xMm = circleX_ + radius_ * cosf(angle);
      result.yMm = circleY_ + radius_ * sinf(angle);
      result.vxMmS = -radius_ * omega * sinf(angle);
      result.vyMmS = radius_ * omega * cosf(angle);
      result.axMmS2 = -radius_ * omega * omega * cosf(angle);
      result.ayMmS2 = -radius_ * omega * omega * sinf(angle);
      return result;
    }

    const uint32_t totalMs = points_[count_ - 1].timeMs;
    if (!loop_ && elapsedMs >= totalMs) {
      TrajectorySample result;
      result.xMm = points_[count_ - 1].xMm;
      result.yMm = points_[count_ - 1].yMm;
      result.finished = true;
      return result;
    }
    const uint32_t pathTimeMs = loop_ ? elapsedMs % totalMs : elapsedMs;
    size_t segment = 0;
    while (segment + 2 < count_ && pathTimeMs >= points_[segment + 1].timeMs) ++segment;
    const TrajectoryPoint& a = points_[segment];
    const TrajectoryPoint& b = points_[segment + 1];
    const float durationS = (b.timeMs - a.timeMs) / 1000.0f;
    const float t = static_cast<float>(pathTimeMs - a.timeMs) /
                    static_cast<float>(b.timeMs - a.timeMs);
    const float t2 = t * t;
    const float t3 = t2 * t;
    const float t4 = t3 * t;
    const float t5 = t4 * t;
    const float s = 10.0f * t3 - 15.0f * t4 + 6.0f * t5;
    const float ds = (30.0f * t2 - 60.0f * t3 + 30.0f * t4) / durationS;
    const float dds = (60.0f * t - 180.0f * t2 + 120.0f * t3) / (durationS * durationS);
    TrajectorySample result;
    result.xMm = a.xMm + (b.xMm - a.xMm) * s;
    result.yMm = a.yMm + (b.yMm - a.yMm) * s;
    result.vxMmS = (b.xMm - a.xMm) * ds;
    result.vyMmS = (b.yMm - a.yMm) * ds;
    result.axMmS2 = (b.xMm - a.xMm) * dds;
    result.ayMmS2 = (b.yMm - a.yMm) * dds;
    return result;
  }

 private:
  enum class Mode { Hold, Path, Circle };
  bool inside(float x, float y) const {
    return isfinite(x) && isfinite(y) && fabsf(x) <= boundX_ && fabsf(y) <= boundY_;
  }

  Mode mode_ = Mode::Hold;
  float boundX_ = 90.0f;
  float boundY_ = 90.0f;
  float holdX_ = 0.0f;
  float holdY_ = 0.0f;
  TrajectoryPoint points_[kMaxPoints] = {};
  size_t count_ = 0;
  bool loop_ = false;
  uint32_t startedMs_ = 0;
  float circleX_ = 0.0f;
  float circleY_ = 0.0f;
  float radius_ = 0.0f;
  uint32_t periodMs_ = 1;
  bool clockwise_ = false;
  float startAngle_ = 0.0f;
};
