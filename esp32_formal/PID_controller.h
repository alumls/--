#pragma once

#include <Arduino.h>
#include <math.h>

#include "camera.h"
#include "trajectory.h"

struct ServoPulseCommand {
  int xUs = 1540;
  int yUs = 1540;
  bool feedbackValid = false;
};

// 输出单位是“相对调平位置的脉宽微秒数”，不是角度。
class PID {
 public:
  bool setGains(float kp, float ki, float kd) {
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
        kp < 0.0f || ki < 0.0f || kd < 0.0f) return false;
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    return true;
  }

  void setOutputLimits(float minimum, float maximum) {
    if (isfinite(minimum) && isfinite(maximum) && minimum < maximum) {
      minimum_ = minimum;
      maximum_ = maximum;
      reset();
    }
  }

  void reset() { integral_ = 0.0f; }

  // velocityError = 目标速度 - 实际速度，避免对 noisy 坐标做数值微分。
  // integrateError = false 时冻结积分：本拍不累加，但保留已经积累的值。
  float update(float positionError, float velocityError, float dtSeconds,
               bool integrateError = true) {
    if (!isfinite(positionError) || !isfinite(velocityError) ||
        !isfinite(dtSeconds) || dtSeconds <= 0.0f || dtSeconds > 0.2f) {
      reset();
      return 0.0f;
    }
    const float proposedIntegral = integral_ + positionError * dtSeconds;
    const float proposed = kp_ * positionError + ki_ * proposedIntegral + kd_ * velocityError;
    if (integrateError && ki_ > 0.0f &&
        ((proposed >= minimum_ && proposed <= maximum_) ||
         (proposed > maximum_ && positionError < 0.0f) ||
         (proposed < minimum_ && positionError > 0.0f))) {
      integral_ = proposedIntegral;
    }
    const float output = kp_ * positionError + ki_ * integral_ + kd_ * velocityError;
    return constrain(output, minimum_, maximum_);
  }

 private:
  float kp_ = 0.0f;       // us/mm
  float ki_ = 0.0f;       // us/(mm*s)
  float kd_ = 0.0f;       // us/(mm/s)
  float integral_ = 0.0f; // mm*s
  float minimum_ = -100.0f;
  float maximum_ = 100.0f;
};

class BallPIDController {
 public:
  BallPIDController() { refreshLimits(); }

  bool setLevelPulseUs(int xUs, int yUs) {
    if (!rangeFits(xUs, radiusUs_) || !rangeFits(yUs, radiusUs_)) return false;
    levelX_ = xUs;
    levelY_ = yUs;
    refreshLimits();
    return true;
  }

  // 两轴运动范围分别为调平脉宽 ± radiusUs，且必须在舵机的 500~2500 us 内。
  bool setPulseRangeUs(int radiusUs) {
    if (!rangeFits(levelX_, radiusUs) || !rangeFits(levelY_, radiusUs)) return false;
    radiusUs_ = radiusUs;
    refreshLimits();
    return true;
  }

  // 当新调平位置与新半径无法分步设置时，一次设置全部三个值。
  bool setCalibrationUs(int levelX, int levelY, int radiusUs) {
    if (!rangeFits(levelX, radiusUs) || !rangeFits(levelY, radiusUs)) return false;
    levelX_ = levelX; levelY_ = levelY;
    radiusUs_ = radiusUs;
    refreshLimits();
    return true;
  }

  // 根据实机方向设置；+1/-1 只改变舵机方向，不改变相机坐标定义。
  bool setDirections(int xSign, int ySign) {
    if ((xSign != 1 && xSign != -1) || (ySign != 1 && ySign != -1)) return false;
    directionX_ = xSign;
    directionY_ = ySign;
    refreshLimits();
    return true;
  }

  PID& xPid() { return xPid_; }
  PID& yPid() { return yPid_; }
  void reset() { xPid_.reset(); yPid_.reset(); }

  // 积分死区：位置误差半径 <= positionRadiusMm 且速度误差半径 <= velocityRadiusMmS 时，
  // 冻结积分（不再累加，保留原值）。避免球停在目标附近时积分持续爬升造成慢漂移。
  // 传 0 表示只在误差严格为 0 时冻结（相当于关闭）。
  void setIntegralDeadband(float positionRadiusMm, float velocityRadiusMmS) {
    if (!isfinite(positionRadiusMm) || !isfinite(velocityRadiusMmS) ||
        positionRadiusMm < 0.0f || velocityRadiusMmS < 0.0f) return;
    integralBandPosMm_ = positionRadiusMm;
    integralBandVelMmS_ = velocityRadiusMmS;
  }

  ServoPulseCommand levelCommand() const { return {levelX_, levelY_, false}; }

  // 输入为相机坐标、速度及轨迹目标；输出脉宽交给 Servos::writeMicroseconds()。
  // 相机不可用时回到调平脉宽并清除积分。dtSeconds 是本次与上次控制更新的间隔。
  ServoPulseCommand update(const CameraFrame& ball, const TrajectorySample& reference,
                           float dtSeconds) {
    if (!ball.valid || !reference.valid ||
        !isfinite(ball.xMm) || !isfinite(ball.yMm) ||
        !isfinite(ball.vxMmS) || !isfinite(ball.vyMmS) ||
        !isfinite(reference.xMm) || !isfinite(reference.yMm) ||
        !isfinite(reference.vxMmS) || !isfinite(reference.vyMmS) ||
        !isfinite(dtSeconds) ||
        dtSeconds <= 0.0f || dtSeconds > 0.2f) {
      reset();
      return levelCommand();
    }
    const float errorX = reference.xMm - ball.xMm;
    const float errorY = reference.yMm - ball.yMm;
    const float velocityErrorX = reference.vxMmS - ball.vxMmS;
    const float velocityErrorY = reference.vyMmS - ball.vyMmS;
    // 位置和速度同时进入死区才冻结积分，P/D 仍正常输出。
    const bool integrate = !(hypotf(errorX, errorY) <= integralBandPosMm_ &&
                             hypotf(velocityErrorX, velocityErrorY) <= integralBandVelMmS_);
    const float ux = xPid_.update(errorX, velocityErrorX, dtSeconds, integrate);
    const float uy = yPid_.update(errorY, velocityErrorY, dtSeconds, integrate);
    const int pulseX = constrain(static_cast<int>(lroundf(levelX_ + directionX_ * ux)),
                                 levelX_ - radiusUs_, levelX_ + radiusUs_);
    const int pulseY = constrain(static_cast<int>(lroundf(levelY_ + directionY_ * uy)),
                                 levelY_ - radiusUs_, levelY_ + radiusUs_);
    return {pulseX, pulseY, true};
  }

 private:
  static bool rangeFits(int levelUs, int radiusUs) {
    return radiusUs > 0 && radiusUs <= 1000 &&
           levelUs >= 500 + radiusUs && levelUs <= 2500 - radiusUs;
  }

  void refreshLimits() {
    xPid_.setOutputLimits(-radiusUs_, radiusUs_);
    yPid_.setOutputLimits(-radiusUs_, radiusUs_);
  }

  PID xPid_;
  PID yPid_;
  int levelX_ = 1540;
  int levelY_ = 1540;
  int radiusUs_ = 100;
  int directionX_ = 1;
  int directionY_ = 1;
  float integralBandPosMm_ = 0.0f;
  float integralBandVelMmS_ = 0.0f;
};
