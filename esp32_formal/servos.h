#pragma once

#include <Arduino.h>
#include <ESP32Servo.h>

class Servos {
 public:
  void begin(int pinX = 12, int pinY = 13) {
    // 与实机验证过的示例保持一致。
    ESP32PWM::allocateTimer(0);
    servoX_.setPeriodHertz(50);
    servoY_.setPeriodHertz(50);
    servoX_.attach(pinX, 500, 2500);
    servoY_.attach(pinY, 500, 2500);
    writeMicroseconds(1540, 1540);  // 93.6 度的中心位置
  }

  void writeMicroseconds(int pulseX, int pulseY) {
    servoX_.writeMicroseconds(constrain(pulseX, 500, 2500));
    servoY_.writeMicroseconds(constrain(pulseY, 500, 2500));
  }

 private:
  Servo servoX_;
  Servo servoY_;
};
