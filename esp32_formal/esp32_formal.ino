#include "webserver_controller.h"
#include "servos.h"
#include <math.h>

const char* WIFI_SSID = "alumls";
const char* WIFI_PASSWORD = "27u4yr5k7hk4";

constexpr int PIN_SERVO_X = 12;
constexpr int PIN_SERVO_Y = 13;
constexpr float CENTER_DEG = 93.6f;
constexpr float AMPLITUDE_DEG = 45.0f;

Controller controller;
Servos servos;

int angleToPulse(float degrees) {
  // 实机示例的换算：0 度 = 500 us，180 度 = 2500 us。
  return int(lroundf(500.0f + degrees * 2000.0f / 180.0f));
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  servos.begin(PIN_SERVO_X, PIN_SERVO_Y);
  controller.setWiFiCredentials(WIFI_SSID, WIFI_PASSWORD);
  controller.connectWiFi();
  controller.startWebServer();
}

void loop() {
  controller.handleClient();

  static uint32_t lastServoUpdateMs = 0;
  if (millis() - lastServoUpdateMs >= 20) {
    lastServoUpdateMs = millis();
    const JoystickData joystick = controller.getJoystick();
    const float angleX = CENTER_DEG + AMPLITUDE_DEG * joystick.x / 100.0f;
    const float angleY = CENTER_DEG + AMPLITUDE_DEG * joystick.y / 100.0f;
    servos.writeMicroseconds(angleToPulse(angleX), angleToPulse(angleY));

    Serial.print("angleX: ");Serial.print(angleX);
    Serial.print(" angleY: ");Serial.print(angleY);
    Serial.print(" joystick.x: ");Serial.print(joystick.x);
    Serial.print(" joystick.y: ");Serial.println(joystick.y);
  }

  delay(2);
}
