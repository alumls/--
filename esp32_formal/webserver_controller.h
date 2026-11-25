#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

#include "web_page.h"

struct JoystickData {
  float x;
  float y;
};

class Controller {
 public:
  Controller() : server_(80) {}

  void setWiFiCredentials(const char* ssid, const char* password) {
    ssid_ = ssid;
    password_ = password;
  }

  void connectWiFi() {
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid_, password_);
    Serial.print("Connecting to Wi-Fi");
    while (WiFi.status() != WL_CONNECTED) {
      delay(500);
      Serial.print('.');
    }
    Serial.println();
    Serial.print("Wi-Fi connected, IP: ");
    Serial.println(WiFi.localIP());
  }

  void startWebServer() {
    server_.on("/", HTTP_GET, [this]() {
      server_.send_P(200, "text/html; charset=utf-8", WEB_PAGE);
    });
    server_.on("/joy", HTTP_GET, [this]() { receiveJoystick(); });
    server_.begin();
    Serial.print("Open http://");
    Serial.print(WiFi.localIP());
    Serial.println('/');
  }

  void handleClient() { server_.handleClient(); }

  JoystickData getJoystick() const {
    // 手机断开或网页关闭时，超过 500 ms 自动回中。
    if (millis() - lastUpdateMs_ > 500) return {0.0f, 0.0f};
    return {x_, y_};
  }

 private:
  void receiveJoystick() {
    if (!server_.hasArg("x") || !server_.hasArg("y")) {
      server_.send(400, "text/plain", "Missing x or y");
      return;
    }

    const float rawX = constrain(server_.arg("x").toFloat(), -100.0f, 100.0f);
    const float rawY = constrain(server_.arg("y").toFloat(), -100.0f, 100.0f);
    int xSteps = int(lroundf(rawX * 5.0f));
    int ySteps = int(lroundf(rawY * 5.0f));
    const float radius = sqrtf(float(xSteps * xSteps + ySteps * ySteps));
    if (radius > 500.0f) {
      xSteps = int(xSteps * 500.0f / radius);
      ySteps = int(ySteps * 500.0f / radius);
    }

    x_ = xSteps / 5.0f;
    y_ = ySteps / 5.0f;
    lastUpdateMs_ = millis();
    server_.send(200, "text/plain", "OK");
  }

  const char* ssid_ = "";
  const char* password_ = "";
  WebServer server_;
  float x_ = 0.0f;
  float y_ = 0.0f;
  uint32_t lastUpdateMs_ = 0;
};
