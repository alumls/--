#include <WiFi.h>

const char* WIFI_SSID = "alumls";
const char* WIFI_PASSWORD = "27u4yr5k7hk4";

void setup() {
  Serial.begin(115200);
  delay(1000);  // 留一点时间给串口监视器连接

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("正在连接 Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println();
  Serial.println("Wi-Fi 连接成功！");
  Serial.print("IP 地址：");
  Serial.println(WiFi.localIP());
}

void loop() {
}