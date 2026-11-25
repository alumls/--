constexpr int UART_RX = 18;
constexpr int UART_TX = 17;

void setup() {
  Serial1.begin(115200, SERIAL_8N1, UART_RX, UART_TX);
  Serial.begin(115200);
}

void loop() {
  while (Serial1.available() > 0) {
    Serial.write(Serial1.read());
  }
}