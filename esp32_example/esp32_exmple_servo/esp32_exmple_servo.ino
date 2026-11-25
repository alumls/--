#include <ESP32Servo.h>
#include <math.h>

Servo servo_x;  // create servo object to control a servo
Servo servo_y;

const int PIN_SERVO_X = 12; //length:57
const int PIN_SERVO_Y = 13; //length:55


void setup() {
	// Allow allocation of all timers
	ESP32PWM::allocateTimer(0);
	// ESP32PWM::allocateTimer(1);
	// ESP32PWM::allocateTimer(2);
	// ESP32PWM::allocateTimer(3);
	servo_x.setPeriodHertz(50);    // standard 50 hz servo
	servo_x.attach(PIN_SERVO_X, 500, 2500); // attaches the servo on pin 18 to the servo object
	servo_y.setPeriodHertz(50);    // standard 50 hz servo
	servo_y.attach(PIN_SERVO_Y, 500, 2500); // attaches the servo on pin 18 to the servo object
	//servo:500~2500, for an accurate 0 to 180 sweep
	//actually used: 93.6±45 sweep
  Serial.begin(115200);
	while(!Serial);
  servo_x.write(93.6);
	servo_y.write(93.6);
}

const float center = 93.6;
const float amplitude = 45.0f;

float t = 0;
float angle = PI * t / 10.0f;

float pos_x = 93.6;    // variable to store the servo position
float pos_y = 93.6;

void loop() {
  t += 20;
  angle = PI * t / 400.0f;
  float pos_x = center + amplitude * cosf(angle);
  float pos_y = center + amplitude * sinf(angle);

  int pulse1 = (int)lroundf(500.0f + pos_x * 2000.0f / 180.0f);
  int pulse2 = (int)lroundf(500.0f + pos_y * 2000.0f / 180.0f);

  // servo_x.write((int)lroundf(constrain(pos_x, 0.0f, 180.0f)));
  // servo_y.write((int)lroundf(constrain(pos_y, 0.0f, 180.0f)));

	servo_x.writeMicroseconds(pulse1);
  servo_y.writeMicroseconds(pulse2);

  Serial.print("pulse1:");
	Serial.println(pulse1);
	Serial.print("pulse2:");
	Serial.println(pulse2);

	delay(20);
}

