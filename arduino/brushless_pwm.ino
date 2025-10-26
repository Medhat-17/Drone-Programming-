// brushless_pwm.ino
#include <Servo.h>

Servo escFL, escFR, escBL, escBR;
int throttle = 1000; // microseconds (1000-2000 typical)

void setup() {
  escFL.attach(3); // attach pins (example)
  escFR.attach(5);
  escBL.attach(6);
  escBR.attach(9);
  // Send minimum throttle for ESC arming
  escFL.writeMicroseconds(1000);
  escFR.writeMicroseconds(1000);
  escBL.writeMicroseconds(1000);
  escBR.writeMicroseconds(1000);
  delay(2000); // wait for ESCs to arm
}

void loop() {
  // simple ramp test
  for (int t = 1000; t <= 1600; t += 50) {
    escFL.writeMicroseconds(t);
    escFR.writeMicroseconds(t);
    escBL.writeMicroseconds(t);
    escBR.writeMicroseconds(t);
    delay(500);
  }
  // hold and then stop
  delay(2000);
  escFL.writeMicroseconds(1000);
  escFR.writeMicroseconds(1000);
  escBL.writeMicroseconds(1000);
  escBR.writeMicroseconds(1000);
  while(true) delay(1000);
}
