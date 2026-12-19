// buscar_pinza.ino - find the gripper OPEN and CLOSED angles, without taking anything apart.
// Gripper servo on D11. Open the Serial Monitor at 9600 with "Newline".
// Type an angle (0..180) and press Enter: the gripper goes there.
// Write down the angle where it is CLOSED (not squeezing hard) and where it is OPEN.
#include <Servo.h>
Servo pinza;
int angulo = 45;

void setup() {
  Serial.begin(9600);
  pinza.attach(11);
  pinza.write(angulo);
  Serial.println("Type an angle 0..180 and press Enter. Now at 45.");
}

void loop() {
  if (Serial.available()) {
    int a = Serial.parseInt();
    while (Serial.available()) Serial.read();
    angulo = constrain(a, 0, 180);
    pinza.write(angulo);
    Serial.print("gripper -> "); Serial.println(angulo);
  }
}
