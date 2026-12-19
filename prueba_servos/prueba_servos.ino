// prueba_servos.ino - solo servos, sin motores ni joysticks
// Base D3, pinza D11. Monitor serie a 9600.
// Cada 2 s los dos servos van a 0 y luego a 90 grados.
// Si NO se mueven con esto, el problema es de cables o alimentacion, no del codigo.
#include <Servo.h>
Servo base, pinza;

void setup() {
  Serial.begin(9600);
  base.attach(3);
  pinza.attach(11);
  Serial.println("Prueba de servos: base D3, pinza D11");
}

void loop() {
  Serial.println("-> 0 grados");
  base.write(0);  pinza.write(0);
  delay(2000);
  Serial.println("-> 90 grados");
  base.write(90); pinza.write(90);
  delay(2000);
}
