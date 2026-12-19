// prueba_elbow.ino - motor del elbow SOLO, sin PID, sin limites, sin joysticks
// L298N: ENB D10, IN3 D12, IN4 D13. Pot elbow A0. Monitor serie a 9600.
// Escribe en el monitor:  a = un sentido 300 ms   b = el otro 300 ms
// (cuidado con los topes: son pasos cortos a tope de potencia)
//const int ENA = 10, IN1 = 12, IN2 = 13, POT = A0;
const int ENA = 5, IN1 = 6, IN2 = 7, POT = A1;

void paso(int s) {
  int antes = analogRead(POT);
  digitalWrite(IN1, s > 0 ? HIGH : LOW);
  digitalWrite(IN2, s > 0 ? LOW : HIGH);
  analogWrite(ENA, 255);
  delay(300);
  analogWrite(ENA, 0); digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  delay(100);
  int despues = analogRead(POT);
  Serial.print(s > 0 ? "a" : "b"); Serial.print(": pot "); Serial.print(antes);
  Serial.print(" -> "); Serial.print(despues);
  Serial.println(abs(despues - antes) <= 2 ? "  (NO SE HA MOVIDO)" : "");
}

void setup() {
  Serial.begin(9600);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  analogWrite(ENA, 0);
  Serial.println("Prueba elbow: escribe a o b y pulsa Enter");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'a') paso(1);
    if (c == 'b') paso(-1);
  }
}
