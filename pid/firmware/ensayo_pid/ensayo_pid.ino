// ensayo_pid.ino  (1 Dec 2026)  -  TEST SKETCH for the PID report. Does NOT replace brazo_repo.ino.
//
// Same pins, same pot reading and the SAME control law as brazo_repo.ino:
//     u   = kp*e + ki*I + kd*(de/dt_ms)          e in pot counts, dt in ms
//     pwm = minPWM + |(int)u|, clamped to maxPWM, direction = sign(u)
// plus (optional) an integral term with anti-windup, so P / PD / PI / PID can be
// compared under identical conditions. It runs a FIXED loop period (TS_MS) and
// prints one CSV line per sample, so every step response is logged at 100 Hz.
//
// It is driven by python/registrar_pid.py (close the Arduino Serial Monitor first).
// You can also type the commands by hand in the Serial Monitor (115200, Newline):
//   j 0|1                         select joint: 0 = shoulder, 1 = elbow
//   g kp ki kd minpwm maxpwm tol  set gains (tol in counts, 0 = no dead band)
//   s target dur_ms               closed-loop step: 200 ms logged at rest, then target
//                                 (absolute pot counts), runs dur_ms, then motor off
//   o pwm dur_ms                  OPEN loop: signed PWM for dur_ms (identification)
//   p                             print both pots once
//   x                             stop now
// Output lines:  D,t_ms,ref,pos,u_x10,pwm    E,end    !,message    P,shoulder,elbow
//
// SAFETY: soft limits (the IK range of brazo_repo.ino) stop the motor; a pot that
// reads <=20 or >=1000 (badly connected) stops it too. Keep a hand on the 12 V switch.

// ---------------- pins (as brazo_repo.ino)
const int  SH_POT = A0; const byte SH_PWM = 5;  const byte SH_D1 = 6;  const byte SH_D2 = 7;
const int  EL_POT = A1; const byte EL_PWM = 10; const byte EL_D1 = 12; const byte EL_D2 = 13;

// ---------------- soft limits in counts (IK range of brazo_repo.ino:
// shoulder 20..135 deg -> 354..827, elbow -60..45 deg -> 776..617)
const int SH_LO = 354, SH_HI = 827;
const int EL_LO = 617, EL_HI = 776;
const int POT_MAL_BAJO = 20, POT_MAL_ALTO = 1000;

const unsigned long TS_MS = 10;     // fixed loop period (brazo_repo runs at ~12 ms, variable)
const unsigned long PRE_MS = 200;   // logged rest before the step

int   joint = 0;                    // 0 shoulder, 1 elbow
float kp = 6.0, ki = 0.0, kd = 1.5; int minPWM = 200, maxPWM = 255, tol = 0;
const float IMAX_PWM = 60.0;        // |ki*I| never above 60 PWM (anti-windup clamp)

int   modo = 0;                     // 0 idle, 1 closed-loop step, 2 open loop
int   target = 0, refNow = 0, pwmOpen = 0;
unsigned long t0 = 0, dur = 0, tNext = 0;
float I = 0, eLast = 0;

char rx[64]; int rxLen = 0;

int potPin()  { return joint == 0 ? SH_POT : EL_POT; }
byte pwmPin() { return joint == 0 ? SH_PWM : EL_PWM; }
byte d1Pin()  { return joint == 0 ? SH_D1 : EL_D1; }
byte d2Pin()  { return joint == 0 ? SH_D2 : EL_D2; }
int  lo()     { return joint == 0 ? SH_LO : EL_LO; }
int  hi()     { return joint == 0 ? SH_HI : EL_HI; }

int leerSensorSuavizado(int pin) {          // same 20-sample average as brazo_repo.ino
  long suma = 0;
  for (int i = 0; i < 20; i++) { suma += analogRead(pin); delayMicroseconds(50); }
  return (int)(suma / 20);
}

void motorOff() { analogWrite(SH_PWM, 0); analogWrite(EL_PWM, 0); }

void motor(int signedPwm) {                 // + = pot counts go UP (as brazo_repo.ino)
  if (signedPwm > 0) { digitalWrite(d1Pin(), HIGH); digitalWrite(d2Pin(), LOW); }
  else               { digitalWrite(d1Pin(), LOW);  digitalWrite(d2Pin(), HIGH); }
  analogWrite(pwmPin(), abs(signedPwm));
}

void parar(const char *why) {
  motorOff(); modo = 0;
  if (why) { Serial.print("!,"); Serial.println(why); }
  Serial.println("E,end");
}

void orden(char *l) {
  char c = l[0];
  float v[6]; int n = 0;
  char *p = l + 1;
  while (n < 6) {
    while (*p == ' ' || *p == ',') p++;
    if (!*p) break;
    v[n++] = atof(p);
    while (*p && *p != ' ' && *p != ',') p++;
  }
  if (c == 'x') { parar("stopped by user"); return; }
  if (c == 'p') { Serial.print("P,"); Serial.print(leerSensorSuavizado(SH_POT)); Serial.print(','); Serial.println(leerSensorSuavizado(EL_POT)); return; }
  if (modo != 0) { Serial.println("!,busy (send x first)"); return; }
  if (c == 'j' && n >= 1) { joint = constrain((int)v[0], 0, 1); motorOff(); Serial.print("I,joint "); Serial.println(joint); return; }
  if (c == 'g' && n >= 5) {
    kp = v[0]; ki = v[1]; kd = v[2]; minPWM = constrain((int)v[3], 0, 255); maxPWM = constrain((int)v[4], 0, 255);
    tol = (n >= 6) ? (int)v[5] : 0;
    Serial.print("I,gains "); Serial.print(kp, 3); Serial.print(' '); Serial.print(ki, 3); Serial.print(' ');
    Serial.print(kd, 3); Serial.print(' '); Serial.print(minPWM); Serial.print(' '); Serial.print(maxPWM); Serial.print(' '); Serial.println(tol);
    return;
  }
  if ((c == 's' || c == 'o') && n >= 2) {
    int pos = leerSensorSuavizado(potPin());
    if (pos <= POT_MAL_BAJO || pos >= POT_MAL_ALTO) { Serial.println("!,pot badly connected"); return; }
    dur = constrain((unsigned long)v[1], 100UL, 20000UL);
    if (c == 's') { target = constrain((int)v[0], lo(), hi()); modo = 1; }
    else          { pwmOpen = constrain((int)v[0], -255, 255); modo = 2; }
    refNow = pos; I = 0; eLast = 0;
    t0 = millis(); tNext = t0;
    return;
  }
  Serial.println("!,unknown command");
}

void setup() {
  Serial.begin(115200);
  pinMode(SH_PWM, OUTPUT); pinMode(SH_D1, OUTPUT); pinMode(SH_D2, OUTPUT);
  pinMode(EL_PWM, OUTPUT); pinMode(EL_D1, OUTPUT); pinMode(EL_D2, OUTPUT);
  motorOff();
  Serial.println("I,ensayo_pid ready (j g s o p x)");
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { rx[rxLen] = 0; if (rxLen) orden(rx); rxLen = 0; }
    else if (rxLen < 63) rx[rxLen++] = ch; else rxLen = 0;
  }
  if (modo == 0) return;
  unsigned long now = millis();
  if ((long)(now - tNext) < 0) return;      // fixed period TS_MS
  tNext += TS_MS;
  unsigned long t = now - t0;

  int pos = leerSensorSuavizado(potPin());
  if (pos <= POT_MAL_BAJO || pos >= POT_MAL_ALTO) { parar("pot badly connected"); return; }
  if (t >= PRE_MS + dur) { parar(0); return; }

  float u = 0; int pwm = 0;
  if (t < PRE_MS) {
    pwm = 0; motorOff();                    // logged rest before the step
  } else if (modo == 2) {
    pwm = pwmOpen;
    if ((pwm > 0 && pos >= hi()) || (pwm < 0 && pos <= lo())) { parar("soft limit"); return; }
    motor(pwm);
  } else {
    refNow = target;
    float e = refNow - pos;
    float dtms = (float)TS_MS;
    float der = (e - eLast) / dtms;         // per ms, as brazo_repo.ino
    u = kp * e + kd * der;
    bool sat = (minPWM + abs((int)(u + ki * I))) >= maxPWM;
    if (ki != 0 && !(sat && (e * I > 0))) { // conditional integration (anti-windup)
      I += e * (TS_MS / 1000.0);
      float Imax = IMAX_PWM / fabs(ki);
      I = constrain(I, -Imax, Imax);
    }
    u += ki * I;
    eLast = e;
    if (tol > 0 && abs((int)e) <= tol) { pwm = 0; motorOff(); }
    else {
      pwm = minPWM + abs((int)u);
      if (pwm > maxPWM) pwm = maxPWM;
      if (!(u > 0)) pwm = -pwm;             // u == 0 -> negative direction, exactly like brazo_repo
      if ((pwm > 0 && pos >= hi() + 5) || (pwm < 0 && pos <= lo() - 5)) { parar("soft limit"); return; }
      motor(pwm);
    }
  }
  if (t < PRE_MS) refNow = pos;             // reference = start position during the rest
  Serial.print("D,"); Serial.print(t); Serial.print(','); Serial.print(t < PRE_MS ? pos : refNow);
  Serial.print(','); Serial.print(pos); Serial.print(','); Serial.print((long)(u * 10));
  Serial.print(','); Serial.println(pwm);
}
