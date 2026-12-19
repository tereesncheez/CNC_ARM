// brazo_repo_pid.ino  (1/12) = brazo_repo.ino (23/11) + INTEGRAL TERM in AUTO + finer tolerance.
// ONLY 4 changes, all marked "PID 1/12". Everything else is identical to brazo_repo.ino.
//   1. ki2 / ki3: integral action, ONLY in AUTO (IK / Play / Go to point), with
//      anti-windup clamp (|ki*I| <= IMAX_PWM) and reset at every new T and on arrival.
//      Why: in the braking zone the PD gives minPWM + kp*1, which may be below the
//      dead zone of the motor (heavy cube, low battery) -> the joint stalls short of
//      the point. The integral raises the PWM until it moves again ("stall breaker").
//   2. Tolerance per joint (TOL_SH, TOL_EL) instead of one TOLERANCIA = 4 counts
//      (4 counts = 1.0 deg at the shoulder but 2.6 deg at the elbow).
//   3. The G command of the GUI now also sets ki (G,joint,kp,ki,kd).
//   4. dt used by the integral is capped at 20 ms (the 60 ms motor pulses do not count).
// Manual modes (joysticks / keyboard) are NOT changed (no integral there).
// To go back: upload brazo_repo.ino again.
//
// brazo_repo.ino  (23/11)
// DOS MODOS, uno bloquea al otro. Solo se cambia desde la GUI:
//   M,0 = JOYSTICKS: mueven los joysticks fisicos. El PC no puede mover nada.
//   M,1 = TECLADO (PC): mueve el teclado del PC. Joysticks y boton D22 IGNORADOS.
//   M,2 = dentro del modo teclado: el PC manda el brazo a un punto (IK / Play).
// Seguridad: si la GUI calla 300 ms -> para y vuelve a JOYSTICKS. Al entrar en
// JOYSTICKS no se mueve nada hasta que sueltas (centras) los joysticks.
// Pot mal conectado (lee ~0 o ~1000+) -> ese motor se para y la GUI da error.
#include <Servo.h>

// ==========================================
// 1. PARAMETROS
// ==========================================
const int SH_MIN = 300, SH_MAX = 800;    // shoulder  
const int EL_MIN = 300, EL_MAX = 800;    // elbow     

#define USAR_LIMITES false  
#define SH_LO (USAR_LIMITES ? SH_MIN : 0)
#define SH_HI (USAR_LIMITES ? SH_MAX : 1023)
#define EL_LO (USAR_LIMITES ? EL_MIN : 0)
#define EL_HI (USAR_LIMITES ? EL_MAX : 1023)

const int SH_RAW_A = 457; const float SH_DEG_A = 45.0;    // brazo a 45 grados
const int SH_RAW_B = 642; const float SH_DEG_B = 90.0;    // brazo vertical

const int EL_RAW_A = 685; const float EL_DEG_A = 0.0;     // antebrazo horizontal
const int EL_RAW_B = 753; const float EL_DEG_B = -45.0;   // antebrazo 45 grados hacia abajo

const int PASO_CONSIGNA = 1;    // cuentas que avanza la consigna en cada vuelta (antes 2)
const int MAX_ADELANTO  = 12;   // la consigna nunca va mas de 12 cuentas por delante del pot
const int BASE_MS_GRADO  = 10;  // ms por grado de la base (mas = mas lenta pero mas a tirones/ruido; antes ~5)
const int PINZA_MS_GRADO = 15;  // (no se usa: la pinza va de golpe, como antes)

const int AUTO_ADELANTO = 12;   // mas pequeno = AUTO mas lento y suave
// 23/11: IK y "Go to point" MAS LENTOS que teclado/joysticks.
// Los motores no arrancan con menos de minPWM, asi que para ir mas despacio
// el motor va A PULSOS: AUTO_ON_MS encendido y AUTO_OFF_MS parado (el sinfin
// lo sujeta). Mas OFF = mas lento. 0 de OFF = velocidad normal.
const int AUTO_ON_MS  = 60;
const int AUTO_OFF_MS = 60;     // con 60/60 va a la mitad de velocidad
const int BASE_MS_GRADO_AUTO = 25;   // base en IK / Go to point (normal: BASE_MS_GRADO = 10)
const int AUTO_FRENA    = 40;   // a menos de 40 cuentas del punto va a la velocidad minima (minPWM)

// MOTOR 2 (Shoulder)   PID 1/12: + ki2 / ki3 (PWM per count*s, only in AUTO)
float kp2 = 6.0; float ki2 = 40.0; float kd2 = 1.5; int minPWM2 = 200; int maxPWM2 = 255;   // el shoulder carga con todo el brazo: con max 190 no se movia
// MOTOR 3 (Elbow)
float kp3 = 3.0; float ki3 = 40.0; float kd3 = 0.9; int minPWM3 = 180; int maxPWM3 = 255;   // con max 180 el elbow no se movia

// ==========================================
// 2. PINES
// ==========================================
const int JOY1_X = A3;   // base
const int JOY1_Y = A4;   // shoulder
const int JOY2_Y = A6;   // elbow
const int JOY_BAJO = 350, JOY_ALTO = 670;   // reposo ~512

#define INVERTIR_POT_HOMBRO false
#define INVERTIR_POT_CODO   false
// MOTOR 2 (shoulder): pot A0, ENA 5. Dir1 = 6, Dir2 = 7 (22/11: con 7,6 
const int m2_Sensor = A0; const byte m2_PWM = 5; const byte m2_Dir1 = 6; const byte m2_Dir2 = 7;
int m2_Theta, m2_Theta_d, m2_Final; bool m2_Mueve = false; int m2_Signo = 0; float m2_last_error = 0; unsigned long m2_t_prev = 0; int m2_pwm = 0;

// MOTOR 3 (elbow): pot A1, ENB 10. Dir1 = 12, Dir2 = 13 (probado 17/11)
const int m3_Sensor = A1; const byte m3_PWM = 10; const byte m3_Dir1 = 12; const byte m3_Dir2 = 13;
int m3_Theta, m3_Theta_d, m3_Final; bool m3_Mueve = false; int m3_Signo = 0; float m3_last_error = 0; unsigned long m3_t_prev = 0; int m3_pwm = 0;

// BASE (servo)
Servo servoBase; const int pinBase = 3;
int baseAngulo = 90; const int BASE_MIN = 20, BASE_MAX = 160;
int baseObjetivo = 90;
unsigned long ultimoMovBase = 0;

// GRIPPER (servo) - como vuestra prueba
Servo miGripper; const int pinServo = 11; const int pinBotonServo = 22;
int anguloCerrado = 0; int anguloAbierto = 90; bool estaAbierto = false;
int pinzaAngulo = 0; int pinzaObjetivo = 0; unsigned long ultimoPasoPinza = 0, ultimoPasoBase = 0;
int ultimoEstadoBotonServo = HIGH; unsigned long ultimoReboteServo = 0;

// ==========================================
// 3. GUI (protocolo del dashboard)
// ==========================================
int modo = 0;                     // 0 joysticks, 1 mandos del PC, 2 AUTO
bool parada = false;              // E
int faults = 0;                   // 1 = se perdio la GUI
unsigned long ultimoPC = 0, ultimoEstado = 0;
bool hayGUI = false;              // true en cuanto llega algo por serie
float pcEje[4] = {0, 0, 0, 0};    // lx, ly, rx, ry (-1..1) en modo 1
int pcBotones = 0, pcBotonesAntes = 0;
bool esperaCentro = true;         // modo joysticks: no moverse hasta que esten centrados
const int POT_MAL_ALTO = 1000, POT_MAL_BAJO = 20;   // pot mal conectado (igual que la GUI)
const int TOLERANCIA = 4;         // cuentas: "ha llegado" (ya no se usa en AUTO, ver TOL_SH/TOL_EL)
const int TOL_SH = 3, TOL_EL = 2; // PID 1/12: tolerancia por articulacion (cuentas): 0.7 deg / 1.3 deg
const float IMAX_PWM = 50.0;      // PID 1/12: la integral nunca suma mas de 50 de PWM
float m2_I = 0, m3_I = 0;         // PID 1/12: integral de cada motor
char rx[64]; int rxLen = 0;

// declaracion (la funcion esta al final)
void controlarMotorEstricto(int pinSensor, bool pulsaIzq, bool pulsaDer,
                    byte pinPWM, byte pinDir1, byte pinDir2,
                    int &Theta_Actual, int &Theta_Target,
                    float &LastError, unsigned long &TimePrev,
                    float k_p, float k_d, int min_pwm, int max_pwm,
                    int LIMITE_MIN, int LIMITE_MAX, bool ordenPC, int &PwmOut,
                    float k_i, float &Integ);

float shGrados(float raw) { return SH_DEG_A + (raw - SH_RAW_A) * (SH_DEG_B - SH_DEG_A) / (SH_RAW_B - SH_RAW_A); }
float elGrados(float raw) { return EL_DEG_A + (raw - EL_RAW_A) * (EL_DEG_B - EL_DEG_A) / (EL_RAW_B - EL_RAW_A); }
int shCuentas(float d) { return (int)(SH_RAW_A + (d - SH_DEG_A) * (SH_RAW_B - SH_RAW_A) / (SH_DEG_B - SH_DEG_A) + 0.5); }
int elCuentas(float d) { return (int)(EL_RAW_A + (d - EL_DEG_A) * (EL_RAW_B - EL_RAW_A) / (EL_DEG_B - EL_DEG_A) + 0.5); }

// ==========================================
// 4. SETUP
// ==========================================
int leerSensorSuavizado(int pin) {
  long suma = 0;
  for (int i = 0; i < 20; i++) { suma += analogRead(pin); delayMicroseconds(50); }
  int v = (int)(suma / 20);
  if ((pin == m2_Sensor && INVERTIR_POT_HOMBRO) || (pin == m3_Sensor && INVERTIR_POT_CODO)) v = 1023 - v;
  return v;
}

// RANGO PARA LA IK (grados): lo que el brazo puede hacer DE VERDAD
const float IK_SH_MIN = 20,  IK_SH_MAX = 135;   // brazo sobre la horizontal (90 = vertical)
const float IK_EL_MIN = -60, IK_EL_MAX = 45;    // antebrazo sobre la horizontal (- = hacia abajo)
const float IK_ANG_MIN = 20, IK_ANG_MAX = 160;  // angulo entre brazo y antebrazo

void enviarLimites() {   // linea C para la GUI
  float a = shGrados(SH_LO), b = shGrados(SH_HI), c = elGrados(EL_LO), d = elGrados(EL_HI);
  float t;
  if (a > b) { t = a; a = b; b = t; }
  if (c > d) { t = c; c = d; d = t; }
  a = max(a, IK_SH_MIN); b = min(b, IK_SH_MAX); c = max(c, IK_EL_MIN); d = min(d, IK_EL_MAX);
  Serial.print("C,");
  Serial.print(BASE_MIN); Serial.print(','); Serial.print(BASE_MAX); Serial.print(',');
  Serial.print(min(a, b), 1); Serial.print(','); Serial.print(max(a, b), 1); Serial.print(',');
  Serial.print(min(c, d), 1); Serial.print(','); Serial.print(max(c, d), 1); Serial.print(',');
  Serial.print(min(anguloAbierto, anguloCerrado)); Serial.print(','); Serial.print(max(anguloAbierto, anguloCerrado));
  Serial.print(",1,1,1,"); Serial.print(IK_ANG_MIN, 1); Serial.print(','); Serial.print(IK_ANG_MAX, 1); Serial.print(',');
  Serial.print(anguloAbierto); Serial.print(','); Serial.println(anguloCerrado);
}

void setup() {
  Serial.begin(115200);
  Serial.println("I,brazo_repo (repo code + joysticks + servos + GUI)");

  miGripper.attach(pinServo); pinMode(pinBotonServo, INPUT_PULLUP); miGripper.write(anguloCerrado);
  servoBase.attach(pinBase); servoBase.write(baseAngulo);

  pinMode(m2_Dir1, OUTPUT); pinMode(m2_Dir2, OUTPUT); pinMode(m2_PWM, OUTPUT);
  pinMode(m3_Dir1, OUTPUT); pinMode(m3_Dir2, OUTPUT); pinMode(m3_PWM, OUTPUT);

  delay(500);
  servoBase.detach();   // suelta la base para que no tiemble
  m2_Theta = leerSensorSuavizado(m2_Sensor); m2_Theta_d = m2_Final = m2_Theta;
  m3_Theta = leerSensorSuavizado(m3_Sensor); m3_Theta_d = m3_Final = m3_Theta;
  enviarLimites();
}

// ==========================================
// 5. ORDENES DE LA GUI
// ==========================================
void cambiarModo(int m) {
  if (m == modo) return;
  modo = m;
  m2_Theta_d = m2_Final = m2_Theta; m3_Theta_d = m3_Final = m3_Theta;   // al cambiar de modo no se mueve nada
  m2_Mueve = m3_Mueve = false;
  baseObjetivo = baseAngulo;
  for (int i = 0; i < 4; i++) pcEje[i] = 0;
  pcBotones = pcBotonesAntes = 0;
  if (modo == 0) esperaCentro = true;    // al volver a joysticks: primero soltarlos
  ultimoPC = millis();
  Serial.print("I,mode "); Serial.println(modo);
}

void ordenGUI(char *linea) {
  char c = linea[0];
  float v[5]; int n = 0;
  char *p = strchr(linea, ',');
  while (p && n < 5) { v[n++] = atof(p + 1); p = strchr(p + 1, ','); }
  ultimoPC = millis();
  hayGUI = true;

  if (c == 'H') return;
  if (c == '?') { enviarLimites(); return; }
  if (c == 'E') { parada = true; Serial.println("I,E-STOP"); return; }
  if (c == 'R') { parada = false; faults = 0; Serial.println("I,reset"); return; }
  if (c == 'M' && n >= 1) {
    int m = constrain((int)v[0], 0, 2);
    if (m == 2 && modo == 0) { Serial.println("!,move to a point only in KEYBOARD mode"); return; }
    cambiarModo(m); return;
  }
  if (c == 'J' && n >= 4 && modo == 1) {
    for (int i = 0; i < 4; i++) pcEje[i] = v[i] / 1000.0;
    pcBotones = (n >= 5) ? (int)v[4] : 0;
    return;
  }
  if (c == 'T' && n >= 4) {
    if (modo != 2) { Serial.println("!,T ignored: not in AUTO"); return; }
    baseObjetivo = constrain((int)(v[0] + 0.5), BASE_MIN, BASE_MAX);
    int sh = shCuentas(v[1]), el = elCuentas(v[2]);
    m2_Final = constrain(sh, SH_LO, SH_HI); m2_last_error = 0; m2_I = 0;
    m3_Final = constrain(el, EL_LO, EL_HI); m3_last_error = 0; m3_I = 0;
    if (sh != m2_Final || el != m3_Final) Serial.println("!,point outside limits: clamped to the limit");
    m2_Signo = (m2_Final > m2_Theta) ? 1 : -1; m2_Mueve = abs(m2_Final - m2_Theta) > TOL_SH;
    m3_Signo = (m3_Final > m3_Theta) ? 1 : -1; m3_Mueve = abs(m3_Final - m3_Theta) > TOL_EL;
    pinzaObjetivo = constrain((int)(v[3] + 0.5), min(anguloAbierto, anguloCerrado), max(anguloAbierto, anguloCerrado));
    estaAbierto = abs(pinzaObjetivo - anguloAbierto) < abs(pinzaObjetivo - anguloCerrado);
    pinzaAngulo = pinzaObjetivo; miGripper.write(pinzaAngulo);
    Serial.println("I,target accepted");
    return;
  }
  if (c == 'G' && n >= 4) {
    if ((int)v[0] == 0) { kp2 = v[1]; ki2 = v[2]; kd2 = v[3]; } else { kp3 = v[1]; ki3 = v[2]; kd3 = v[3]; }   // PID 1/12: + ki
    Serial.println("I,gains changed");
    return;
  }
}

void leerSerie() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { rx[rxLen] = 0; if (rxLen) ordenGUI(rx); rxLen = 0; }
    else if (rxLen < 63) rx[rxLen++] = ch;
    else rxLen = 0;
  }
}

void enviarEstado() {   // linea S para la GUI (20 veces por segundo)
  bool llegado = (modo == 2 && !m2_Mueve && !m3_Mueve && baseAngulo == baseObjetivo);
  int flags = (parada ? 1 : 0) | 2 | 4 | 8 | (llegado ? 16 : 0);
  Serial.print("S,"); Serial.print(millis()); Serial.print(',');
  Serial.print(modo); Serial.print(','); Serial.print(flags); Serial.print(','); Serial.print(faults);
  for (int i = 0; i < 4; i++) { Serial.print(','); Serial.print((int)(pcEje[i] * 1000)); }
  Serial.print(','); Serial.print(baseAngulo); Serial.print(".0,"); Serial.print(pinzaAngulo); Serial.print(".0");
  // shoulder
  Serial.print(','); Serial.print(m2_Theta); Serial.print(','); Serial.print(shGrados(m2_Theta), 1); Serial.print(',');
  if (modo == 2) Serial.print(shGrados(m2_Final), 1); else Serial.print("nan");
  Serial.print(','); Serial.print(m2_pwm);
  // elbow
  Serial.print(','); Serial.print(m3_Theta); Serial.print(','); Serial.print(elGrados(m3_Theta), 1); Serial.print(',');
  if (modo == 2) Serial.print(elGrados(m3_Final), 1); else Serial.print("nan");
  Serial.print(','); Serial.println(m3_pwm);
}

// ==========================================
// 6. LOOP
// ==========================================
void loop() {
  leerSerie();

  // JOYSTICKS fisicos (hacen lo que hacian los botones izq/der del repo)
  int y1 = analogRead(JOY1_Y);
  int y2 = analogRead(JOY2_Y);
  int x1 = analogRead(JOY1_X);
  bool joyMovido = (y1 > JOY_ALTO || y1 < JOY_BAJO || y2 > JOY_ALTO || y2 < JOY_BAJO || x1 > JOY_ALTO || x1 < JOY_BAJO);

  // 23/11: en modo TECLADO los joysticks fisicos se IGNORAN (ya no quitan el control al PC).
  // Seguridad: GUI callada 300 ms -> para y vuelve a joysticks.
  if (modo != 0 && millis() - ultimoPC > 300) { faults |= 1; Serial.println("!,GUI link lost -> joystick mode"); cambiarModo(0); }
  // modo joysticks: hasta que no se sueltan (centran) no hacen nada
  if (modo == 0 && esperaCentro) {
    if (!joyMovido) esperaCentro = false;
    else { y1 = y2 = x1 = 512; }
  }

  // que pide cada articulacion: +1 / -1 / 0
  bool shMas, shMenos, elMas, elMenos; int baseDir;
  if (modo == 1) {
    shMas = pcEje[1] > 0.3; shMenos = pcEje[1] < -0.3;
    elMas = pcEje[3] > 0.3; elMenos = pcEje[3] < -0.3;
    baseDir = pcEje[0] > 0.3 ? 1 : (pcEje[0] < -0.3 ? -1 : 0);
  } else if (modo == 2) {
    shMas = shMenos = elMas = elMenos = false; baseDir = 0;
  } else {
    shMas = y1 > JOY_ALTO; shMenos = y1 < JOY_BAJO;
    elMas = y2 > JOY_ALTO; elMenos = y2 < JOY_BAJO;
    baseDir = x1 > JOY_ALTO ? 1 : (x1 < JOY_BAJO ? -1 : 0);
  }
  if (parada) { shMas = shMenos = elMas = elMenos = false; baseDir = 0; }
  bool auto2 = (modo == 2 && !parada);
  // pulsos de AUTO: true = esta vuelta el motor puede moverse
  bool pulsoOn = (AUTO_OFF_MS <= 0) || (millis() % (AUTO_ON_MS + AUTO_OFF_MS) < (unsigned long)AUTO_ON_MS);

  if (auto2) {
    int e2 = m2_Final - m2_Theta, e3 = m3_Final - m3_Theta;
    if (abs(e2) <= TOL_SH || e2 * m2_Signo < 0) m2_Mueve = false;
    if (abs(e3) <= TOL_EL || e3 * m3_Signo < 0) m3_Mueve = false;
    if (!m2_Mueve) m2_I = 0;   // PID 1/12: llegado -> integral a cero
    if (!m3_Mueve) m3_I = 0;
    int a2 = abs(e2) > AUTO_FRENA ? AUTO_ADELANTO : 1;   // cerca del punto: despacio
    int a3 = abs(e3) > AUTO_FRENA ? AUTO_ADELANTO : 1;
    m2_Theta_d = m2_Theta + constrain(e2, -a2, a2);
    m3_Theta_d = m3_Theta + constrain(e3, -a3, a3);
  } else if (modo != 2 || parada) { m2_Mueve = m3_Mueve = false; }

  controlarMotorEstricto(m2_Sensor, shMas, shMenos,
                 m2_PWM, m2_Dir1, m2_Dir2,
                 m2_Theta, m2_Theta_d, m2_last_error, m2_t_prev,
                 kp2, kd2, minPWM2, maxPWM2, SH_MIN, SH_MAX,
                 auto2 && m2_Mueve && pulsoOn, m2_pwm, ki2, m2_I);

  controlarMotorEstricto(m3_Sensor, elMas, elMenos,
                 m3_PWM, m3_Dir1, m3_Dir2,
                 m3_Theta, m3_Theta_d, m3_last_error, m3_t_prev,
                 kp3, kd3, minPWM3, maxPWM3, EL_MIN, EL_MAX,
                 auto2 && m3_Mueve && pulsoOn, m3_pwm, ki3, m3_I);

  // BASE: 1 grado por vuelta
  if (baseDir != 0) baseObjetivo = constrain(baseAngulo + baseDir, BASE_MIN, BASE_MAX);
  if (baseAngulo != baseObjetivo && !parada && millis() - ultimoPasoBase >= (modo == 2 ? BASE_MS_GRADO_AUTO : BASE_MS_GRADO)) {
    ultimoPasoBase = millis();
    if (!servoBase.attached()) servoBase.attach(pinBase);
    baseAngulo += (baseObjetivo > baseAngulo) ? 1 : -1;
    servoBase.write(baseAngulo);
    ultimoMovBase = millis();
  } else if (servoBase.attached() && millis() - ultimoMovBase > 300) {
    servoBase.detach();   // quieta = suelta, no tiembla
  }

  // GRIPPER: boton fisico o boton de la GUI (bit 0 de J)
  int lecturaServo = digitalRead(pinBotonServo);
  bool toggleGUI = (modo == 1) && (pcBotones & 1) && !(pcBotonesAntes & 1);
  pcBotonesAntes = pcBotones;
  bool botonFisico = (modo == 0) && (lecturaServo == LOW && ultimoEstadoBotonServo == HIGH);   // D22 solo en modo joysticks
  if (botonFisico || toggleGUI) {
    if (millis() - ultimoReboteServo > 200) {
      estaAbierto = !estaAbierto;
      pinzaObjetivo = estaAbierto ? anguloAbierto : anguloCerrado;
      pinzaAngulo = pinzaObjetivo;          // pinza: de golpe, como antes
      miGripper.write(pinzaAngulo);
      ultimoReboteServo = millis();
    }
  }
  ultimoEstadoBotonServo = lecturaServo;
  // la pinza va grado a grado hasta su objetivo (suave)
  if (pinzaAngulo != pinzaObjetivo && millis() - ultimoPasoPinza >= PINZA_MS_GRADO) {
    ultimoPasoPinza = millis();
    pinzaAngulo += (pinzaObjetivo > pinzaAngulo) ? 1 : -1;
    miGripper.write(pinzaAngulo);
  }

  // ESTADO: con la GUI conectada, linea S cada 50 ms (la GUI la necesita).
  // Sin GUI (Monitor serie), una linea legible cada 1 s.
  bool guiConectada = hayGUI && (millis() - ultimoPC < 1000);
  if (guiConectada && millis() - ultimoEstado >= 50) {
    ultimoEstado = millis();
    enviarEstado();
  } else if (!guiConectada && millis() - ultimoEstado >= 1000) {
    ultimoEstado = millis();
    Serial.print("shoulder pot "); Serial.print(m2_Theta);
    Serial.print(" | elbow pot "); Serial.print(m3_Theta);
    Serial.print(" | base "); Serial.print(baseAngulo);
    Serial.print(" | pinza "); Serial.println(pinzaAngulo);
  }

  delay(5);
}

// ==========================================
// 7. MOVEMENT FUNCTION (la del repo + limites por motor + orden de la GUI)
// ==========================================
void controlarMotorEstricto(int pinSensor, bool pulsaIzq, bool pulsaDer,
                    byte pinPWM, byte pinDir1, byte pinDir2,
                    int &Theta_Actual, int &Theta_Target,
                    float &LastError, unsigned long &TimePrev,
                    float k_p, float k_d, int min_pwm, int max_pwm,
                    int LIMITE_MIN, int LIMITE_MAX, bool ordenPC, int &PwmOut,
                    float k_i, float &Integ) {

  Theta_Actual = leerSensorSuavizado(pinSensor);
  if (!USAR_LIMITES) { LIMITE_MIN = 0; LIMITE_MAX = 1023; }

  // SEGURIDAD: pot que lee ~0 o ~1000+ = mal conectado (cable suelto) -> motor parado
  int bit = (pinSensor == m2_Sensor) ? 2 : 4;   // 2 = pot hombro, 4 = pot codo
  if (Theta_Actual >= POT_MAL_ALTO || Theta_Actual <= POT_MAL_BAJO) {
    analogWrite(pinPWM, 0); PwmOut = 0; LastError = 0;
    if (!(faults & bit)) { Serial.println(bit == 2 ? "!,shoulder pot badly connected (reads ~0 or ~1000+): motor stopped"
                                                   : "!,elbow pot badly connected (reads ~0 or ~1000+): motor stopped"); }
    faults |= bit;
    Theta_Target = Theta_Actual;
    return;
  }
  faults &= ~bit;

  // con orden de la GUI (AUTO) el PD sigue funcionando hacia Theta_Target
  bool movimientoActivo = (pulsaIzq || pulsaDer || ordenPC);

  if (movimientoActivo) {

    if (pulsaIzq) {
      if (Theta_Actual >= LIMITE_MAX) { analogWrite(pinPWM, 0); PwmOut = 0; Theta_Target = Theta_Actual; LastError = 0; return; }
      Theta_Target = constrain(max(Theta_Target, Theta_Actual) + PASO_CONSIGNA, Theta_Actual, min(LIMITE_MAX, Theta_Actual + MAX_ADELANTO));
    }
    if (pulsaDer) {
      if (Theta_Actual <= LIMITE_MIN) { analogWrite(pinPWM, 0); PwmOut = 0; Theta_Target = Theta_Actual; LastError = 0; return; }
      Theta_Target = constrain(min(Theta_Target, Theta_Actual) - PASO_CONSIGNA, max(LIMITE_MIN, Theta_Actual - MAX_ADELANTO), Theta_Actual);
    }

    unsigned long t = millis();
    int dt = t - TimePrev;
    if (dt <= 0) dt = 1;

    float error = Theta_Target - Theta_Actual;
    float derivada = (error - LastError) / (float)dt;
    // PID 1/12: integral solo en AUTO (ordenPC), con dt limitado a 20 ms y anti-windup
    if (ordenPC && k_i != 0) {
      Integ += error * min(dt, 20) / 1000.0;
      float lim = IMAX_PWM / fabs(k_i);
      Integ = constrain(Integ, -lim, lim);
    } else if (!ordenPC) {
      Integ = 0;
    }
    float salida = (k_p * error) + (k_i * Integ) + (k_d * derivada);

    int pwmSalida = min_pwm + abs((int)salida);
    if (pwmSalida > max_pwm) pwmSalida = max_pwm;

    if (salida > 0) {
       digitalWrite(pinDir1, HIGH); digitalWrite(pinDir2, LOW);
    } else {
       digitalWrite(pinDir1, LOW); digitalWrite(pinDir2, HIGH);
    }
    analogWrite(pinPWM, pwmSalida);
    PwmOut = (salida > 0) ? pwmSalida : -pwmSalida;   // + = el pot sube

    LastError = error;
    TimePrev = t;

  } else {
    // STOP AND RESET (en AUTO se mantiene la consigna)
    analogWrite(pinPWM, 0);
    PwmOut = 0;
    if (modo != 2) Theta_Target = Theta_Actual;   // como el repo (en AUTO se guarda la consigna)
    LastError = 0;
  }
}
