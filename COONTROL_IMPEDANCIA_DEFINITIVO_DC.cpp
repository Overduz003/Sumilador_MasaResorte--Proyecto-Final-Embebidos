#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <math.h>

// --- Pines (cableado JGA25-370 + IBT-2 + INA219) ---
const int PIN_SDA   = 21;
const int PIN_SCL   = 22;
const int PIN_RPWM  = 23;
const int PIN_LPWM  = 19;
const int PIN_ENC_A = 2;
const int PIN_ENC_B = 15;

// --- Configuración del motor JGA25-370 (1:34, cuadratura x4) ---
const float PULSOS_POR_VUELTA = 1496.0f;
const float KT_MOTOR          = 0.20f;  // [N·m / A]
const bool  INVERTIR_MOTOR    = true;
const bool  INA_EN_MOTOR      = true;
bool        invertirCorriente = true;   // Se puede invertir en vivo con comando 'I'

// --- 1. Modelo de Impedancia en unidades físicas (SI) ---
// tau_des = K*(thetaRef - theta) - B*vel - M*acc  [N·m]
float thetaRefDeg  = 0.0f;     // Posición de reposo [grados]
float K_VIRTUAL    = 0.06f;    // Rigidez del resorte [N·m / rad]
float B_VIRTUAL    = -0.008f;   // Amortiguamiento [N·m·s / rad] (positivo frena, negativo oscila)
float M_VIRTUAL    = 0.0005f;  // Inercia / masa virtual [kg·m²]

// Compensaciones opcionales (en 0.0f para no interferir con B_VIRTUAL)
float TAU_FRICCION = 0.000f;   // [N·m]
float KE_PWM       = 0.0f;     // [PWM / (rad/s)]

// --- 2. Lazo interno PI: traduce error de torque [N·m] a PWM ---
float Kp_T = 1800.0f;          // [PWM / N·m]
float Ki_T = 6000.0f;          // [PWM / (N·m·s)]

// --- Límites y seguridad ---
const int   MAX_PWM        = 200;
const float TORQUE_MAX_Nm  = 0.25f;  // ~1.25 A máx
const float ANGULO_MAX_DEG = 120.0f; // Paro de seguridad

// --- Filtros EMA y muestreo ---
const float ALPHA_VEL     = 0.18f;
const float ALPHA_ACC     = 0.12f;
const float ALPHA_CUR     = 0.30f;
const unsigned long TS_US = 5000; // 200 Hz (5 ms)

Adafruit_INA219 ina219;
bool inaDisponible = false;

volatile long    pulsosEncoder   = 0;
volatile uint8_t ultimoEstadoEnc = 0;

float thetaAnterior          = 0.0f; // rad
float velFiltrada            = 0.0f; // rad/s
float velAnterior            = 0.0f; // rad/s
float accFiltrada            = 0.0f; // rad/s²
float corrienteFiltrada      = 0.0f; // A
float integralT              = 0.0f; // N·m·s
float tauDesAnterior         = 0.0f; // N·m
unsigned long tiempoAnterior = 0;

// Cuadratura x4
void IRAM_ATTR isrEncoder() {
  uint8_t estado = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  static const int8_t tabla[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
  };
  pulsosEncoder += tabla[(ultimoEstadoEnc << 2) | estado];
  ultimoEstadoEnc = estado;
}

void moverMotor(int pwm) {
  if (INVERTIR_MOTOR) pwm = -pwm;
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);

  if (pwm > 0) {
    ledcWrite(PIN_RPWM, pwm);
    ledcWrite(PIN_LPWM, 0);
  } else if (pwm < 0) {
    ledcWrite(PIN_RPWM, 0);
    ledcWrite(PIN_LPWM, -pwm);
  } else {
    ledcWrite(PIN_RPWM, 0);
    ledcWrite(PIN_LPWM, 0);
  }
}

// Comandos en vivo: K 0.08 | B 0.014 | M 0.0005 | F 0 | E 0 | R 0 | I | Z
void leerComandosSerial() {
  while (Serial.available()) {
    char c = Serial.peek();
    if (c == '\r' || c == '\n' || c == ' ') {
      Serial.read();
    } else {
      break;
    }
  }
  if (!Serial.available()) return;

  char cmd = toupper(Serial.read());

  if (cmd == 'I') {
    invertirCorriente = !invertirCorriente;
    integralT = 0.0f;
  } else if (cmd == 'Z') {
    noInterrupts();
    pulsosEncoder = 0;
    interrupts();
    thetaAnterior = 0.0f;
    velFiltrada   = 0.0f;
    velAnterior   = 0.0f;
    accFiltrada   = 0.0f;
    integralT     = 0.0f;
  } else if (cmd == 'K' || cmd == 'B' || cmd == 'M' || cmd == 'F' || cmd == 'E' || cmd == 'R') {
    float val = Serial.parseFloat();
    if      (cmd == 'K') K_VIRTUAL    = constrain(val, 0.0f, 1.0f);
    else if (cmd == 'B') B_VIRTUAL    = constrain(val, -0.020f, 0.10f);
    else if (cmd == 'M') M_VIRTUAL    = constrain(val, 0.0f, 0.01f);
    else if (cmd == 'F') TAU_FRICCION = constrain(val, 0.0f, 0.08f);
    else if (cmd == 'E') KE_PWM       = constrain(val, 0.0f, 12.0f);
    else if (cmd == 'R') thetaRefDeg  = constrain(val, -90.0f, 90.0f);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(15);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  ledcAttach(PIN_RPWM, 20000, 8);
  ledcAttach(PIN_LPWM, 20000, 8);
  moverMotor(0);

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  ultimoEstadoEnc = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), isrEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), isrEncoder, CHANGE);

  if (ina219.begin()) {
    ina219.setCalibration_32V_2A();
    inaDisponible = true;
  } else {
    Serial.println("ERROR: No se detecto INA219. Motor deshabilitado.");
  }

  tiempoAnterior = micros();
}

void loop() {
  leerComandosSerial();

  unsigned long ahora = micros();
  if (ahora - tiempoAnterior < TS_US) return;
  float dt = (ahora - tiempoAnterior) / 1000000.0f;
  tiempoAnterior = ahora;

  if (!inaDisponible) {
    moverMotor(0);
    return;
  }

  // 1. LEER POSICIÓN, VELOCIDAD Y ACELERACIÓN DEL ENCODER [rad, rad/s, rad/s²]
  noInterrupts();
  long pulsos = pulsosEncoder;
  interrupts();

  float thetaActual = (pulsos * TWO_PI) / PULSOS_POR_VUELTA;
  float anguloDeg   = thetaActual * (180.0f / PI);

  float velCruda = (thetaActual - thetaAnterior) / dt;
  velFiltrada    = (ALPHA_VEL * velCruda) + ((1.0f - ALPHA_VEL) * velFiltrada);
  thetaAnterior  = thetaActual;

  float accCruda = (velFiltrada - velAnterior) / dt;
  accFiltrada    = (ALPHA_ACC * accCruda) + ((1.0f - ALPHA_ACC) * accFiltrada);
  velAnterior    = velFiltrada;

  // Paro de seguridad si se excede el ángulo límite
  if (abs(anguloDeg - thetaRefDeg) > ANGULO_MAX_DEG) {
    integralT = 0.0f;
    moverMotor(0);
    return;
  }

  // 2. CONTROLADOR DE IMPEDANCIA: tau_des = K*(thetaRef - theta) - B*vel - M*acc
  float thetaRefRad = thetaRefDeg * (PI / 180.0f);
  float errorPos    = thetaRefRad - thetaActual;

  float tauFricComp = (TAU_FRICCION > 0.0f) ? (TAU_FRICCION * tanhf(velFiltrada / 0.6f)) : 0.0f;
  float tauDes      = (K_VIRTUAL * errorPos) - (B_VIRTUAL * velFiltrada) - (M_VIRTUAL * accFiltrada) + tauFricComp;
  tauDes = constrain(tauDes, -TORQUE_MAX_Nm, TORQUE_MAX_Nm);

  if ((tauDes * tauDesAnterior) < 0.0f) {
    integralT = 0.0f;
  }
  tauDesAnterior = tauDes;

  // 3. LEER CORRIENTE REAL -> CALCULAR ERROR DE TORQUE
  float corrienteCrudaA = ina219.getCurrent_mA() / 1000.0f;
  corrienteFiltrada     = (ALPHA_CUR * corrienteCrudaA) + ((1.0f - ALPHA_CUR) * corrienteFiltrada);
  float corrienteRealA  = invertirCorriente ? -corrienteFiltrada : corrienteFiltrada;
  float tauReal         = KT_MOTOR * corrienteRealA;

  if (!INA_EN_MOTOR) {
    tauReal = (tauDes >= 0.0f) ? abs(tauReal) : -abs(tauReal);
  }

  float errorT = tauDes - tauReal;

  // 4. PI DE TORQUE -> PWM
  if (Ki_T > 0.0f) {
    float maxInt = (0.6f * MAX_PWM) / Ki_T;
    integralT    = constrain(integralT + (errorT * dt), -maxInt, maxInt);
  } else {
    integralT = 0.0f;
  }

  float pwmFF   = KE_PWM * velFiltrada;
  int salidaPWM = (int)((Kp_T * errorT) + (Ki_T * integralT) + pwmFF);
  salidaPWM     = constrain(salidaPWM, -MAX_PWM, MAX_PWM);

  moverMotor(salidaPWM);

  // 5. TELEMETRÍA PARA SERIAL PLOTTER (cada 25 ms)
  static int contPrint = 0;
  if (++contPrint >= 5) {
    contPrint = 0;
    Serial.print("Ang_deg:");      Serial.print(anguloDeg);
    Serial.print(",TauDes_mNm:");  Serial.print(tauDes * 1000.0f);
    Serial.print(",TauReal_mNm:"); Serial.print(tauReal * 1000.0f);
    Serial.print(",PWM:");         Serial.println(salidaPWM);
  }
}
