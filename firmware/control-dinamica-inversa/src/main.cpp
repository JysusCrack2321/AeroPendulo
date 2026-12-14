#include <Arduino.h>
#include <Wire.h>

#include "mrac_ind.h"

constexpr uint8_t pwmPin = 25;
constexpr float TS = 0.01f;
constexpr uint32_t TS_US = 10000;
constexpr float GRADOS_POR_CUENTA = 360.0f / 4096.0f;
constexpr int SENTIDO = -1;     // DIR del AS5600 a VCC
constexpr float THETA_COLGADO = 0.0f;
constexpr float THETA_CORTE = 190.0f;
constexpr float U_MAX = 255.0f;

constexpr uint8_t SCL_PIN = 22;
constexpr uint8_t SDA_PIN = 21;
constexpr uint8_t MPU = 0x68;
constexpr uint8_t AS5600 = 0x36;
constexpr float LSB_G = 16384.0f;
constexpr float LSB_GRADOS_S = 16.4f;
constexpr int EJE_ABAJO = 1;
constexpr int EJE_AVANCE = 0;
constexpr float SIGNO_ABAJO = -1.0f;
constexpr float SIGNO_AVANCE = -1.0f;
constexpr int EJE_GIRO = 2;
constexpr float SIGNO_GIRO = 1.0f;
constexpr float ALFA_IMU = 0.98f;
constexpr bool FILTRO_IMU = false;

// Parametros de dinamica inversa + adaptativo por Lyapunov (estilo Tarea 3)
constexpr float R_SOBRE_I = MI_TH1 * DEG_TO_RAD;   // R/I [rad/s^2/N]
constexpr float B_SOBRE_I = MI_A;                  // b/I [1/s]
constexpr float W2_NOM = MI_W2;                    // mgd/I nominal [rad/s^2]
constexpr float W2_MIN = 40.0f, W2_MAX = 200.0f;
constexpr float KP_PD = 25.0f;                     // wn = 5 rad/s, zeta = 1
constexpr float KD_PD = 10.0f;
constexpr float P12 = 1.0f / (2.0f * KP_PD);
constexpr float P22 = (1.0f + 2.0f * P12) / (2.0f * KD_PD);

enum Ctrl { DIN_FIJA, DIN_ADAPT };
const char *NOMBRE[] = {"dinfija", "dinadapt"};
Ctrl ctrl = DIN_ADAPT;

struct Paso {
  float ref;
  uint32_t ms;
};
const Paso SECUENCIA[] = {
  { 45.0f, 10000}, { 90.0f, 10000}, {120.0f, 10000}, {135.0f, 10000},
  {120.0f, 10000}, { 90.0f, 10000}, { 45.0f, 10000},
};
constexpr int N_PASOS = sizeof(SECUENCIA) / sizeof(SECUENCIA[0]);

enum Modo { REPOSO, SECUENCIA_ESC, FIJA };
Modo modo = REPOSO;

int offset = 0;
int ultimoRaw = 0;
float cuentaCont = 0.0f;
float ref = THETA_COLGADO;
float wRef = 0.0f;
float aRef = 0.0f;
float trajIni = THETA_COLGADO;
float trajFin = THETA_COLGADO;
float tTraj = 0.0f;
float tfTray = 2.0f;

float w2Hat = W2_NOM;
float gammaAdapt = 5000.0f;

bool imuOk = false;
float sesgoGiro = 0.0f;
float thetaAccCero = 0.0f;
float thetaImu = NAN;
float omegaImu = NAN;
uint32_t tImu = 0;
int paso = 0;
uint32_t tPaso = 0;
uint32_t tInicio = 0;
uint32_t tSiguiente = 0;
uint32_t tReposo = 0;
char linea[48];
int nLinea = 0;

int deltaEnvuelto(int raw, int base) {
  int d = raw - base;
  if (d > 2047) d -= 4096;
  if (d < -2048) d += 4096;
  return d;
}

int leerRaw() {
  Wire.beginTransmission(AS5600);
  Wire.write(0x0C);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom(AS5600, (uint8_t)2) == 2) {
    const uint8_t alto = Wire.read();
    const uint8_t bajo = Wire.read();
    ultimoRaw = ((alto & 0x0F) << 8) | bajo;
  }
  return ultimoRaw;
}

void capturarCero() {
  const int base = leerRaw();
  long suma = 0;
  for (int i = 0; i < 64; i++) {
    suma += deltaEnvuelto(leerRaw(), base);
    delay(1);
  }
  offset = (base + (int)lround(suma / 64.0) + 4096) % 4096;
  cuentaCont = offset;
}

float leerTheta() {
  const long base = lroundf(cuentaCont);
  const int baseMod = (int)(((base % 4096) + 4096) % 4096);
  cuentaCont = base + deltaEnvuelto(leerRaw(), baseMod);
  return THETA_COLGADO + SENTIDO * GRADOS_POR_CUENTA * (cuentaCont - offset);
}

bool escribirRegistro(uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(valor);
  return Wire.endTransmission() == 0;
}

bool leerImuCrudo(float acc[3], float giro[3]) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  int16_t crudo[7];
  for (int i = 0; i < 7; i++) {
    const uint8_t alto = Wire.read();
    const uint8_t bajo = Wire.read();
    crudo[i] = (int16_t)((alto << 8) | bajo);
  }
  for (int i = 0; i < 3; i++) {
    acc[i] = crudo[i] / LSB_G;
    giro[i] = crudo[4 + i] / LSB_GRADOS_S;
  }
  return true;
}

float anguloAcc(const float acc[3]) {
  return atan2f(SIGNO_AVANCE * acc[EJE_AVANCE], SIGNO_ABAJO * acc[EJE_ABAJO]) * RAD_TO_DEG;
}

void calibrarImu() {
  if (!imuOk) return;
  float acc[3], giro[3];
  float sumaGiro = 0.0f, sumaSen = 0.0f, sumaCos = 0.0f;
  int n = 0;
  for (int i = 0; i < 200; i++) {
    if (leerImuCrudo(acc, giro)) {
      sumaGiro += giro[EJE_GIRO];
      const float a = anguloAcc(acc) * DEG_TO_RAD;
      sumaSen += sinf(a);
      sumaCos += cosf(a);
      n++;
    }
    delay(2);
  }
  if (n == 0) {
    imuOk = false;
    return;
  }
  sesgoGiro = sumaGiro / n;
  thetaAccCero = atan2f(sumaSen, sumaCos) * RAD_TO_DEG;
  thetaImu = THETA_COLGADO;
  omegaImu = 0.0f;
  tImu = micros();
}

void iniciarImu() {
  imuOk = escribirRegistro(0x6B, 0x00)
       && escribirRegistro(0x1A, 0x03)   // DLPF 44 Hz
       && escribirRegistro(0x1B, 0x18)   // +-2000 grados/s
       && escribirRegistro(0x1C, 0x00);
  delay(100);
  calibrarImu();
}

void actualizarImu(float thetaEnc) {
  if (!imuOk) return;
  float acc[3], giro[3];
  if (!leerImuCrudo(acc, giro)) return;
  const uint32_t ahora = micros();
  const float dt = (ahora - tImu) * 1e-6f;
  tImu = ahora;
  omegaImu = SIGNO_GIRO * (giro[EJE_GIRO] - sesgoGiro);
  float thetaAcc = THETA_COLGADO + anguloAcc(acc) - thetaAccCero;
  const float prediccion = thetaImu + omegaImu * dt;
  thetaAcc += 360.0f * lroundf((prediccion - thetaAcc) / 360.0f);
  thetaImu = FILTRO_IMU ? ALFA_IMU * prediccion + (1.0f - ALFA_IMU) * thetaAcc : thetaAcc;
  thetaImu += 360.0f * lroundf((thetaEnc - thetaImu) / 360.0f);
}

void iniciarTrayectoria(float thIni, float thFin) {
  trajIni = thIni;
  trajFin = thFin;
  tTraj = 0.0f;
  ref = thIni;
  wRef = 0.0f;
  aRef = 0.0f;
}

void actualizarTrayectoria() {
  const float d = trajFin - trajIni;
  if (tTraj >= tfTray || fabsf(d) < 1e-4f) {
    ref = trajFin;
    wRef = 0.0f;
    aRef = 0.0f;
    return;
  }
  const float tau = constrain(tTraj / tfTray, 0.0f, 1.0f);
  const float tau2 = tau * tau;
  const float tau3 = tau2 * tau;
  const float tau4 = tau3 * tau;
  const float tau5 = tau4 * tau;
  ref = trajIni + d * (10.0f * tau3 - 15.0f * tau4 + 6.0f * tau5);
  wRef = (d / tfTray) * (30.0f * tau2 - 60.0f * tau3 + 30.0f * tau4);
  aRef = (d / (tfTray * tfTray)) * (60.0f * tau - 180.0f * tau2 + 120.0f * tau3);
  tTraj += TS;
}

// F^-1: raiz menor de la parabola; por debajo de la zona muerta sigue la pendiente para que el lazo vea u < 0
float duty(float F) {
  const float a = F_CUAD[0], b = F_CUAD[1], c = F_CUAD[2];
  const float uZona = (-b + sqrtf(b * b - 4.0f * a * c)) / (2.0f * a);
  if (F <= 0.0f) return uZona + F / (2.0f * a * uZona + b);
  const float F255 = a * 255.0f * 255.0f + b * 255.0f + c;
  if (F > F255) return 255.0f + (F - F255) / (2.0f * a * 255.0f + b);
  return (-b + sqrtf(b * b - 4.0f * a * (c - F))) / (2.0f * a);
}

void motor(float u) {
  ledcWrite(pwmPin, (uint32_t)lroundf(u));
}

// Dinamica inversa + adaptacion de w2 = mgd/I por Lyapunov (ecuaciones en radianes)
float pasoDinamicaInversa(float yDeg, float wDeg, float &uLibre, float x[4]) {
  const float th = yDeg * DEG_TO_RAD;
  const float thDot = wDeg * DEG_TO_RAD;
  const float e = (yDeg - ref) * DEG_TO_RAD;
  const float eDot = (wDeg - wRef) * DEG_TO_RAD;
  const float aRefRad = aRef * DEG_TO_RAD;

  const float ax = aRefRad - KD_PD * eDot - KP_PD * e;
  const float s = sinf(th);
  const float w2Usado = (ctrl == DIN_ADAPT) ? w2Hat : W2_NOM;
  const float fRef = (ax + B_SOBRE_I * thDot + w2Usado * s) / R_SOBRE_I;
  uLibre = duty(fRef);

  const bool saturado = (uLibre >= U_MAX) || (uLibre <= 0.0f);
  if (ctrl == DIN_ADAPT && !saturado) {
    const float dw2 = -gammaAdapt * s * (P12 * e + P22 * eDot);
    w2Hat = constrain(w2Hat + TS * dw2, W2_MIN, W2_MAX);
  }

  x[0] = wRef;
  x[1] = w2Hat;
  x[2] = e * RAD_TO_DEG;
  x[3] = fRef;
  return uLibre;
}

void imprimirEstado() {
  Serial.printf("#K ctrl=%s tf=%.2f Kp=%.1f Kd=%.1f gamma=%.0f w2=%.2f\n",
                NOMBRE[ctrl], tfTray, KP_PD, KD_PD, gammaAdapt, w2Hat);
}

void arrancar(Modo m, float r0) {
  if (!imuOk) {
    Serial.println("#FIN sin imu: dinamica inversa necesita omega del giroscopio");
    return;
  }
  const float y = leerTheta();
  iniciarTrayectoria(y, r0);
  paso = 0;
  modo = m;
  tInicio = millis();
  tPaso = tInicio;
  tSiguiente = micros();
  imprimirEstado();
  Serial.println("#INICIO");
  Serial.println("t_ms,ref,theta,u,u_libre,ctrl,omega,x1,x2,x3,x4");
}

void detener(const char *motivo) {
  motor(0);
  if (modo != REPOSO) Serial.printf("#FIN %s\n", motivo);
  modo = REPOSO;
}

bool elegirControlador(const char *txt) {
  while (*txt == ' ') txt++;
  for (int i = 0; i < 2; i++) {
    if (strncmp(txt, NOMBRE[i], strlen(NOMBRE[i])) == 0) {
      ctrl = (Ctrl)i;
      Serial.printf("#ctrl %s\n", NOMBRE[ctrl]);
      return true;
    }
  }
  Serial.println("#ctrl desconocido: use C dinfija o C dinadapt");
  return false;
}

void procesarComando(char *c) {
  switch (c[0]) {
    case 'S':
      arrancar(SECUENCIA_ESC, SECUENCIA[0].ref);
      break;
    case 'R':
      arrancar(FIJA, constrain(atof(c + 1), 0.0f, 160.0f));
      break;
    case 'T': {
      const float r = constrain(atof(c + 1), 0.0f, 160.0f);
      if (modo == REPOSO) {
        arrancar(FIJA, r);
      } else {
        modo = FIJA;
        iniciarTrayectoria(ref, r);
      }
      Serial.printf("#ref %.1f (tf=%.2fs)\n", r, tfTray);
      break;
    }
    case 'D': {
      const float d = atof(c + 1);
      if (d >= 0.4f && d <= 10.0f) tfTray = d;
      Serial.printf("#tf %.2f\n", tfTray);
      break;
    }
    case 'C':
      elegirControlador(c + 1);
      break;
    case 'P':
      detener("parada");
      break;
    case 'Z':
      if (modo == REPOSO) {
        capturarCero();
        calibrarImu();
        Serial.println("#cero capturado");
      }
      break;
    case 'G': {
      const float g = atof(c + 1);
      if (g >= 0.0f && g <= 100000.0f) gammaAdapt = g;
      imprimirEstado();
      break;
    }
    case 'A':
      w2Hat = W2_NOM;
      Serial.printf("#w2 reiniciado a %.2f\n", w2Hat);
      break;
    case '?':
      imprimirEstado();
      Serial.printf("#theta=%.2f modo=%d imu=%d\n", leerTheta(), modo, imuOk);
      break;
  }
}

void leerSerial() {
  while (Serial.available()) {
    const char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (nLinea > 0) {
        linea[nLinea] = '\0';
        procesarComando(linea);
        nLinea = 0;
      }
    } else if (nLinea < (int)sizeof(linea) - 1) {
      linea[nLinea++] = ch;
    }
  }
}

void setup() {
  Serial.begin(115200);
  ledcAttach(pwmPin, 20000, 8);
  motor(0);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  delay(500);
  Wire.beginTransmission(AS5600);
  Serial.println(Wire.endTransmission() == 0 ? "#as5600 ok" : "#as5600 no responde en 0x36: revisar SDA 21, SCL 22 y 3V3");
  capturarCero();
  iniciarImu();
  Serial.println(imuOk ? "#imu ok" : "#imu no responde: sin IMU no opera dinamica inversa");
  Serial.println("#listo [din-inversa]: C dinfija|dinadapt, R <grados>, T <grados>, D <tf_s>, S, P, Z, G <gamma>, A (reinicia w2), ?");
}

void loop() {
  leerSerial();

  if (modo == REPOSO) {
    if ((int32_t)(micros() - tSiguiente) >= 0) {
      tSiguiente += TS_US;
      if ((int32_t)(micros() - tSiguiente) > 0) tSiguiente = micros();
      actualizarImu(leerTheta());
    }
    if (millis() - tReposo >= 200) {
      tReposo = millis();
      Serial.printf("#reposo theta=%.2f raw=%d imu=%.2f omega=%.1f ctrl=%s\n", leerTheta(), ultimoRaw, thetaImu, omegaImu, NOMBRE[ctrl]);
    }
    return;
  }

  if ((int32_t)(micros() - tSiguiente) < 0) return;
  tSiguiente += TS_US;

  const uint32_t ahora = millis();
  if (modo == SECUENCIA_ESC && ahora - tPaso >= SECUENCIA[paso].ms) {
    paso++;
    if (paso >= N_PASOS) {
      detener("secuencia");
      return;
    }
    tPaso = ahora;
    iniciarTrayectoria(ref, SECUENCIA[paso].ref);
  }

  actualizarTrayectoria();

  const float y = leerTheta();
  actualizarImu(y);
  if (y > THETA_CORTE || y < -THETA_CORTE) {
    detener("corte");
    return;
  }

  const float w = imuOk ? omegaImu : 0.0f;
  float uLibre = 0.0f;
  float x[4];
  pasoDinamicaInversa(y, w, uLibre, x);
  const float u = constrain(uLibre, 0.0f, U_MAX);
  motor(u);

  Serial.printf("%lu,%.1f,%.2f,%.1f,%.1f,%d,%.1f,%.3f,%.3f,%.3f,%.3f\n", (unsigned long)(ahora - tInicio), ref, y, u, uLibre,
                (int)ctrl, w, x[0], x[1], x[2], x[3]);
}
