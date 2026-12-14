#include <Arduino.h>
#include <Wire.h>

#include "ganancias_hinf.h"
#include "mrac_ind.h"
namespace lqr {
#include "ganancias_lqr.h"
}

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
constexpr float LSB_GRADOS_S = 16.4f;    // +-2000 grados/s: al caer desde arriba pasa de 1000 grados/s
constexpr int EJE_ABAJO = 1;
constexpr int EJE_AVANCE = 0;
constexpr float SIGNO_ABAJO = -1.0f;
constexpr float SIGNO_AVANCE = -1.0f;
constexpr int EJE_GIRO = 2;
constexpr float SIGNO_GIRO = 1.0f;
constexpr float ALFA_IMU = 0.98f;
constexpr bool FILTRO_IMU = false;     // false: theta IMU = acelerometro directo (complementario en bypass)

// PID de control-pid (beta = 0: la referencia entra solo por el integrador)
constexpr float KP = 1.0f, KI = 1.0f, KD = 0.2f, TF = 0.02f;

enum Ctrl { PID, HINF, MRAC, LQR };
const char *NOMBRE[] = {"pid", "hinf", "mrac", "lqr"};
Ctrl ctrl = MRAC;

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

float uAnt = 0.0f;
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

float pidI = 0.0f, pidD = 0.0f, eAnt = 0.0f, yAnt = 0.0f;
float xi = 0.0f;
float escalaK = 1.0f;
float thm = 0.0f, wm = 0.0f, what = 0.0f;
float rho[4] = {1.0f, 1.0f, 1.0f, 0.0f};
float phi[4] = {0.0f, 0.0f, 0.0f, 0.0f};
bool uSat = false;
const float RHO0[4] = {1.0f, 1.0f, 1.0f, 0.0f};
const float NOM[4] = {MI_TH1, MI_TH2, MI_TH3, MI_TH2};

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
  for (int i = 0; i < 4; i++) {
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

float interpolar(const float *x, const float *y, int n, float xq) {
  if (xq <= x[0]) return y[0];
  if (xq >= x[n - 1]) return y[n - 1];
  int i = 1;
  while (x[i] < xq) i++;
  return y[i - 1] + (y[i] - y[i - 1]) * (xq - x[i - 1]) / (x[i] - x[i - 1]);
}

float u0Ref(float r) {
  const float rr = constrain(r, 0.0f, (float)(N_U0 - 1));
  const int i = min((int)rr, N_U0 - 2);
  return U0[i] + (U0[i + 1] - U0[i]) * (rr - i);
}

float empuje(float u) {
  const float ua = fminf(u, 255.0f);
  const float extra = (2.0f * F_CUAD[0] * 255.0f + F_CUAD[1]) * fmaxf(u - 255.0f, 0.0f);
  return fmaxf(F_CUAD[0] * ua * ua + F_CUAD[1] * ua + F_CUAD[2] + extra, 0.0f);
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

// arranque sin salto: el controlador nuevo continua desde la u que se estaba aplicando
void empalmar(Ctrl c, float y, float w) {
  const float e = y - ref;
  const float ew = (isnan(w) ? 0.0f : w) - wRef;
  if (c == PID) {
    pidI = uAnt + KP * y;
    pidD = 0.0f;
    eAnt = ref - y;
    yAnt = y;
  } else if (c == HINF) {
    const float ki = escalaK * interpolar(K_TH0, K_I, N_K, ref);
    const float kth = escalaK * interpolar(K_TH0, K_TH, N_K, ref);
    const float kw = escalaK * interpolar(K_TH0, K_W, N_K, ref);
    xi = (u0Ref(ref) - kth * e - kw * ew - uAnt) / ki;
  } else if (c == MRAC) {
    thm = y;
    wm = isnan(w) ? 0.0f : w;
    what = wm;
    for (int i = 0; i < 4; i++) phi[i] = 0.0f;
  }
}

float pasoPid(float y, float &uLibre, float x[4]) {
  const float e = ref - y;
  pidD = (2.0f * TF - TS) / (2.0f * TF + TS) * pidD - 2.0f * KD / (2.0f * TF + TS) * (y - yAnt);
  const float iNueva = pidI + KI * TS * 0.5f * (e + eAnt);
  const float p = -KP * y;
  uLibre = p + iNueva + pidD;
  if (!((uLibre > U_MAX && e > 0) || (uLibre < 0 && e < 0))) pidI = iNueva;
  eAnt = e;
  yAnt = y;
  x[0] = p; x[1] = pidI; x[2] = pidD; x[3] = 0.0f;
  return p + pidI + pidD;
}

float pasoLqr(float y, float w, float &uLibre, float x[4]) {
  const float e = y - ref;
  const float ew = w - wRef;
  const float u0 = u0Ref(ref);
  const float kth = escalaK * interpolar(lqr::K_TH0, lqr::K_TH, lqr::N_K, ref);
  const float kw = escalaK * interpolar(lqr::K_TH0, lqr::K_W, lqr::N_K, ref);
  uLibre = u0 - kth * e - kw * ew;
  x[0] = u0; x[1] = -kth * e; x[2] = -kw * ew; x[3] = 0.0f;
  return uLibre;
}

float pasoHinf(float y, float w, float &uLibre, float x[4]) {
  const float e = y - ref;
  const float ew = w - wRef;
  const float u0 = u0Ref(ref);
  const float aI = escalaK * interpolar(K_TH0, K_I, N_K, ref) * xi;
  const float aTh = escalaK * interpolar(K_TH0, K_TH, N_K, ref) * e;
  const float aW = escalaK * interpolar(K_TH0, K_W, N_K, ref) * ew;
  uLibre = u0 - aI - aTh - aW;
  if (!((uLibre >= U_MAX && e < 0.0f) || (uLibre <= 0.0f && e > 0.0f))) xi += TS * e;
  x[0] = u0; x[1] = -aI; x[2] = -aTh; x[3] = -aW;
  return uLibre;
}

// MRAC indirecto sobre el LQR con seguimiento de trayectoria (theta_d, wRef, aRef)
float pasoMrac(float y, float w, float &uLibre, float x[4]) {
  const float e1 = w - what;
  if (fabsf(e1) > MI_ZONA) {
    const float ez = e1 - copysignf(MI_ZONA, e1);
    for (int i = 0; i < 4; i++) {
      if (i == 0 && uSat) continue;
      rho[i] += TS * MI_GAMMA[i] * NOM[i] * phi[i] * ez;
    }
  }
  for (int i = 0; i < 4; i++) {
    rho[i] -= TS * MI_SIGMA * (rho[i] - RHO0[i]);
    rho[i] = constrain(rho[i], MI_RHO_MIN[i], MI_RHO_MAX[i]);
  }
  const float a = F_CUAD[0], b = F_CUAD[1];
  const float cr = cosf(ref * DEG_TO_RAD), sr = sinf(ref * DEG_TO_RAD);
  const float kthN = interpolar(lqr::K_TH0, lqr::K_TH, lqr::N_K, ref);
  const float kwN = interpolar(lqr::K_TH0, lqr::K_W, lqr::N_K, ref);
  const float kn = (2.0f * a * u0Ref(ref) + b) * MI_TH1;
  const float am21 = -MI_W2 * cr - kn * kthN;
  const float am22 = -MI_A - kn * kwN;

  // Prealimentacion con gravedad + friccion + aceleracion deseada (todo en grados/s^2)
  const float fRef = (aRef + rho[2] * MI_A * wRef + MI_TH2 * (rho[1] * sr - rho[3])) / (MI_TH1 * rho[0]);
  const float u0 = duty(fRef);
  const float b2 = rho[0] * (2.0f * a * fminf(u0, 255.0f) + b) * MI_TH1;
  const float kth = (-rho[1] * MI_W2 * cr - am21) / b2;
  const float kw = (-rho[2] * MI_A - am22) / b2;
  uLibre = u0 - kth * (y - ref) - kw * (w - wRef);
  const float u = constrain(uLibre, 0.0f, U_MAX);
  uSat = uLibre >= U_MAX || uLibre <= 0.0f;

  const float em = thm - ref;
  const float dw = am21 * em + am22 * (wm - wRef) + aRef;
  thm += TS * wm;
  wm += TS * dw;

  const float s = sinf(y * DEG_TO_RAD);
  phi[0] = empuje(u); phi[1] = -s; phi[2] = -w; phi[3] = 1.0f;
  float pred = 0.0f;
  for (int i = 0; i < 4; i++) pred += NOM[i] * rho[i] * phi[i];
  what += TS * (MI_LAM * (w - what) + pred);
  x[0] = wRef; x[1] = rho[0]; x[2] = rho[1]; x[3] = rho[3];
  return uLibre;
}

void imprimirEstado() {
  Serial.printf("#K ctrl=%s tf=%.2f U_MAX=%.0f Ts=%.3f | Hinf escala=%.2f | MRAC sigma=%.3f rho=[%.3f %.3f %.3f %.3f]\n",
                NOMBRE[ctrl], tfTray, U_MAX, TS, escalaK, MI_SIGMA, rho[0], rho[1], rho[2], rho[3]);
}

void arrancar(Modo m, float r0) {
  if (!imuOk && ctrl != PID) {
    Serial.println("#FIN sin imu: H-inf y MRAC necesitan omega del giroscopio (use C pid)");
    return;
  }
  const float y = leerTheta();
  iniciarTrayectoria(y, r0);
  uAnt = 0.0f;
  pidI = KP * y;
  pidD = 0.0f;
  eAnt = ref - y;
  yAnt = y;
  xi = 0.0f;
  thm = y;
  wm = 0.0f;
  what = 0.0f;
  for (int i = 0; i < 4; i++) phi[i] = 0.0f;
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
  uAnt = 0.0f;
  if (modo != REPOSO) Serial.printf("#FIN %s\n", motivo);
  modo = REPOSO;
}

bool elegirControlador(const char *txt) {
  while (*txt == ' ') txt++;
  for (int i = 0; i < 4; i++) {
    if (strncmp(txt, NOMBRE[i], strlen(NOMBRE[i])) == 0) {
      const Ctrl nuevo = (Ctrl)i;
      if (nuevo != PID && !imuOk) {
        Serial.println("#sin imu: solo PID disponible");
        return false;
      }
      if (modo != REPOSO) empalmar(nuevo, leerTheta(), omegaImu);
      ctrl = nuevo;
      Serial.printf("#ctrl %s\n", NOMBRE[ctrl]);
      return true;
    }
  }
  Serial.println("#ctrl desconocido: use C pid, C hinf, C mrac o C lqr");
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
      if (g > 0.0f && g <= 2.0f) escalaK = g;
      imprimirEstado();
      break;
    }
    case 'A':
      for (int i = 0; i < 4; i++) rho[i] = RHO0[i];
      Serial.println("#rho reiniciado a los nominales");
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
  Serial.println(imuOk ? "#imu ok" : "#imu no responde: solo PID");
  Serial.println("#listo [trayectoria]: C pid|hinf|mrac|lqr, R <grados>, T <grados>, D <tf_s>, S, P, Z, G <escala>, A, ?");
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
  if (ctrl == PID) {
    pasoPid(y, uLibre, x);
  } else if (ctrl == HINF) {
    pasoHinf(y, w, uLibre, x);
  } else if (ctrl == LQR) {
    pasoLqr(y, w, uLibre, x);
  } else {
    pasoMrac(y, w, uLibre, x);
  }
  const float u = constrain(uLibre, 0.0f, U_MAX);
  motor(u);
  uAnt = u;

  Serial.printf("%lu,%.1f,%.2f,%.1f,%.1f,%d,%.1f,%.3f,%.3f,%.3f,%.3f\n", (unsigned long)(ahora - tInicio), ref, y, u, uLibre,
                (int)ctrl, w, x[0], x[1], x[2], x[3]);
}
