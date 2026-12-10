#include <Arduino.h>
#include <Wire.h>

#include "ganancias_mrac.h"

constexpr uint8_t pwmPin = 25;         // GPIO25
constexpr float TS = 0.01f;            // periodo de control [s]
constexpr uint32_t TS_US = 10000;
constexpr float GRADOS_POR_CUENTA = 360.0f / 4096.0f;
constexpr int SENTIDO = 1;             // +1 si subir el brazo a mano hace crecer theta
constexpr float THETA_COLGADO = 0.0f;     // theta medido desde la posicion colgada: 90 horizontal, 180 arriba
constexpr float THETA_CORTE = 190.0f;
constexpr float U_MAX = 255.0f;

constexpr uint8_t SCL_PIN = 22;
constexpr uint8_t SDA_PIN = 21;
constexpr uint8_t MPU = 0x68;
constexpr uint8_t AS5600 = 0x36;      // encoder por I2C (RAW ANGLE, 12 bits)
constexpr float LSB_G = 16384.0f;        // +-2 g
constexpr float LSB_GRADOS_S = 131.0f;   // +-250 grados/s
// ejes del MPU en el plano de giro del brazo: colgando, la gravedad cae sobre EJE_ABAJO
constexpr int EJE_ABAJO = 1;
constexpr int EJE_AVANCE = 0;
constexpr float SIGNO_ABAJO = -1.0f;
constexpr float SIGNO_AVANCE = -1.0f;   // invertido: el angulo del acelerometro salia al reves del AS5600
constexpr int EJE_GIRO = 2;
constexpr float SIGNO_GIRO = 1.0f;       // +1 si subir el brazo a mano da omega positiva
constexpr float ALFA_IMU = 0.98f;        // filtro complementario: peso del giroscopio

// MRAC sobre el LQR (control/diseno_mrac.m). Modelo de referencia = lazo cerrado del LQR nominal en r:
//   [thm - r, wm][k+1] = Am(r) [thm - r, wm][k]
//   u = u0(r) - Kth(r) (theta - r) - Kw(r) omega - kh . phi,   phi = [theta - r, omega, 1]
//   kh += Ts gamma phi s - Ts sigma kh,   s = eps . PB(r),   eps = [theta - thm, omega - wm]
// zona muerta en |s|, sin adaptar con u saturada, |kh| acotado. M0 = LQR fijo (no adapta ni aplica kh), M1 = MRAC.
// theta del AS5600, omega del giroscopio del MPU6050 (sin el, no arranca).
float escalaK = 1.0f;   // multiplica Kth y Kw (comando G); 1 = diseno

struct Paso {
  float ref;          // grados desde la horizontal
  uint32_t ms;
};

const Paso SECUENCIA[] = {
  { 45.0f, 10000},
  { 90.0f, 10000},
  {105.0f, 10000},
  {120.0f, 10000},
  {135.0f, 10000},
  {150.0f, 10000},
  {135.0f, 10000},
  {120.0f, 10000},
  {105.0f, 10000},
  { 90.0f, 10000},
  { 45.0f, 10000},
};
constexpr int N_PASOS = sizeof(SECUENCIA) / sizeof(SECUENCIA[0]);

enum Modo { REPOSO, SECUENCIA_ESC, FIJA };
Modo modo = REPOSO;

int offset = 0;
int ultimoRaw = 0;
float cuentaCont = 0.0f;   // cuenta desenvuelta: sigue contando al pasar de 180 grados
float ref = THETA_COLGADO;
float thm = 0.0f, wm = 0.0f;   // estado del modelo de referencia
float kh[3] = {0.0f, 0.0f, 0.0f};
bool adaptativo = true;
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

// RAW ANGLE del AS5600 (0..4095); si falla la lectura repite la anterior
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

// desenvuelve respecto a la lectura anterior: valido mientras el brazo gire < 180 grados entre lecturas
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

// colgando y quieto: sesgo del giroscopio y cero del angulo por acelerometro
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
  imuOk = escribirRegistro(0x6B, 0x00)   // despierta
       && escribirRegistro(0x1A, 0x03)   // DLPF 44 Hz
       && escribirRegistro(0x1B, 0x00)
       && escribirRegistro(0x1C, 0x00);
  delay(100);
  calibrarImu();
}

// filtro complementario; el acelerometro se desenvuelve alrededor del estimado para seguir pasando 180
void actualizarImu() {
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
  thetaImu = ALFA_IMU * prediccion + (1.0f - ALFA_IMU) * thetaAcc;
}

// interpolacion lineal en una tabla creciente, saturada en los extremos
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

void motor(float u) {
  ledcWrite(pwmPin, (uint32_t)lroundf(u));
}

void imprimirGanancias() {
  Serial.printf("#K %s escala=%.3f Ts=%.3f U_MAX=%.0f | en 90: Kth=%.4f Kw=%.4f u0=%.1f | kh=[%.4f %.5f %.2f]\n",
                adaptativo ? "MRAC" : "LQR fijo", escalaK, TS, U_MAX, escalaK * interpolar(K_TH0, K_TH, N_K, 90.0f),
                escalaK * interpolar(K_TH0, K_W, N_K, 90.0f), u0Ref(90.0f), kh[0], kh[1], kh[2]);
}

void arrancar(Modo m, float r0) {
  if (!imuOk) {
    Serial.println("#FIN sin imu: el MRAC necesita omega del giroscopio");
    return;
  }
  thm = leerTheta();   // el modelo arranca donde esta el brazo
  wm = isnan(omegaImu) ? 0.0f : omegaImu;
  ref = r0;
  paso = 0;
  modo = m;
  tInicio = millis();
  tPaso = tInicio;
  tSiguiente = micros();
  imprimirGanancias();
  Serial.println("#INICIO");
  Serial.println("t_ms,ref,theta,u,u0,k_th,k_w,theta_imu,omega_imu,theta_m,k1,k2,k3");
}

void detener(const char *motivo) {
  motor(0);
  if (modo != REPOSO) {
    Serial.printf("#FIN %s\n", motivo);
  }
  modo = REPOSO;
}

void procesarComando(char *c) {
  switch (c[0]) {
    case 'S':
      arrancar(SECUENCIA_ESC, SECUENCIA[0].ref);
      break;
    case 'R':
      arrancar(FIJA, atof(c + 1));
      break;
    case 'T': {
      // cambia la referencia sin reiniciar el controlador; en reposo arranca con referencia fija
      const float r = constrain(atof(c + 1), 0.0f, 160.0f);
      if (modo == REPOSO) {
        arrancar(FIJA, r);
      } else {
        modo = FIJA;
        ref = r;
      }
      Serial.printf("#ref %.1f\n", ref);
      break;
    }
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
      // escala de las ganancias (solo en reposo), p. ej. "G 0.7" para probar mas suave
      const float g = atof(c + 1);
      if (modo == REPOSO && g > 0.0f && g <= 2.0f) escalaK = g;
      imprimirGanancias();
      break;
    }
    case 'A':
      // reinicia lo aprendido
      kh[0] = kh[1] = kh[2] = 0.0f;
      Serial.println("#adaptacion reiniciada");
      break;
    case 'M':
      // M0 = LQR fijo, M1 = MRAC (solo en reposo)
      if (modo == REPOSO) adaptativo = atoi(c + 1) != 0;
      imprimirGanancias();
      break;
    case '?':
      imprimirGanancias();
      Serial.printf("#theta=%.2f modo=%d\n", leerTheta(), modo);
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
  capturarCero();   // el brazo debe estar colgando quieto al encender
  iniciarImu();
  Serial.println(imuOk ? "#imu ok" : "#imu no responde: revisar SDA 21, SCL 22 y 3V3");
  Serial.println("#listo: S=secuencia de escalones, R <grados>=referencia fija, T <grados>=cambiar referencia en marcha, P=parar, Z=cero, G <escala de K>, A=reiniciar adaptacion, M0/M1=LQR fijo/MRAC, ?");
}

void loop() {
  leerSerial();

  if (modo == REPOSO) {
    if ((int32_t)(micros() - tSiguiente) >= 0) {
      tSiguiente += TS_US;
      if ((int32_t)(micros() - tSiguiente) > 0) tSiguiente = micros();
      actualizarImu();
    }
    if (millis() - tReposo >= 200) {
      tReposo = millis();
      Serial.printf("#reposo theta=%.2f raw=%d imu=%.2f omega=%.1f\n", leerTheta(), ultimoRaw, thetaImu, omegaImu);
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
    ref = SECUENCIA[paso].ref;
  }

  const float y = leerTheta();
  actualizarImu();
  if (y > THETA_CORTE || y < -THETA_CORTE) {
    detener("corte");
    return;
  }

  // LQR nominal + termino adaptativo
  const float e = y - ref;
  const float w = omegaImu;
  const float u0 = u0Ref(ref);
  const float aTh = escalaK * interpolar(K_TH0, K_TH, N_K, ref) * e;
  const float aW = escalaK * interpolar(K_TH0, K_W, N_K, ref) * w;
  const float phi[3] = {e, w, 1.0f};
  const float aAd = adaptativo ? kh[0] * phi[0] + kh[1] * phi[1] + kh[2] * phi[2] : 0.0f;
  const float uLibre = u0 - aTh - aW - aAd;
  const float u = constrain(uLibre, 0.0f, U_MAX);

  motor(u);

  // adaptacion de Lyapunov con el error respecto al modelo de referencia
  if (adaptativo) {
    const float s = interpolar(K_TH0, PB1, N_K, ref) * (y - thm) + interpolar(K_TH0, PB2, N_K, ref) * (w - wm);
    const bool libre = uLibre > 0.0f && uLibre < U_MAX;
    for (int i = 0; i < 3; i++) {
      if (libre && fabsf(s) > ZONA_MUERTA) kh[i] += TS * GAMMA[i] * phi[i] * s;
      kh[i] -= TS * SIGMA * kh[i];
      kh[i] = constrain(kh[i], -K_MAX[i], K_MAX[i]);
    }
  }

  // modelo de referencia: lazo cerrado del LQR nominal en la referencia actual
  const float dm = thm - ref;
  const float a11 = interpolar(K_TH0, AM11, N_K, ref), a12 = interpolar(K_TH0, AM12, N_K, ref);
  const float a21 = interpolar(K_TH0, AM21, N_K, ref), a22 = interpolar(K_TH0, AM22, N_K, ref);
  thm = ref + a11 * dm + a12 * wm;
  wm = a21 * dm + a22 * wm;

  Serial.printf("%lu,%.1f,%.2f,%d,%.1f,%.1f,%.1f,%.2f,%.1f,%.2f,%.4f,%.5f,%.2f\n", (unsigned long)(ahora - tInicio), ref, y,
                (int)lroundf(u), u0, aTh, aW, thetaImu, omegaImu, thm, kh[0], kh[1], kh[2]);
}
