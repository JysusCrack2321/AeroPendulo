#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t SDA_PIN = 21;
constexpr uint8_t SCL_PIN = 22;
constexpr uint8_t AS5600 = 0x36;
constexpr uint8_t MPU = 0x68;

bool imuOk = false;

bool leerDe(uint8_t dir, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(dir);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(dir, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool escribirMpu(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

void leerMpu() {
  uint8_t d[14];
  if (!imuOk || !leerDe(MPU, 0x3B, d, 14)) {
    Serial.println("  MPU6050: sin respuesta");
    return;
  }
  auto v = [&](int i) { return (int16_t)((d[i] << 8) | d[i + 1]); };
  Serial.printf("  MPU  acc[g] x=%5.2f y=%5.2f z=%5.2f  gyro[deg/s] x=%7.1f y=%7.1f z=%7.1f  T=%4.1f C\n",
                v(0) / 16384.0f, v(2) / 16384.0f, v(4) / 16384.0f,
                v(8) / 131.0f, v(10) / 131.0f, v(12) / 131.0f,
                v(6) / 340.0f + 36.53f);
}

bool leer(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(AS5600);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(AS5600, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(SDA_PIN, SCL_PIN, 100000);

  Serial.println("\nEscaneo I2C:");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf("  dispositivo en 0x%02X\n", a);
  }

  uint8_t who = 0;
  imuOk = leerDe(MPU, 0x75, &who, 1)
       && escribirMpu(0x6B, 0x00)   // despierta
       && escribirMpu(0x1A, 0x03)   // DLPF 44 Hz
       && escribirMpu(0x1B, 0x00)   // gyro +-250 deg/s
       && escribirMpu(0x1C, 0x00);  // acc +-2 g
  Serial.printf("MPU6050: %s (WHO_AM_I=0x%02X)\n", imuOk ? "OK" : "no responde en 0x68", who);

  uint8_t b[2];
  if (!leer(0x07, b, 2)) {
    Serial.println("AS5600 no responde en 0x36");
  } else {
    const uint16_t conf = (b[0] << 8) | b[1];
    const char *outs[] = {"analogica 0-100%", "analogica 10-90%", "PWM", "reservado"};
    Serial.printf("CONF=0x%04X  salida OUT: %s\n", conf, outs[(conf >> 4) & 0x3]);
  }

  if (leer(0x00, b, 1)) Serial.printf("ZMCO (veces quemado)=%u\n", b[0] & 0x3);
}

void loop() {
  uint8_t st, raw[2], agc, mag[2];
  leerMpu();
  if (!leer(0x0B, &st, 1) || !leer(0x0C, raw, 2) || !leer(0x1A, &agc, 1) || !leer(0x1B, mag, 2)) {
    Serial.println("error de lectura I2C");
    delay(500);
    return;
  }
  const uint16_t angulo = ((raw[0] & 0x0F) << 8) | raw[1];
  const uint16_t magnitud = ((mag[0] & 0x0F) << 8) | mag[1];
  Serial.printf("iman:%s%s%s  raw=%4u  grados=%6.1f  AGC=%3u  MAG=%4u\n",
                (st & 0x20) ? "SI" : "NO",
                (st & 0x10) ? " (muy debil)" : "",
                (st & 0x08) ? " (muy fuerte)" : "",
                angulo, angulo * 360.0f / 4096.0f, agc, magnitud);
  delay(10);
}
