#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t SDA_PIN = 21, SCL_PIN = 22, AS5600 = 0x36, PWM_PIN = 25;
constexpr uint32_t TS_US = 10000;   // 100 Hz
constexpr int DUTY_MAX = 102;

uint32_t hz = 400000, tSig = 0;
int duty = 0;
uint32_t errores = 0;
String linea;

bool leer(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(AS5600);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(AS5600, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void bus(uint32_t f) {
  hz = f;
  Wire.end();
  Wire.begin(SDA_PIN, SCL_PIN, hz);
  Serial.printf("#i2c %lu Hz\n", hz);
}

void comando(String c) {
  c.trim();
  if (c == "F1") bus(100000);
  else if (c == "F4") bus(400000);
  else if (c == "P") duty = 0;
  else if (c.startsWith("M")) duty = constrain(c.substring(1).toInt(), 0, DUTY_MAX);
  else return;
  ledcWrite(PWM_PIN, duty);
  Serial.printf("#duty %d\n", duty);
}

void setup() {
  Serial.begin(115200);
  ledcAttach(PWM_PIN, 20000, 8);
  ledcWrite(PWM_PIN, 0);
  delay(300);
  bus(hz);
  Serial.println("t_ms,raw,grados,iman,agc,mag,err,duty");
  tSig = micros();
}

void loop() {
  while (Serial.available()) {
    const char ch = Serial.read();
    if (ch == '\n') { comando(linea); linea = ""; } else linea += ch;
  }
  if ((int32_t)(micros() - tSig) < 0) return;
  tSig += TS_US;

  uint8_t raw[2], st = 0, agc = 0, mag[2] = {0, 0};
  if (!leer(0x0C, raw, 2)) { errores++; return; }
  leer(0x0B, &st, 1);
  leer(0x1A, &agc, 1);
  leer(0x1B, mag, 2);
  const uint16_t r = ((raw[0] & 0x0F) << 8) | raw[1];
  Serial.printf("%lu,%u,%.3f,%u,%u,%u,%lu,%d\n", millis(), r, r * 360.0f / 4096.0f,
                (st >> 3) & 0x7, agc, ((mag[0] & 0x0F) << 8) | mag[1], errores, duty);
}
