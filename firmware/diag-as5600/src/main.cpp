#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t SDA_PIN = 21, SCL_PIN = 22, AS = 0x36, PWM_PIN = 25;
uint32_t hz = 400000, tSig = 0, periodo = 10000;
bool extra = false, separado = false, activo = false;
String linea;

bool leer(uint8_t reg, uint8_t *b, uint8_t n) {
  Wire.beginTransmission(AS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(AS, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}

int leer12(uint8_t reg) {
  uint8_t b[2];
  if (separado) {
    if (!leer(reg, b, 1) || !leer(reg + 1, b + 1, 1)) return -1;
  } else if (!leer(reg, b, 2)) return -1;
  return ((b[0] & 0x0F) << 8) | b[1];
}

void conf() {
  uint8_t b[2], st;
  leer(0x07, b, 2); leer(0x0B, &st, 1);
  const uint16_t c = (b[0] << 8) | b[1];
  Serial.printf("#conf 0x%04X PM=%u HYST=%u OUTS=%u PWMF=%u SF=%u FTH=%u WD=%u status=0x%02X zpos=%d mpos=%d mang=%d hz=%lu\n",
                c, c & 3, (c >> 2) & 3, (c >> 4) & 3, (c >> 6) & 3, (c >> 8) & 3, (c >> 10) & 7, (c >> 13) & 1,
                st, leer12(0x01), leer12(0x03), leer12(0x05), hz);
}

void comando(String c) {
  c.trim();
  if (!c.length()) return;
  const char k = c[0];
  const long v = strtol(c.c_str() + 1, nullptr, 0);
  if (k == 'F') { hz = v * 1000; Wire.end(); Wire.begin(SDA_PIN, SCL_PIN, hz); }
  else if (k == 'X') extra = v;
  else if (k == 'D') separado = v;
  else if (k == 'T') periodo = v;          // us entre muestras
  else if (k == 'W') {                     // escribe CONF (volatil, no quema)
    Wire.beginTransmission(AS); Wire.write(0x07); Wire.write((v >> 8) & 0x3F); Wire.write(v & 0xFF); Wire.endTransmission();
  }
  else if (k == 'G') { activo = v; tSig = micros(); }
  else if (k == 'K') {}
  conf();
}

void setup() {
  Serial.begin(921600);
  ledcAttach(PWM_PIN, 20000, 8);
  ledcWrite(PWM_PIN, 0);
  Wire.begin(SDA_PIN, SCL_PIN, hz);
  delay(200);
  Serial.println("#listo");
}

void loop() {
  while (Serial.available()) {
    const char ch = Serial.read();
    if (ch == '\n') { comando(linea); linea = ""; } else linea += ch;
  }
  if (!activo || (int32_t)(micros() - tSig) < 0) return;
  tSig += periodo;
  const int r1 = leer12(0x0C), r2 = leer12(0x0C), r3 = leer12(0x0C), a = leer12(0x0E);
  if (extra) { uint8_t b[2]; leer(0x0B, b, 1); leer(0x1A, b, 1); leer(0x1B, b, 2); }
  Serial.printf("%lu,%d,%d,%d,%d\n", micros(), r1, r2, r3, a);
}
