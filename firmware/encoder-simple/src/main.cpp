#include <Arduino.h>
#include <Wire.h>

// AS5600 por I2C: SDA 21, SCL 22, direccion 0x36. Imprime el angulo cada 100 ms.
int leer1(uint8_t reg) {
  Wire.beginTransmission(0x36);
  Wire.write(reg);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(0x36, 1) != 1) return -1;
  return Wire.read();
}

// Frecuencia I2C en marcha: escribe F10, F100, F400 o F1000 (kHz) y Enter.
uint32_t khz = 10;
String linea;

int leer2(uint8_t reg) {
  Wire.beginTransmission(0x36);
  Wire.write(reg);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(0x36, 2) != 2) return -1;
  int alto = Wire.read();
  int bajo = Wire.read();
  return (alto << 8) | bajo;
}

void imprimirConf() {
  const int c = leer2(0x07);
  if (c < 0) { Serial.println("# CONF: sin respuesta"); return; }
  const char *sf[] = {"16x", "8x", "4x", "2x"};
  const int fth[] = {0, 6, 7, 9, 18, 21, 24, 10};
  Serial.printf("# CONF 0x%04X  PM=%d HYST=%d LSB OUTS=%d PWMF=%d SF=%s FTH=%d LSB WD=%d  ZMCO=%d ZPOS=%d MPOS=%d MANG=%d\n",
                c, c & 3, (c >> 2) & 3, (c >> 4) & 3, (c >> 6) & 3, sf[(c >> 8) & 3], fth[(c >> 10) & 7], (c >> 13) & 1,
                leer1(0x00) & 3, leer2(0x01) & 0xFFF, leer2(0x03) & 0xFFF, leer2(0x05) & 0xFFF);
}

void revisarComando() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { linea += c; continue; }
    linea.trim();
    if (linea.startsWith("F") || linea.startsWith("f")) {
      uint32_t k = linea.substring(1).toInt();
      if (k >= 10 && k <= 1000) {
        khz = k;
        Wire.setClock(khz * 1000);
      }
      Serial.printf("# I2C a %lu kHz\n", khz);
    }
    if (linea == "K" || linea == "k") imprimirConf();
    linea = "";
  }
}

// Si la ESP se reinicio a mitad de una lectura, un sensor puede quedar sosteniendo SDA:
// 9 pulsos de SCL lo sueltan y un STOP deja el bus libre.
void liberarBus() {
  pinMode(21, INPUT_PULLUP);
  pinMode(22, OUTPUT_OPEN_DRAIN);
  digitalWrite(22, HIGH);
  delayMicroseconds(10);
  for (int i = 0; i < 9 && digitalRead(21) == LOW; i++) {
    digitalWrite(22, LOW);  delayMicroseconds(10);
    digitalWrite(22, HIGH); delayMicroseconds(10);
  }
  pinMode(21, OUTPUT_OPEN_DRAIN);              // STOP: SDA sube con SCL en alto
  digitalWrite(21, LOW);  delayMicroseconds(10);
  digitalWrite(22, HIGH); delayMicroseconds(10);
  digitalWrite(21, HIGH); delayMicroseconds(10);
  pinMode(21, INPUT);
  pinMode(22, INPUT);
}

void setup() {
  Serial.begin(921600);
  liberarBus();
  Wire.begin(21, 22, khz * 1000);
  Serial.printf("# I2C a %lu kHz (cambiar con F<kHz>, K = leer CONF)\n", khz);
  delay(50);
  Wire.beginTransmission(0x68);  // MPU6050: despertar
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();
  imprimirConf();
}

void leerMpu() {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  int ack = Wire.endTransmission();
  int n = Wire.requestFrom(0x68, 14);
  if (ack != 0 || n != 14) {
    Serial.printf("  MPU sin respuesta (ack=%d, bytes=%d)\n", ack, n);
    return;
  }
  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    int alto = Wire.read();
    int bajo = Wire.read();
    v[i] = (int16_t)((alto << 8) | bajo);
  }
  Serial.printf("  MPU acc[g] x=%5.2f y=%5.2f z=%5.2f  gyro[deg/s] x=%6.1f y=%6.1f z=%6.1f\n",
                v[0] / 16384.0, v[1] / 16384.0, v[2] / 16384.0, v[4] / 131.0, v[5] / 131.0, v[6] / 131.0);
}

void loop() {
  revisarComando();
  Wire.beginTransmission(0x36);
  Wire.write(0x0C);                       // RAW ANGLE
  int ack = Wire.endTransmission();
  int n = Wire.requestFrom(0x36, 2);
  if (ack == 0 && n == 2) {
    int alto = Wire.read();
    int bajo = Wire.read();
    int raw = ((alto & 0x0F) << 8) | bajo;
    const int st = leer1(0x0B), agc = leer1(0x1A), magH = leer1(0x1B), magL = leer1(0x1C);
    Serial.printf("raw=%d  grados=%.2f  iman=%s%s%s  AGC=%d  MAG=%d\n", raw, raw * 360.0 / 4096.0,
                  (st & 0x20) ? "detectado" : "NO", (st & 0x10) ? " muy debil" : "", (st & 0x08) ? " muy fuerte" : "",
                  agc, ((magH & 0x0F) << 8) | magL);
  } else {
    Serial.printf("sin respuesta (ack=%d, bytes=%d)\n", ack, n);
  }
  leerMpu();
  delay(10);   // ~100 Hz, como el lazo de control
}
