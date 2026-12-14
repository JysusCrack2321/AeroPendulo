#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t SDA_PIN = 21, SCL_PIN = 22;

void setup() {
  Serial.begin(115200);
  pinMode(25, OUTPUT);
  digitalWrite(25, LOW);
}

void loop() {
  Wire.end();
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, INPUT_PULLUP);
  delay(5);
  int sda = digitalRead(SDA_PIN), scl = digitalRead(SCL_PIN);
  pinMode(SDA_PIN, INPUT);
  pinMode(SCL_PIN, INPUT);
  delay(5);
  Serial.printf("#lineas pullup interno: SDA=%d SCL=%d | sin pullup interno: SDA=%d SCL=%d\n",
                sda, scl, digitalRead(SDA_PIN), digitalRead(SCL_PIN));
  // 9 pulsos de reloj para soltar un esclavo que tenga SDA abajo
  pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) { digitalWrite(SCL_PIN, LOW); delayMicroseconds(5); digitalWrite(SCL_PIN, HIGH); delayMicroseconds(5); }
  pinMode(SCL_PIN, INPUT);
  for (uint32_t f : {100000u, 400000u}) {
    Wire.begin(SDA_PIN, SCL_PIN, f);
    Serial.printf("#scan %lu Hz:", f);
    int n = 0;
    for (uint8_t a = 1; a < 127; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; }
    }
    Serial.printf(n ? "\n" : " nada\n");
    Wire.end();
  }
  delay(2000);
}
