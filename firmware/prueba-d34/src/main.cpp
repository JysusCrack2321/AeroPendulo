#include <Arduino.h>

constexpr uint8_t AnalogPin = 34;   // GPIO34: AS5600 OUT
constexpr uint8_t pwmPin = 25;      // motor, siempre apagado

void setup() {
  Serial.begin(115200);
  ledcAttach(pwmPin, 20000, 8);
  ledcWrite(pwmPin, 0);
  pinMode(AnalogPin, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(AnalogPin, ADC_11db);
}

void loop() {
  long suma = 0;
  for (int i = 0; i < 16; i++) suma += analogRead(AnalogPin);
  const float cuentas = suma / 16.0f;
  Serial.printf("adc=%6.1f  mV=%4u  grados=%6.1f\n", cuentas, analogReadMilliVolts(AnalogPin), cuentas * 360.0f / 4095.0f);
  delay(100);
}
