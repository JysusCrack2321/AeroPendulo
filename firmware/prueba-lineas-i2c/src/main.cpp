#include <Arduino.h>

// Prueba electrica de SDA (21) y SCL (22), sin Wire.
// pulldown=1 -> hay pull-up externo (resistencia del modulo, alimentado).
// "baja X -> Y=0" -> X e Y estan en corto.
constexpr int SDA_PIN = 21, SCL_PIN = 22;

int leerCon(int pin, int modo) { pinMode(pin, modo); delay(2); return digitalRead(pin); }

void setup() { Serial.begin(115200); }

void loop() {
  const int sdaPd = leerCon(SDA_PIN, INPUT_PULLDOWN), sclPd = leerCon(SCL_PIN, INPUT_PULLDOWN);
  const int sdaPu = leerCon(SDA_PIN, INPUT_PULLUP), sclPu = leerCon(SCL_PIN, INPUT_PULLUP);
  pinMode(SDA_PIN, OUTPUT); digitalWrite(SDA_PIN, LOW); delay(2);
  const int sclConSdaBajo = leerCon(SCL_PIN, INPUT_PULLUP);
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, OUTPUT); digitalWrite(SCL_PIN, LOW); delay(2);
  const int sdaConSclBajo = leerCon(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, INPUT_PULLUP);
  Serial.printf("pulldown: SDA=%d SCL=%d | pullup: SDA=%d SCL=%d | baja SDA -> SCL=%d | baja SCL -> SDA=%d\n",
                sdaPd, sclPd, sdaPu, sclPu, sclConSdaBajo, sdaConSclBajo);
  delay(500);
}
