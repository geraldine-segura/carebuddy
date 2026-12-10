#include <Arduino.h>

const int PIN_L = 34;
const int PIN_R = 35;

// GPIO32 reservado para medir la batería

const int NUM_MUESTRAS = 100;

void setup() {
  Serial.begin(115200);
  delay(2000);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_L, ADC_11db);
  analogSetPinAttenuation(PIN_R, ADC_11db);

  Serial.println("# CALIBRACION DE FUERZA");
  Serial.println("# Escribe m para realizar una medicion.");
  Serial.println("CAL,mV_L,mV_R");
}

void loop() {
  if (!Serial.available()) {
    return;
  }

  String comando = Serial.readStringUntil('\n');
  comando.trim();

  if (comando == "m") {
    double sumaL = 0;
    double sumaR = 0;

    for (int i = 0; i < NUM_MUESTRAS; i++) {
      sumaL += analogReadMilliVolts(PIN_L);
      sumaR += analogReadMilliVolts(PIN_R);
      delay(10);
    }

    float promedioL = sumaL / NUM_MUESTRAS;
    float promedioR = sumaR / NUM_MUESTRAS;

    Serial.printf(
      "CAL,%.1f,%.1f\n",
      promedioL,
      promedioR
    );
  }
}