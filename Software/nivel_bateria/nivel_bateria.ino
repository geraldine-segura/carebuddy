
#include <Arduino.h>

const int PIN_BATERIA = 32;

// Resistencias del divisor
const float R1 = 100000.0;  // 100k entre batería+ y GPIO32
const float R2 = 100000.0;  // 100k entre GPIO32 y GND

const int NUM_MUESTRAS = 100;

// Valores de referencia aproximados
const float voltajes[] = {
  3.00, 3.30, 3.50, 3.60, 3.70,
  3.75, 3.80, 3.85, 3.90, 4.00,
  4.10, 4.20
};

const int porcentajes[] = {
  0, 5, 10, 20, 35,
  45, 55, 65, 75, 85,
  95, 100
};

float leerBateria() {
  double suma = 0;

  for (int i = 0; i < NUM_MUESTRAS; i++) {
    suma += analogReadMilliVolts(PIN_BATERIA);
    delay(5);
  }

  float voltajeADC = (suma / NUM_MUESTRAS) / 1000.0;

  // Recuperar voltaje original de la batería
  float voltajeBateria = voltajeADC * (R1 + R2) / R2;

  return voltajeBateria;
}

int obtenerPorcentaje(float voltaje) {
  const int N = sizeof(voltajes) / sizeof(voltajes[0]);

  if (voltaje <= voltajes[0]) return 0;
  if (voltaje >= voltajes[N - 1]) return 100;

  for (int i = 0; i < N - 1; i++) {
    if (voltaje <= voltajes[i + 1]) {
      float fraccion = (voltaje - voltajes[i]) /
                       (voltajes[i + 1] - voltajes[i]);

      return round(porcentajes[i] +
                   fraccion * (porcentajes[i + 1] - porcentajes[i]));
    }
  }

  return 0;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BATERIA, ADC_11db);

  Serial.println("MONITOREO DE BATERIA");
  Serial.println("Voltaje (V), Porcentaje (%)");
}

void loop() {
  float voltaje = leerBateria();
  int porcentaje = obtenerPorcentaje(voltaje);

  Serial.printf("Bateria: %.2f V | Carga estimada: %d%%\n",
                voltaje, porcentaje);

  if (voltaje <= 3.3) {
    Serial.println("ADVERTENCIA: BATERIA BAJA");
  }

  delay(2000);
}
