#include <Arduino.h>

// FSR
const int PIN_L = 34;
const int PIN_R = 35;

// GPIO32 queda reservado para batería

const int N_PRUEBAS = 15;

const uint32_t REPOSO_MS  = 3000;
const uint32_t AVISO_MS   = 500;
const uint32_t VENTANA_MS = 4000;
const uint32_t INICIAL_MS = 300;

const float UMBRAL_MV = 150;

float leerMV(int pin) {
  return analogReadMilliVolts(pin);
}

void esperar(uint32_t ms) {
  uint32_t inicio = millis();

  while (millis() - inicio < ms) {
    delay(5);
  }
}

void pruebaDerecha() {

  Serial.println();
  Serial.println("# ===== PRUEBA SOLO DERECHA =====");
  Serial.println("# Realiza 15 presiones con la mano DERECHA.");
  Serial.println();
  Serial.println("RES,rep,base_L,base_R,ini_L,ini_R,pico_L,pico_R");

  for (int k = 0; k < N_PRUEBAS; k++) {

    // -------------------------
    // REPOSO
    // -------------------------

    Serial.println();
    Serial.printf("# PRUEBA %d/%d\n", k + 1, N_PRUEBAS);
    Serial.println("# REPOSO: coloca ambas manos sin apretar...");

    esperar(REPOSO_MS - AVISO_MS);

    double sumaL = 0;
    double sumaR = 0;
    int muestras = 0;

    uint32_t t0 = millis();

    while (millis() - t0 < AVISO_MS) {

      sumaL += leerMV(PIN_L);
      sumaR += leerMV(PIN_R);

      muestras++;

      delay(10);
    }

    float baseL = sumaL / muestras;
    float baseR = sumaR / muestras;

    // -------------------------
    // PRESIÓN
    // -------------------------

    Serial.println("# >>> PRESIONA SOLO DERECHA <<<");

    float iniL = 0;
    float iniR = 0;

    float picoL = 0;
    float picoR = 0;

    bool inicio = false;
    uint32_t tInicio = 0;

    t0 = millis();

    while (millis() - t0 < VENTANA_MS) {

      float dL = leerMV(PIN_L) - baseL;
      float dR = leerMV(PIN_R) - baseR;

      if (dL < 0) dL = 0;
      if (dR < 0) dR = 0;

      // Guardar pico máximo
      picoL = max(picoL, dL);
      picoR = max(picoR, dR);

      // Detectar comienzo de la presión
      if (!inicio &&
          (dL > UMBRAL_MV || dR > UMBRAL_MV)) {

        inicio = true;
        tInicio = millis();
      }

      // Primeros 300 ms
      if (inicio &&
          millis() - tInicio <= INICIAL_MS) {

        iniL = max(iniL, dL);
        iniR = max(iniR, dR);
      }

      delay(10);
    }

    // -------------------------
    // RESULTADO
    // -------------------------

    Serial.printf(
      "RES,%d,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n",
      k + 1,
      baseL,
      baseR,
      iniL,
      iniR,
      picoL,
      picoR
    );

    Serial.print("# Inicio dominante: ");

    if (iniR > iniL) {
      Serial.println("DERECHA");
    }
    else if (iniL > iniR) {
      Serial.println("IZQUIERDA");
    }
    else {
      Serial.println("IGUAL");
    }

    Serial.println("# SUELTA");
  }

  Serial.println();
  Serial.println("# ===== FIN DE LA PRUEBA =====");
}

void setup() {

  Serial.begin(115200);
  delay(500);

  analogReadResolution(12);

  analogSetPinAttenuation(PIN_L, ADC_11db);
  analogSetPinAttenuation(PIN_R, ADC_11db);

  Serial.println("# PRUEBA ESPECIFICA FSR DERECHO");
  Serial.println("# Escribe p para comenzar.");
}

void loop() {

  if (!Serial.available()) return;

  String comando = Serial.readStringUntil('\n');
  comando.trim();

  if (comando == "p") {
    pruebaDerecha();
  }
}