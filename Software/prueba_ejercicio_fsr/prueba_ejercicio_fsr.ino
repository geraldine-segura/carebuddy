/*
  Prueba combinada FSR – Peluche koala
  ESP32

  FSR izquierdo: GPIO 34
  FSR derecho:   GPIO 35
  Bateria:       GPIO 32 (RESERVADO, no usado aqui)

  Estrategia:
  1. Detectar si hubo presion.
  2. Usar los PICOS para detectar AMBAS.
  3. Si no son AMBAS, usar la SUBIDA INICIAL
     para decidir IZQUIERDA o DERECHA.

  Monitor serie: 115200 baudios

  COMANDOS:
    p       iniciar prueba
    n 10    cambiar repeticiones por tipo
*/

#include <Arduino.h>

// -------------------------
// PINES
// -------------------------

const int PIN_L = 34;
const int PIN_R = 35;

// Reservado para bateria
const int PIN_BATERIA = 32;

const int PIN_MOTOR_COIN = 26;
const int PIN_SERVO = 27;


// -------------------------
// CONFIGURACION DE PRUEBA
// -------------------------

const uint32_t PERIODO_US = 10000;   // 100 Hz
const uint32_t REPOSO_MS  = 3000;
const uint32_t AVISO_MS   = 500;
const uint32_t VENTANA_MS = 4000;

const uint32_t INICIAL_MS = 300;


// Inicio de una presion
const float UMBRAL_INICIO_MV = 150;


// Umbral para considerar AMBAS.
//
// Se usan los picos:
// ambos sensores deben superar 1300 mV.
const float UMBRAL_AMBOS_MV = 1300;


// Repeticiones por tipo
int nRep = 5;


// ============================================================
// LEER FSR
// ============================================================

float leerMV(int pin) {
  return analogReadMilliVolts(pin);
}


// ============================================================
// ESPERA
// ============================================================

void esperar(uint32_t ms) {

  uint32_t t0 = millis();

  while (millis() - t0 < ms) {
    delay(5);
  }
}


// ============================================================
// NOMBRE DEL LADO
// ============================================================

const char* nombreLado(char lado) {

  if (lado == 'L') return "IZQUIERDA";
  if (lado == 'R') return "DERECHA";
  if (lado == 'B') return "AMBAS";

  return "DESCONOCIDO";
}


// ============================================================
// DECISION COMBINADA
// ============================================================

char decidirFinal(
  float iniL,
  float iniR,
  float picoL,
  float picoR
) {

  // ------------------------------------
  // 1. Comprobar si realmente hubo presion
  // ------------------------------------

  if (picoL < UMBRAL_INICIO_MV &&
      picoR < UMBRAL_INICIO_MV) {

    return '?';
  }


  // ------------------------------------
  // 2. Detectar AMBAS usando LOS PICOS
  // ------------------------------------

  if (picoL >= UMBRAL_AMBOS_MV &&
      picoR >= UMBRAL_AMBOS_MV) {

    return 'B';
  }


  // ------------------------------------
  // 3. Si NO fueron ambas,
  //    usar el INICIO para decidir lado
  // ------------------------------------

  if (iniL > iniR) {
    return 'L';
  }

  if (iniR > iniL) {
    return 'R';
  }


  // ------------------------------------
  // 4. Caso especial:
  //    hubo presion, pero el inicio empato.
  //    Usamos el pico como respaldo.
  // ------------------------------------

  if (picoL > picoR) {
    return 'L';
  }

  if (picoR > picoL) {
    return 'R';
  }


  return '?';
}


// ============================================================
// PRUEBA
// ============================================================

void prueba() {

  // L + R + B
  int total = 3 * nRep;

  // Maximo:
  // 30 repeticiones x 3 tipos = 90
  char orden[90];


  // ------------------------------------
  // Crear orden
  // ------------------------------------

  for (int i = 0; i < total; i++) {

    if (i < nRep) {
      orden[i] = 'L';
    }

    else if (i < 2 * nRep) {
      orden[i] = 'R';
    }

    else {
      orden[i] = 'B';
    }
  }


  // ------------------------------------
  // Mezclar aleatoriamente
  // ------------------------------------

  for (int i = total - 1; i > 0; i--) {

    int j = random(i + 1);

    char temporal = orden[i];

    orden[i] = orden[j];
    orden[j] = temporal;
  }


  // ------------------------------------
  // Contadores
  // ------------------------------------

  int correctos = 0;
  int sinDecidir = 0;

  int okL = 0;
  int okR = 0;
  int okB = 0;

  int totalL = 0;
  int totalR = 0;
  int totalB = 0;


  // ------------------------------------
  // Cabecera CSV
  // ------------------------------------

  Serial.println();

  Serial.println(
    "RES,rep,indicado,base_L,base_R,"
    "ini_L,ini_R,pico_L,pico_R,"
    "detectado,resultado"
  );


  // ==========================================================
  // REPETICIONES
  // ==========================================================

  for (int k = 0; k < total; k++) {

    char indicado = orden[k];


    if (indicado == 'L') totalL++;
    if (indicado == 'R') totalR++;
    if (indicado == 'B') totalB++;


    // --------------------------------------------------------
    // REPOSO
    // --------------------------------------------------------

    Serial.println();

    Serial.printf(
      "# PRUEBA %d/%d\n",
      k + 1,
      total
    );

    Serial.println(
      "# REPOSO: coloca las manos sin apretar..."
    );


    esperar(REPOSO_MS - AVISO_MS);


    // Medir reposo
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


    // --------------------------------------------------------
    // INDICACION
    // --------------------------------------------------------

    Serial.printf(
      "# >>> PRESIONA: %s <<<\n",
      nombreLado(indicado)
    );


    // --------------------------------------------------------
    // VARIABLES DE MEDICION
    // --------------------------------------------------------

    float picoL = 0;
    float picoR = 0;

    float iniL = 0;
    float iniR = 0;

    bool inicio = false;

    uint32_t tInicio = 0;

    t0 = millis();

    uint32_t tm = micros();


    // --------------------------------------------------------
    // VENTANA DE MEDICION
    // --------------------------------------------------------

    while (millis() - t0 < VENTANA_MS) {

      float dL = leerMV(PIN_L) - baseL;
      float dR = leerMV(PIN_R) - baseR;


      if (dL < 0) dL = 0;
      if (dR < 0) dR = 0;


      // --------------------
      // Guardar picos
      // --------------------

      picoL = max(picoL, dL);
      picoR = max(picoR, dR);


      // --------------------
      // Detectar comienzo
      // --------------------

      if (!inicio &&
          (dL > UMBRAL_INICIO_MV ||
           dR > UMBRAL_INICIO_MV)) {

        inicio = true;

        tInicio = millis();
      }


      // --------------------
      // Primeros 300 ms
      // --------------------

      if (inicio &&
          millis() - tInicio <= INICIAL_MS) {

        iniL = max(iniL, dL);
        iniR = max(iniR, dR);
      }


      // Aproximadamente 100 Hz

      while (micros() - tm < PERIODO_US) {
        delayMicroseconds(50);
      }

      tm += PERIODO_US;
    }


    // --------------------------------------------------------
    // DECISION FINAL COMBINADA
    // --------------------------------------------------------

    char detectado;

    if (inicio) {

      detectado = decidirFinal(
        iniL,
        iniR,
        picoL,
        picoR
      );

    }

    else {

      detectado = '?';

    }


    // --------------------------------------------------------
    // COMPROBAR RESULTADO
    // --------------------------------------------------------

    bool correcto = false;


    if (detectado == '?') {

      sinDecidir++;

    }

    else if (detectado == indicado) {

      correcto = true;

      correctos++;


      if (indicado == 'L') okL++;

      if (indicado == 'R') okR++;

      if (indicado == 'B') okB++;
    }


    // --------------------------------------------------------
    // MOSTRAR RESULTADO CSV
    // --------------------------------------------------------

    Serial.printf(
      "RES,%d,%c,%.0f,%.0f,%.0f,%.0f,"
      "%.0f,%.0f,%c,%s\n",

      k + 1,

      indicado,

      baseL,
      baseR,

      iniL,
      iniR,

      picoL,
      picoR,

      detectado,

      correcto ? "OK" :
      (detectado == '?' ? "?" : "ERROR")
    );


    // --------------------------------------------------------
    // MOSTRAR RESULTADO LEGIBLE
    // --------------------------------------------------------

    Serial.print("# Detectado: ");

    if (detectado == 'L') {

      Serial.print("IZQUIERDA");

    }

    else if (detectado == 'R') {

      Serial.print("DERECHA");

    }

    else if (detectado == 'B') {

      Serial.print("AMBAS");

    }

    else {

      Serial.print("SIN DECIDIR");

    }


    Serial.print(" -> ");


    if (correcto) {

      Serial.println("CORRECTO");

    }

    else {

      Serial.println("INCORRECTO");

    }


    Serial.println("# SUELTA");
  }


  // ==========================================================
  // RESUMEN
  // ==========================================================

  float porcentaje =
    100.0f * correctos / total;


  Serial.println();

  Serial.println(
    "# ==================================="
  );

  Serial.println(
    "# ===== RESUMEN ESTRATEGIA COMBINADA ====="
  );

  Serial.println(
    "# ==================================="
  );


  Serial.printf(
    "# Total: %d/%d correctos (%.1f%%)\n",
    correctos,
    total,
    porcentaje
  );


  Serial.printf(
    "# Sin decidir: %d\n",
    sinDecidir
  );


  Serial.println();

  Serial.println(
    "# ===== RESULTADOS POR TIPO ====="
  );


  Serial.printf(
    "# Izquierda: %d/%d (%.1f%%)\n",
    okL,
    totalL,
    100.0f * okL / totalL
  );


  Serial.printf(
    "# Derecha:   %d/%d (%.1f%%)\n",
    okR,
    totalR,
    100.0f * okR / totalR
  );


  Serial.printf(
    "# Ambas:     %d/%d (%.1f%%)\n",
    okB,
    totalB,
    100.0f * okB / totalB
  );


  Serial.println();

  Serial.println(
    "# ===== FIN DE LA PRUEBA ====="
  );
}


// ============================================================
// SETUP
// ============================================================

void setup() {

  pinMode(
    PIN_MOTOR_COIN,
    OUTPUT
  );

  digitalWrite(
    PIN_MOTOR_COIN,
    LOW
  );


  pinMode(
    PIN_SERVO,
    OUTPUT
  );

  digitalWrite(
    PIN_SERVO,
    LOW
  );


  Serial.begin(115200);

  delay(500);


  analogReadResolution(12);


  analogSetPinAttenuation(
    PIN_L,
    ADC_11db
  );

  analogSetPinAttenuation(
    PIN_R,
    ADC_11db
  );


  randomSeed(
    esp_random()
  );


  Serial.println();

  Serial.println(
    "# PRUEBA FSR - ESTRATEGIA COMBINADA"
  );

  Serial.println(
    "# Pico -> detectar AMBAS"
  );

  Serial.println(
    "# Inicio -> distinguir IZQUIERDA/DERECHA"
  );

  Serial.println();

  Serial.println(
    "# Escribe p para empezar"
  );

  Serial.println(
    "# Escribe n X para cambiar repeticiones"
  );


  Serial.printf(
    "# Repeticiones actuales por tipo: %d\n",
    nRep
  );
}


// ============================================================
// LOOP
// ============================================================

void loop() {

  if (!Serial.available()) {
    return;
  }


  String comando =
    Serial.readStringUntil('\n');


  comando.trim();


  // Iniciar prueba
  if (comando == "p") {

    prueba();

  }


  // Cambiar numero de repeticiones
  else if (comando.startsWith("n")) {

    int valor =
      comando.substring(1).toInt();


    if (valor > 0 && valor <= 30) {

      nRep = valor;


      Serial.printf(
        "# Repeticiones por tipo: %d\n",
        nRep
      );

    }

    else {

      Serial.println(
        "# Usa: n 10  (1 a 30)"
      );

    }
  }
}