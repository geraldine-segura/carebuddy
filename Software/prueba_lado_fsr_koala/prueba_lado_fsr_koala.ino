/*
  Prueba guiada de lado – FSR peluche koala (ESP32)
  --------------------------------------------------
  FSR izquierdo: GPIO 34 | FSR derecho: GPIO 35 (divisor con resistencia fija)
  Monitor serie: 115200 baudios, final de línea "Nueva línea".

  COMANDOS
    p        Inicia la prueba (N_REP presiones por lado, en orden aleatorio)
    n 8      Cambia el número de presiones por lado

  En cada repetición el programa:
    1. Pide soltar (REPOSO) y mide el reposo de cada lado.
    2. Indica el lado a presionar: IZQUIERDA o DERECHA.
    3. Lee a 100 Hz durante VENTANA_MS.
    4. Decide el lado con dos criterios:
       - Subida inicial: lado que más sube en los primeros 300 ms
         desde que uno de los dos supera el umbral.
       - Pico: lado con mayor subida máxima.
       Si la diferencia no es clara (menos de RATIO veces), marca "?".
    5. Imprime una línea RES,... (CSV) y al final el porcentaje de aciertos.
*/

#include <Arduino.h>

const int PIN_L = 34;
const int PIN_R = 35;
const int PIN_MOTOR_COIN = 26;
const int PIN_SERVO = 27;

const uint32_t PERIODO_US   = 10000;  // 100 Hz
const uint32_t REPOSO_MS    = 3000;   // tiempo para soltar
const uint32_t AVISO_MS     = 500;    // reposo medido al final de este tramo
const uint32_t VENTANA_MS   = 4000;   // tiempo de presión
const float    UMBRAL_MV    = 150;    // subida que marca el inicio de la presión
const uint32_t INICIAL_MS   = 300;    // ventana de subida inicial
const float    RATIO        = 1.1;    // cuánto debe superar un lado al otro

int nRep = 5;

float leerMV(int pin) { return analogReadMilliVolts(pin); }

char decidir(float dL, float dR) {
  if (dL < 1 && dR < 1) return '?';
  if (dL >= RATIO * max(dR, 1.0f)) return 'L';
  if (dR >= RATIO * max(dL, 1.0f)) return 'R';
  return '?';
}

void esperar(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) delay(5);
}

void prueba() {
  // Orden aleatorio con la misma cantidad por lado
  int total = 2 * nRep;
  char orden[64];
  for (int i = 0; i < total; i++) orden[i] = (i < nRep) ? 'L' : 'R';
  for (int i = total - 1; i > 0; i--) {
    int j = random(i + 1);
    char t = orden[i]; orden[i] = orden[j]; orden[j] = t;
  }

  int okIni = 0, okPico = 0, indIni = 0, indPico = 0;
  Serial.println("RES,rep,indicado,base_L,base_R,ini_L,ini_R,pico_L,pico_R,lado_inicial,lado_pico");

  for (int k = 0; k < total; k++) {
    char lado = orden[k];

    Serial.println();
    Serial.println("# REPOSO: apoya las manos sin apretar...");
    esperar(REPOSO_MS - AVISO_MS);
    // Reposo con manos apoyadas: promedio de los últimos AVISO_MS
    double sL = 0, sR = 0; int m = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < AVISO_MS) { sL += leerMV(PIN_L); sR += leerMV(PIN_R); m++; delay(10); }
    float baseL = sL / m, baseR = sR / m;

    Serial.printf("# >>> PRESIONA: %s <<<\n", lado == 'L' ? "IZQUIERDA" : "DERECHA");

    float picoL = 0, picoR = 0, iniL = 0, iniR = 0;
    bool inicio = false; uint32_t tInicio = 0;
    t0 = millis();
    uint32_t tm = micros();
    while (millis() - t0 < VENTANA_MS) {
      float dL = leerMV(PIN_L) - baseL;
      float dR = leerMV(PIN_R) - baseR;
      if (dL < 0) dL = 0;
      if (dR < 0) dR = 0;
      picoL = max(picoL, dL);
      picoR = max(picoR, dR);
      if (!inicio && (dL > UMBRAL_MV || dR > UMBRAL_MV)) { inicio = true; tInicio = millis(); }
      if (inicio && millis() - tInicio <= INICIAL_MS) { iniL = max(iniL, dL); iniR = max(iniR, dR); }
      while (micros() - tm < PERIODO_US) { }
      tm += PERIODO_US;
    }

    char ladoIni  = inicio ? decidir(iniL, iniR) : '?';
    char ladoPico = inicio ? decidir(picoL, picoR) : '?';
    if (ladoIni == '?') indIni++; else if (ladoIni == lado) okIni++;
    if (ladoPico == '?') indPico++; else if (ladoPico == lado) okPico++;

    Serial.printf("RES,%d,%c,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%c,%c\n",
                  k + 1, lado, baseL, baseR, iniL, iniR, picoL, picoR, ladoIni, ladoPico);
    Serial.println("# SUELTA");
  }

  Serial.println();
  Serial.println("# ===== RESUMEN =====");
  Serial.printf("# Subida inicial: %d/%d aciertos, %d sin decidir\n", okIni, total, indIni);
  Serial.printf("# Pico:           %d/%d aciertos, %d sin decidir\n", okPico, total, indPico);
}

void setup() {
  pinMode(PIN_MOTOR_COIN, OUTPUT); digitalWrite(PIN_MOTOR_COIN, LOW);
  pinMode(PIN_SERVO, OUTPUT);      digitalWrite(PIN_SERVO, LOW);
  Serial.begin(115200);
  delay(500);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_L, ADC_11db);
  analogSetPinAttenuation(PIN_R, ADC_11db);
  randomSeed(esp_random());
  Serial.println("# Prueba guiada de lado. Escribe p para empezar, n X para cambiar repeticiones.");
}

void loop() {
  if (!Serial.available()) return;
  String c = Serial.readStringUntil('\n');
  c.trim();
  if (c == "p") prueba();
  else if (c.startsWith("n")) {
    int v = c.substring(1).toInt();
    if (v > 0 && v <= 30) { nRep = v; Serial.printf("# Repeticiones por lado: %d\n", nRep); }
    else Serial.println("# Usa: n 5  (1 a 30)");
  }
}
