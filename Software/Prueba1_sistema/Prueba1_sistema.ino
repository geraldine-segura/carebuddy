// =====================================================
// PRUEBA MECANICA DE 2 FSR
// ESP32 NodeMCU-32S
//
// FSR1 -> GPIO34
// FSR2 -> GPIO35
//
// Divisor:
// 3V3 -> FSR -> nodo ADC -> 10k -> GND
//
// La lectura aumenta al aplicar fuerza.
// =====================================================

#define FSR1_PIN 34
#define FSR2_PIN 35

// ---------- CONFIGURACION ----------
const int N_MUESTRAS = 16;

// Frecuencia aproximada de salida
const int PERIODO_MS = 50;   // 20 Hz

// Umbrales iniciales en cuentas ADC sobre el reposo.
// Luego los ajustamos según tus pruebas.
const int UMBRAL_ON  = 100;
const int UMBRAL_OFF = 50;

// Para evitar contar golpes o ruido como apretones
const unsigned long DURACION_MIN_MS = 200;

// ---------- ESTRUCTURA ----------
struct Canal {
  const char* nombre;
  int pin;

  int base;
  bool activo;

  int pico;
  unsigned long inicio;

  int minimoReposo;
  int maximoReposo;
};

Canal sensores[2] = {
  {"FSR1", FSR1_PIN, 0, false, 0, 0, 4095, 0},
  {"FSR2", FSR2_PIN, 0, false, 0, 0, 4095, 0}
};

// =====================================================
// LECTURA PROMEDIADA
// =====================================================

int leerPromedio(int pin) {

  long suma = 0;

  for (int i = 0; i < N_MUESTRAS; i++) {
    suma += analogRead(pin);
  }

  return suma / N_MUESTRAS;
}

// =====================================================
// CALIBRACION DE REPOSO
// =====================================================

void calibrarReposo() {

  Serial.println();
  Serial.println("======================================");
  Serial.println("CALIBRACION DE REPOSO");
  Serial.println("NO TOCAR LOS SENSORES DURANTE 3 s");
  Serial.println("======================================");

  const int M = 60;

  long suma[2] = {0, 0};

  for (int i = 0; i < M; i++) {

    for (int c = 0; c < 2; c++) {

      int lectura = leerPromedio(sensores[c].pin);

      suma[c] += lectura;

      if (lectura < sensores[c].minimoReposo)
        sensores[c].minimoReposo = lectura;

      if (lectura > sensores[c].maximoReposo)
        sensores[c].maximoReposo = lectura;
    }

    delay(50);
  }

  for (int c = 0; c < 2; c++) {

    sensores[c].base = suma[c] / M;

    Serial.print(sensores[c].nombre);
    Serial.print(" | Base: ");
    Serial.print(sensores[c].base);

    Serial.print(" | Min: ");
    Serial.print(sensores[c].minimoReposo);

    Serial.print(" | Max: ");
    Serial.print(sensores[c].maximoReposo);

    Serial.print(" | Ruido: ");
    Serial.println(
      sensores[c].maximoReposo -
      sensores[c].minimoReposo
    );
  }

  Serial.println();
  Serial.println("Prueba lista.");
  Serial.println("Aprieta y suelta cada lado varias veces.");
  Serial.println();
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  analogReadResolution(12);   // 0 - 4095

  calibrarReposo();

  Serial.println(
    "FSR1_delta,FSR2_delta"
  );
}

// =====================================================
// LOOP
// =====================================================

void loop() {

  unsigned long ahora = millis();

  int delta[2];

  // ---------- LEER AMBOS FSR ----------
  for (int c = 0; c < 2; c++) {

    int crudo = leerPromedio(sensores[c].pin);

    delta[c] = crudo - sensores[c].base;

    // Evitar negativos pequeños por ruido
    if (delta[c] < 0)
      delta[c] = 0;
  }

  // ---------- SERIAL PLOTTER ----------
  Serial.print(delta[0]);
  Serial.print(",");
  Serial.println(delta[1]);

  // ---------- DETECTAR EVENTOS ----------
  for (int c = 0; c < 2; c++) {

    // Inicio
    if (!sensores[c].activo &&
        delta[c] >= UMBRAL_ON) {

      sensores[c].activo = true;
      sensores[c].inicio = ahora;
      sensores[c].pico = delta[c];
    }

    // Mientras esta presionado
    else if (sensores[c].activo) {

      if (delta[c] > sensores[c].pico) {
        sensores[c].pico = delta[c];
      }

      // Solto
      if (delta[c] <= UMBRAL_OFF) {

        unsigned long duracion =
          ahora - sensores[c].inicio;

        sensores[c].activo = false;

        // Solo aceptar eventos reales
        if (duracion >= DURACION_MIN_MS) {

          Serial.print("# EVENTO ");
          Serial.print(sensores[c].nombre);

          Serial.print(" | Pico=");
          Serial.print(sensores[c].pico);

          Serial.print(" | Duracion=");
          Serial.print(duracion);

          Serial.println(" ms");
        }
      }
    }
  }

  delay(PERIODO_MS);
}