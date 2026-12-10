/*
  Calibración de FSR – Peluche koala (ESP32 NodeMCU ESP-32S)
  ------------------------------------------------------------
  Conexión por sensor: 3,3 V -> FSR -> nodo ADC -> 10 kΩ -> GND
    FSR izquierdo (L): GPIO 34

    FSR derecho  (R): GPIO 35
  Durante la calibración se mantienen apagados el motor coin (GPIO 26)
  y el servo (GPIO 27).

  Monitor serie: 115200 baudios, final de línea "Nueva línea" (Newline).

  COMANDOS
    s L | s R     Sensor que se está ensayando (izquierdo / derecho)
    c 1           Número de ciclo
    d c | d d     Fase: carga / descarga
    z             Mide el reposo (sin presión, fuerza = 0 N)
    f 4.9         Mide con la fuerza de referencia indicada, en N
    v             Activa/desactiva la lectura continua
    h             Muestra la ayuda

  Cada medición imprime una línea "DATA,..." en formato CSV para copiarla
  a Excel. Cuando la fuerza de referencia esté aplicada y estable, envía
  el comando "f": el programa espera SETTLE_MS y después promedia.
*/

#include <Arduino.h>

// ---------------- Configuración ----------------
const int PIN_FSR_L = 34;
const int PIN_FSR_R = 35;
const int PIN_MOTOR_COIN = 26;   // Gate del MOSFET
const int PIN_SERVO = 27;

const float VCC_MV = 3267.0;     // Mide tu riel de 3,3 V con multímetro y ajústalo
const float R_FIJA_OHM = 4700.0;// Resistencia del divisor

const uint32_t SETTLE_MS = 2000; // Espera fija antes de medir (igual en todos los puntos)
const int N_MUESTRAS = 200;      // Muestras promediadas por punto
const uint32_t INTERVALO_MUESTRA_US = 5000; // 200 x 5 ms = 1 s de medición

// ---------------- Estado del ensayo ----------------
char sensorEnsayado = 'L';
int ciclo = 1;
String fase = "carga";
bool modoContinuo = false;
uint32_t nPunto = 0;

struct Medida {
  float mvMedia;
  float mvDesv;
  int rawMedia;
};

// Resistencia del FSR a partir de la tensión del nodo
float resistenciaFSR(float mv) {
  if (mv < 5.0) return -1.0;               // Circuito abierto / sin contacto
  if (mv >= VCC_MV) return 0.0;
  return R_FIJA_OHM * (VCC_MV - mv) / mv;
}

// Conductancia en microsiemens (aprox. proporcional a la fuerza)
float conductanciaUS(float mv) {
  float r = resistenciaFSR(mv);
  if (r <= 0) return 0.0;
  return 1e6 / r;
}

void medirAmbos(Medida &L, Medida &R) {
  double sumL = 0, sumR = 0, sum2L = 0, sum2R = 0;
  long rawL = 0, rawR = 0;
  for (int i = 0; i < N_MUESTRAS; i++) {
    uint32_t t0 = micros();
    float mL = analogReadMilliVolts(PIN_FSR_L);
    float mR = analogReadMilliVolts(PIN_FSR_R);
    rawL += analogRead(PIN_FSR_L);
    rawR += analogRead(PIN_FSR_R);
    sumL += mL;  sum2L += mL * mL;
    sumR += mR;  sum2R += mR * mR;
    while (micros() - t0 < INTERVALO_MUESTRA_US) { }
  }
  L.mvMedia = sumL / N_MUESTRAS;
  R.mvMedia = sumR / N_MUESTRAS;
  L.mvDesv = sqrt(max(0.0, sum2L / N_MUESTRAS - L.mvMedia * L.mvMedia));
  R.mvDesv = sqrt(max(0.0, sum2R / N_MUESTRAS - R.mvMedia * R.mvMedia));
  L.rawMedia = rawL / N_MUESTRAS;
  R.rawMedia = rawR / N_MUESTRAS;
}

void imprimirCabecera() {
  Serial.println("CSV,punto,t_ms,sensor_ensayado,ciclo,fase,fuerza_ref_N,"
                 "L_raw,L_mV,L_desv_mV,L_R_ohm,L_G_uS,"
                 "R_raw,R_mV,R_desv_mV,R_R_ohm,R_G_uS");
}

void registrarPunto(float fuerzaN) {
  Serial.printf("# Midiendo: sensor %c, ciclo %d, %s, %.3f N. Mantén la fuerza...\n",
                sensorEnsayado, ciclo, fase.c_str(), fuerzaN);
  delay(SETTLE_MS);
  Medida L, R;
  medirAmbos(L, R);
  nPunto++;
  Serial.printf("DATA,%lu,%lu,%c,%d,%s,%.3f,%d,%.1f,%.1f,%.0f,%.2f,%d,%.1f,%.1f,%.0f,%.2f\n",
                nPunto, millis(), sensorEnsayado, ciclo, fase.c_str(), fuerzaN,
                L.rawMedia, L.mvMedia, L.mvDesv, resistenciaFSR(L.mvMedia), conductanciaUS(L.mvMedia),
                R.rawMedia, R.mvMedia, R.mvDesv, resistenciaFSR(R.mvMedia), conductanciaUS(R.mvMedia));
  Serial.println("# Listo. Puedes retirar o cambiar la fuerza.");
}

void ayuda() {
  Serial.println();
  Serial.println("# ===== Calibración FSR koala =====");
  Serial.println("# s L | s R  -> sensor ensayado");
  Serial.println("# c N        -> número de ciclo");
  Serial.println("# d c | d d  -> carga / descarga");
  Serial.println("# z          -> medir reposo (0 N)");
  Serial.println("# f X        -> medir con fuerza de referencia X en N");
  Serial.println("# v          -> lectura continua on/off");
  Serial.printf("# Estado: sensor %c, ciclo %d, fase %s\n", sensorEnsayado, ciclo, fase.c_str());
  imprimirCabecera();
}

void procesarComando(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  char c = tolower(cmd.charAt(0));
  String arg = cmd.substring(1);
  arg.trim();

  switch (c) {
    case 's':
      if (arg.equalsIgnoreCase("L") || arg.equalsIgnoreCase("R")) {
        sensorEnsayado = toupper(arg.charAt(0));
        Serial.printf("# Sensor ensayado: %c\n", sensorEnsayado);
      } else Serial.println("# Usa: s L  o  s R");
      break;
    case 'c':
      if (arg.toInt() > 0) { ciclo = arg.toInt(); Serial.printf("# Ciclo: %d\n", ciclo); }
      else Serial.println("# Usa: c 1");
      break;
    case 'd':
      if (arg.equalsIgnoreCase("c")) fase = "carga";
      else if (arg.equalsIgnoreCase("d")) fase = "descarga";
      else { Serial.println("# Usa: d c  o  d d"); break; }
      Serial.printf("# Fase: %s\n", fase.c_str());
      break;
    case 'z':
      registrarPunto(0.0);
      break;
    case 'f': {
      float f = arg.toFloat();
      if (arg.length() == 0 || f < 0) { Serial.println("# Usa: f 4.9  (fuerza en N)"); break; }
      registrarPunto(f);
      break;
    }
    case 'v':
      modoContinuo = !modoContinuo;
      Serial.printf("# Lectura continua: %s\n", modoContinuo ? "ON" : "OFF");
      break;
    case 'h':
      ayuda();
      break;
    default:
      Serial.println("# Comando no reconocido. Escribe h para ayuda.");
  }
}

void setup() {
  // Actuadores apagados durante la calibración
  pinMode(PIN_MOTOR_COIN, OUTPUT);
  digitalWrite(PIN_MOTOR_COIN, LOW);
  pinMode(PIN_SERVO, OUTPUT);
  digitalWrite(PIN_SERVO, LOW);

  Serial.begin(115200);
  delay(500);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_FSR_L, ADC_11db); // Rango aprox. 0–3,1 V
  analogSetPinAttenuation(PIN_FSR_R, ADC_11db);

  ayuda();
}

void loop() {
  if (Serial.available()) {
    procesarComando(Serial.readStringUntil('\n'));
  }

  if (modoContinuo) {
    static uint32_t tPrev = 0;
    if (millis() - tPrev >= 100) {   // 10 Hz
      tPrev = millis();
      float mL = analogReadMilliVolts(PIN_FSR_L);
      float mR = analogReadMilliVolts(PIN_FSR_R);
      // Formato compatible con el Serial Plotter de Arduino
      Serial.printf("L_mV:%.0f\tR_mV:%.0f\n", mL, mR);
    }
  }
}
