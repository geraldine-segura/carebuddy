/*
  KOALA TERAPEUTICO - FIRMWARE v7.2.3 (NimBLE - sin vibracion - sin alarma)
  ===============================================================
  ESP32 NodeMCU-32S - Paquete esp32 3.3.x - NimBLE-Arduino 2.x
  (NO actualizar el paquete esp32 a 4.x: NimBLE deja de funcionar)

  CAMBIOS RESPECTO A v7.2.2
    - Caja negra corregida: los destellos morados del arranque ya no borran
      el punto real de la caida (en v7.2.2 siempre salia 50).
    - PATAS_DESPUES_AUDIO: el sonido y las patas ya NO funcionan a la vez.
      Primero suena el audio y, al terminar, se mueven las patas DUR_PATAS_MS.
      Asi no coinciden los dos picos de corriente.
    - Volumen bajado a 22 (menos corriente del amplificador).
    - DIAG muestra que significa cada motivo de reinicio.

  CAMBIOS DE v7.2.2 / v7.2.1
    - Contadores de audio en DIAG. Opcion DF_CON_ACK.
    - Caja negra, DFPlayer sin ACK, patas sin medir bateria al arrancar,
      recuperacion del I2C del MPU, LED solo si cambia, bateria solo en reposo.

  ORDEN DE EJERCICIO (App -> Koala)
    EJ,tipo,meta,mantener_ms,tiempo_ms,dir,meta2,tolerancia_ms
      tipo  1 der - 2 izq - 3 ambos - 4 inclinar - 5 levantar/mover
            6 abrazar e inclinar - 7 abrazar y llevar
      meta  1-3: fuerza (N) - 4: grados - 5: g de movimiento - 6-7: fuerza de abrazo (N)
      meta2 6: grados de inclinacion - 7: g de movimiento
      dir   0 cualquiera - 1 IZQUIERDA - 2 DERECHA - 3 ADELANTE - 4 ATRAS (ej. 4 y 6)

  EVENTOS (Koala -> App)
    EJ,PREP,tipo,DIR  -  EJ,AHORA  -  EJ,LISTO
    LIVE  1-3: fL,fR | 4: roll,pitch,DIR_ACTUAL,grados | 5: mov,activo_ms,giro
          6: fL,fR,DIR_ACTUAL,grados | 7: fL,fR,mov,activo_ms
    GUIA,DIRECCION,dir_actual,dir_objetivo  -  GUIA,SOLTO
    RES   1-3: RES,ej,ok,picoL,picoR,mant_ms
          4:   RES,4,ok,angMax,DIR,mant_ms,DIR_OBJETIVO
          5:   RES,5,ok,picoG,activo_ms,angMax
          6:   RES,6,ok,picoL,picoR,angMax,DIR,mant_ms,soltadas
          7:   RES,7,ok,picoL,picoR,picoG,activo_ms,soltadas
    HOLA - SESION - RECHAZO - BAT - OCUPADO - ERROR - CANCELADO

  CAJA NEGRA - PUNTOS
    10 ordenes BLE - 11 ordenes Serie - 12 procesar - 20 actualizarEj
    21 presion - 22 inclinar - 23 levantar - 24 abrazar/inclinar - 25 abrazar/llevar
    26 recentrar - 30 terminar - 31 DFPlayer play - 32 DFPlayer stop
    40 patasUpdate - 41 servo attach - 42 servo detach - 43 servo paso
    50 LED - 60 vigilar BLE - 61 envio BLE - 70 bateria - 80 lectura MPU
    81 reinicio I2C - 90 monitor

  CONEXIONES
    FSR izquierdo GPIO34 - FSR derecho GPIO35 (divisor 4,7 kOhm)
    MPU6050 SDA GPIO21 - SCL GPIO22 - Servo GPIO27
    DFPlayer TX->GPIO16 - RX<-GPIO17 - BUSY GPIO25 (alimentado desde la bateria)
    Bateria GPIO32 (100k/100k) - LED RGB GPIO13

  Monitor Serie: DIAG - DIAG_OK
  Atajos: 1-7 ejercicio - t monitor - b bateria - s patas - a audio - l LED - x cancelar - m ayuda
*/

#include <Arduino.h>
#include <NimBLEDevice.h>          // NimBLE PRIMERO (antes del DFPlayer)
#include <Wire.h>
#include <ESP32Servo.h>
#include <DFRobotDFPlayerMini.h>
#undef Advertise
#include <Adafruit_NeoPixel.h>
#include <Preferences.h>
#include <esp_system.h>
#include <esp_attr.h>
#include <sys/time.h>
#include <time.h>

// ====================== CAJA NEGRA ======================
#define MAGIC_CAJA 0xC0A1A5u
RTC_NOINIT_ATTR uint32_t rtcMagic;
RTC_NOINIT_ATTR uint32_t rtcPunto;
RTC_NOINIT_ATTR uint32_t rtcPrev;
RTC_NOINIT_ATTR uint32_t rtcMs;
#define PUNTO(n) do { if (rtcPunto != (uint32_t)(n)) { rtcPrev = rtcPunto; rtcPunto = (n); } rtcMs = millis(); } while (0)

// ====================== TIPOS ======================
enum Dir    { CENTRO = 0, IZQUIERDA = 1, DERECHA = 2, ADELANTE = 3, ATRAS = 4 };
enum Estado { MENU, PREPARACION, EVALUANDO, RESPUESTA };
struct Paso { int us; uint16_t ms; };
Estado estado = MENU;

const char *FW = "koala-v7.2.3n";
const char *NOMBRE_BLE = "Koala";

// ====================== AJUSTES ======================
const int8_t   POTENCIA_BLE_DBM    = -3;
const bool     USAR_CARPETA_MP3    = false;
const bool     SONIDO_AL_ENCENDER  = false;
const bool     LED_VIVO            = true;
const bool     PATAS_EN_PRESION    = true;
const int      AUDIO_BIEN          = 2;      // 0004
const int      AUDIO_MAL           = 1;      // 0003
const uint32_t RETRASO_PATAS_MS    = 300;
const bool     INVERTIR_IZQ_DER    = false;
const bool     INVERTIR_ADE_ATR    = false;
const bool     DF_CON_ACK          = false;  // true: el DFPlayer confirma cada orden (como en v7.2)
const bool     PATAS_DESPUES_AUDIO = true;   // true: patas despues del audio (no a la vez)
const uint32_t DUR_PATAS_MS        = 2000;   // duracion de las patas cuando van despues del audio

// ====================== PINES ======================
const int PIN_FSR_L = 34, PIN_FSR_R = 35, PIN_SDA = 21, PIN_SCL = 22;
const int PIN_SERVO = 27, PIN_DF_RX = 16, PIN_DF_TX = 17, PIN_BUSY = 25;
const int PIN_BAT = 32, PIN_LED = 13;
const int PIN_VIBRA_ANTIGUO = 26;

// ====================== EJERCICIOS (valores por defecto) ======================
const float    DEF_UMBRAL_N      = 2.5;
const uint32_t DEF_MANTENER_MS   = 2000;
const float    DEF_INCL_DEG      = 8.0;
const uint32_t DEF_INCL_MS       = 700;
const float    DEF_LEV_G         = 0.08;
const uint32_t DEF_LEV_MS        = 1500;
const float    DEF_ABRAZO_N      = 2.0;
const float    DEF_COMB_DEG      = 8.0;
const uint32_t DEF_COMB_INCL_MS  = 1500;
const float    DEF_COMB_G        = 0.08;
const uint32_t DEF_COMB_MOV_MS   = 2000;
const uint32_t DEF_TIEMPO_MS     = 10000;
const uint32_t DEF_TIEMPO_COMB_MS= 15000;
const uint32_t DEF_TOLERANCIA_MS = 300;
const float    RATIO_LADO        = 1.1;
const float    UMBRAL_CENTRO_DEG = 5.0;
const float    GIRO_MOV_DPS      = 25.0;

// ====================== FSR ======================
const float VCC_MV = 3300.0, R_DIV_OHM = 4700.0, PISO_MV = 142.0;
const float A_L = 9.16216e-4, B_L = 1.89626, VMAX_L = 1569.9;
const float A_R = 0.181354,   B_R = 0.731621, VMAX_R = 2354.9;

// ====================== SERVO ======================
const int PARAR_US = 1500, GIRO_1_US = 1800, GIRO_2_US = 1300;
const uint16_t GIRO_MS = 140, PAUSA_CORTA_MS = 150, PAUSA_LADOS_MS = 200;

// ====================== AUDIO ======================
const int      VOLUMEN          = 22;   // antes 30
const uint32_t MAX_AUDIO_MS     = 15000;
const uint32_t ESPERA_INICIO_MS = 1000;
const uint32_t DUR_RESPALDO_MS[5] = {0, 3000, 3000, 3000, 4000};

// ====================== BATERIA / LED ======================
const float FACTOR_BAT = 2.0, BAT_BAJA_V = 3.40, BAT_CRITICA_V = 3.30;
const int NUM_LEDS = 1; const uint8_t BRILLO_LED = 40;

// ====================== OBJETOS ======================
Servo servo;
DFRobotDFPlayerMini df;
HardwareSerial dfSerial(2);
Adafruit_NeoPixel led(NUM_LEDS, PIN_LED, NEO_GRB + NEO_KHZ800);
Preferences prefs;
bool dfOK = false, mpuOK = false;

// ====================== DIAGNOSTICO ======================
String histDiag;
void etapa(int e) {
  int k = histDiag.lastIndexOf(':');
  if (k < 0) return;
  histDiag = histDiag.substring(0, k + 1) + String(e);
  prefs.putString("hist", histDiag);
}
void diagInicio(int motivo) {
  prefs.putUInt("arr", prefs.getUInt("arr", 0) + 1);
  if (motivo == ESP_RST_BROWNOUT) prefs.putUInt("brown", prefs.getUInt("brown", 0) + 1);
  histDiag = prefs.getString("hist", "");
  if (histDiag.length()) histDiag += ",";
  histDiag += String(motivo) + ":1";
  if (histDiag.length() > 120) histDiag = histDiag.substring(histDiag.indexOf(',', histDiag.length() - 120) + 1);
  prefs.putString("hist", histDiag);
}
void registrarCaida(int motivo) {
  bool valido = (rtcMagic == MAGIC_CAJA);
  bool anormal = (motivo != ESP_RST_POWERON && motivo != ESP_RST_EXT && motivo != ESP_RST_DEEPSLEEP && motivo != ESP_RST_USB);
  if (valido && anormal) {
    String c = prefs.getString("caidas", "");
    if (c.length()) c += ",";
    c += String(motivo) + "@" + String((unsigned long)rtcPrev) + ">" + String((unsigned long)rtcPunto) +
         "/" + String((unsigned long)(rtcMs / 1000)) + "s";
    if (c.length() > 200) c = c.substring(c.indexOf(',', c.length() - 200) + 1);
    prefs.putString("caidas", c);
    Serial.printf("# CAIDA registrada: motivo %d, punto %lu (antes %lu), a los %lu s\n",
                  motivo, (unsigned long)rtcPunto, (unsigned long)rtcPrev, (unsigned long)(rtcMs / 1000));
  }
  rtcMagic = MAGIC_CAJA; rtcPunto = 0; rtcPrev = 0; rtcMs = 0;
}

// ====================== BLE (NimBLE) ======================
#define SVC_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CMD_UUID "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define EVT_UUID "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
NimBLECharacteristic *pEvt = nullptr;
NimBLEAdvertising *pAdv = nullptr;
volatile bool bleConectado = false;
QueueHandle_t colaCmd;
String rxBuf;

void encolar(String s) {
  s.trim();
  if (!s.length()) return;
  char b[128]; strncpy(b, s.c_str(), 127); b[127] = 0;
  xQueueSend(colaCmd, b, 0);
}

class SrvCB : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *s, NimBLEConnInfo &info) override { bleConectado = true; }
  void onDisconnect(NimBLEServer *s, NimBLEConnInfo &info, int reason) override {
    bleConectado = false;
    Serial.printf("# BLE desconectado (motivo %d)\n", reason);
    NimBLEDevice::startAdvertising();
  }
};

class CmdCB : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &info) override {
    NimBLEAttValue val = c->getValue();
    String v((const char *)val.data(), val.length());
    rxBuf += v;
    int k;
    while ((k = rxBuf.indexOf('\n')) >= 0) { encolar(rxBuf.substring(0, k)); rxBuf = rxBuf.substring(k + 1); }
    if (rxBuf.length() && v.length() < 20) { encolar(rxBuf); rxBuf = ""; }
    if (rxBuf.length() > 200) rxBuf = "";
  }
};

void evento(const String &s) {
  Serial.println("EVT " + s);
  if (!bleConectado || !pEvt) return;
  PUNTO(61);
  String m = s + "\n";
  for (int i = 0; i < (int)m.length(); i += 20) {
    String p = m.substring(i, min((int)m.length(), i + 20));
    pEvt->setValue((const uint8_t *)p.c_str(), p.length());
    pEvt->notify();
    delay(4);
  }
}

void iniciarBLE() {
  NimBLEDevice::init(NOMBRE_BLE);
  NimBLEDevice::setPower(POTENCIA_BLE_DBM);
  NimBLEDevice::setMTU(185);
  NimBLEServer *srv = NimBLEDevice::createServer();
  srv->setCallbacks(new SrvCB());
  NimBLEService *svc = srv->createService(SVC_UUID);
  pEvt = svc->createCharacteristic(EVT_UUID, NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic *cmd = svc->createCharacteristic(CMD_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  cmd->setCallbacks(new CmdCB());
  svc->start();
  pAdv = NimBLEDevice::getAdvertising();
  pAdv->setName(NOMBRE_BLE);
  pAdv->addServiceUUID(SVC_UUID);
  pAdv->enableScanResponse(true);
  bool ok = pAdv->start();
  Serial.printf("# BLE listo (%d dBm), anuncio %s: busca \"Koala\"\n", POTENCIA_BLE_DBM, ok ? "OK" : "FALLO");
}

void vigilarBLE() {
  static uint32_t t = 0;
  if (millis() - t < 5000) return;
  t = millis();
  PUNTO(60);
  if (pAdv && !bleConectado && !pAdv->isAdvertising()) {
    Serial.println("# Anuncio BLE detenido: reiniciando");
    pAdv->start();
  }
}

// ====================== HORA Y LIMITE DE SESIONES ======================
bool horaValida = false; int32_t tzMin = -300;
uint8_t metaSemana = 3, hechasSemana = 0;
long semanaId = -1, diaHechoId = -1;
bool sesionActiva = false;

long diaActual() {
  if (!horaValida) return -1;
  return (long)((time(nullptr) + tzMin * 60) / 86400);
}
bool ahoraLocal(struct tm &t) {
  if (!horaValida) return false;
  time_t n = time(nullptr) + tzMin * 60; gmtime_r(&n, &t); return true;
}
long semanaActual() {
  struct tm t; if (!ahoraLocal(t)) return -1;
  return diaActual() - ((t.tm_wday + 6) % 7);
}
void guardar() {
  prefs.putUChar("meta", metaSemana); prefs.putUChar("hechas", hechasSemana);
  prefs.putLong("sem", semanaId); prefs.putLong("diaH", diaHechoId);
}
void cargar() {
  metaSemana = prefs.getUChar("meta", 3); hechasSemana = prefs.getUChar("hechas", 0);
  semanaId = prefs.getLong("sem", -1); diaHechoId = prefs.getLong("diaH", -1);
}
void actualizarSemana() {
  long w = semanaActual();
  if (w >= 0 && w != semanaId) { semanaId = w; hechasSemana = 0; guardar(); }
}
bool hechaHoy() { return horaValida && diaHechoId == diaActual(); }

// ====================== FSR ======================
float leerMV(int pin, int n = 10) {
  uint32_t s = 0; for (int i = 0; i < n; i++) s += analogReadMilliVolts(pin); return (float)s / n;
}
float fuerzaN(float mv, float a, float b, float vmax) {
  if (mv <= PISO_MV + 5) return 0.0;
  if (mv > vmax) mv = vmax;
  return a * pow(1e6 * mv / (R_DIV_OHM * (VCC_MV - mv)), b);
}
float fuerzaL() { return fuerzaN(leerMV(PIN_FSR_L), A_L, B_L, VMAX_L); }
float fuerzaR() { return fuerzaN(leerMV(PIN_FSR_R), A_R, B_R, VMAX_R); }

// ====================== BATERIA + LED ======================
float batV = 4.2; int batPct = 100;
uint32_t colorLed = 0; bool ledParpadeo = false, ledOn = true; uint32_t tLed = 0;
uint32_t ledActual = 0xFFFFFFFF;
float leerBateriaV() {
  uint32_t s = 0; for (int i = 0; i < 32; i++) { s += analogReadMilliVolts(PIN_BAT); delay(1); }
  return (s / 32.0) * FACTOR_BAT / 1000.0;
}
int porcentaje(float v) {
  const float tv[] = {3.30, 3.40, 3.50, 3.60, 3.70, 3.80, 3.90, 4.00, 4.10, 4.20};
  const int   tp[] = {0, 5, 10, 20, 35, 50, 65, 80, 90, 100};
  if (v <= tv[0]) return 0;
  if (v >= tv[9]) return 100;
  for (int i = 0; i < 9; i++) if (v < tv[i + 1]) return tp[i] + (v - tv[i]) / (tv[i + 1] - tv[i]) * (tp[i + 1] - tp[i]);
  return 100;
}
bool bateriaCritica() { return batV < BAT_CRITICA_V; }
void ledPintar(uint32_t c, bool forzar = false) {
  if (!forzar && c == ledActual) return;
  ledActual = c;
  PUNTO(50);
  for (int i = 0; i < NUM_LEDS; i++) led.setPixelColor(i, c);
  led.show();
}
void ledSegunBateria() {
  ledParpadeo = bateriaCritica();
  colorLed = ledParpadeo ? led.Color(255, 0, 0) : batPct > 50 ? led.Color(0, 255, 0)
           : batPct >= 20 ? led.Color(255, 160, 0) : led.Color(255, 0, 0);
  ledOn = true; tLed = millis(); ledPintar(colorLed);
}
void ledUpdate() {
  static uint32_t tVivo = 0; static bool enVivo = false;
  if (LED_VIVO && !bleConectado) {
    if (!enVivo && millis() - tVivo >= 3000) { enVivo = true; tVivo = millis(); ledPintar(led.Color(0, 0, 255)); return; }
    if (enVivo && millis() - tVivo >= 120)   { enVivo = false; ledPintar(ledOn ? colorLed : 0); }
  }
  if (!ledParpadeo || millis() - tLed < 500) return;
  tLed = millis(); ledOn = !ledOn; if (!enVivo) ledPintar(ledOn ? colorLed : 0);
}
void medirBateria() { PUNTO(70); batV = leerBateriaV(); batPct = porcentaje(batV); ledSegunBateria(); }
void reportarBateria() {
  medirBateria();
  evento("BAT," + String(batPct) + "," + String(batV, 2));
  if (batV < BAT_CRITICA_V) Serial.println("# Bateria CRITICA: patas bloqueadas");
  else if (batV < BAT_BAJA_V) Serial.println("# Bateria baja: cargar pronto");
}

// ====================== AUDIO ======================
bool audioActivo = false, audioEmpezo = false, sinBusy = false;
uint32_t audioT0 = 0; int pistaActual = 0;
uint32_t nAudPedidos = 0, nAudBusy = 0, nAudSinBusy = 0;
void contarAudio(const char *k, uint32_t &v) { v++; prefs.putUInt(k, prefs.getUInt(k, 0) + 1); }

bool sonando() { return digitalRead(PIN_BUSY) == LOW; }
void reproducir(int n) {
  if (!dfOK) { Serial.printf("# (sin DFPlayer) sonido %02d\n", n); audioActivo = false; return; }
  PUNTO(31);
  if (USAR_CARPETA_MP3) df.playMp3Folder(n); else df.play(n);
  Serial.printf("# Audio %02d\n", n);
  contarAudio("aPed", nAudPedidos);
  pistaActual = n;
  audioActivo = true; audioEmpezo = false; sinBusy = false; audioT0 = millis();
}
bool audioTerminado() {
  if (!audioActivo) return true;
  uint32_t t = millis() - audioT0;
  if (sinBusy) {
    uint32_t dur = (pistaActual >= 0 && pistaActual <= 4) ? DUR_RESPALDO_MS[pistaActual] : 3000;
    if (t >= dur) { audioActivo = false; return true; }
    return false;
  }
  if (!audioEmpezo) {
    if (sonando()) { audioEmpezo = true; contarAudio("aBusy", nAudBusy); }
    else if (t > ESPERA_INICIO_MS) { sinBusy = true; contarAudio("aSin", nAudSinBusy); Serial.println("# Aviso: BUSY no responde, uso tiempo fijo"); }
    return false;
  }
  if (!sonando() || t > MAX_AUDIO_MS) { audioActivo = false; return true; }
  return false;
}
void audioStop() { if (dfOK) { PUNTO(32); df.stop(); } audioActivo = false; }

// ====================== PATAS ======================
const Paso SEC[] = {
  {GIRO_1_US, GIRO_MS}, {PARAR_US, PAUSA_CORTA_MS}, {GIRO_2_US, GIRO_MS}, {PARAR_US, PAUSA_LADOS_MS},
  {GIRO_2_US, GIRO_MS}, {PARAR_US, PAUSA_CORTA_MS}, {GIRO_1_US, GIRO_MS}, {PARAR_US, PAUSA_LADOS_MS}};
const int N_PASOS = sizeof(SEC) / sizeof(SEC[0]);
bool patasActivas = false, patasUnCiclo = false; int pasoIdx = 0; uint32_t pasoT0 = 0;
bool patasPend = false; uint32_t tPatasPend = 0;
bool patasTrasAudio = false; uint32_t tFinPatas = 0;

bool patasIniciar(bool unCiclo) {
  if (bateriaCritica()) {
    Serial.printf("# Patas NO: bateria %.2f V (menor a %.2f V)\n", batV, BAT_CRITICA_V);
    return false;
  }
  PUNTO(41);
  if (!servo.attached()) servo.attach(PIN_SERVO, 500, 2500);
  if (!servo.attached()) { Serial.println("# Patas NO: el servo no se pudo activar"); return false; }
  patasActivas = true; patasUnCiclo = unCiclo; pasoIdx = 0; pasoT0 = millis();
  servo.writeMicroseconds(SEC[0].us);
  Serial.printf("# Patas: inicio (bateria %.2f V)\n", batV);
  return true;
}
void patasProgramar(uint32_t retraso) { patasPend = true; tPatasPend = millis() + retraso; }
void patasDetener() {
  patasPend = false; patasTrasAudio = false;
  patasActivas = false;
  if (servo.attached()) { PUNTO(42); servo.writeMicroseconds(PARAR_US); delay(30); servo.detach(); }
}
void patasUpdate() {
  if (patasPend && (int32_t)(millis() - tPatasPend) >= 0) {
    patasPend = false;
    if (estado == RESPUESTA) patasIniciar(false);
  }
  if (!patasActivas || millis() - pasoT0 < SEC[pasoIdx].ms) return;
  PUNTO(43);
  if (++pasoIdx >= N_PASOS) { if (patasUnCiclo) { patasDetener(); return; } pasoIdx = 0; }
  pasoT0 = millis(); servo.writeMicroseconds(SEC[pasoIdx].us);
}

// ====================== MPU6050 ======================
const uint8_t MPU = 0x68;
float refRoll = 0, refPitch = 0, gbx = 0, gby = 0, gbz = 0;
float gRef = 1.0;
float refEjR = 0, refEjP = 0;
uint8_t i2cErrSeguidos = 0;
uint32_t i2cErrTotal = 0;

void mpuW(uint8_t r, uint8_t v) { Wire.beginTransmission(MPU); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
bool mpuIniciar() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(50);
  Wire.beginTransmission(MPU);
  if (Wire.endTransmission() != 0) return false;
  mpuW(0x6B, 0x00); mpuW(0x1C, 0x08); mpuW(0x1B, 0x08); mpuW(0x1A, 0x04);
  delay(100); return true;
}
void mpuRecuperar() {
  PUNTO(81);
  Wire.end();
  delay(5);
  mpuOK = mpuIniciar();
  prefs.putUInt("i2cR", prefs.getUInt("i2cR", 0) + 1);
  Serial.printf("# I2C del MPU reiniciado (%s)\n", mpuOK ? "OK" : "FALLO");
}
bool mpuLeer(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  PUNTO(80);
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU, (uint8_t)14) != 14) {
    i2cErrTotal++;
    if (++i2cErrSeguidos >= 5) { i2cErrSeguidos = 0; mpuRecuperar(); }
    return false;
  }
  i2cErrSeguidos = 0;
  int16_t v[7];
  for (int i = 0; i < 7; i++) { int16_t h = Wire.read(); v[i] = (h << 8) | Wire.read(); }
  ax = v[0] / 8192.0; ay = v[1] / 8192.0; az = v[2] / 8192.0;
  gx = v[4] / 65.5;   gy = v[5] / 65.5;   gz = v[6] / 65.5;
  return true;
}
void angDesdeAcc(float ax, float ay, float az, float &r, float &p) {
  r = atan2(ay, az) * 180.0 / PI;
  p = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
}
void angulos(float &r, float &p) {
  float ax, ay, az, gx, gy, gz;
  if (!mpuLeer(ax, ay, az, gx, gy, gz)) { r = p = 0; return; }
  angDesdeAcc(ax, ay, az, r, p); r -= refRoll; p -= refPitch;
}
void angulosEj(float &r, float &p) {
  angulos(r, p);
  r -= refEjR; p -= refEjP;
  if (INVERTIR_ADE_ATR) r = -r;
  if (INVERTIR_IZQ_DER) p = -p;
}
void recentrar() {
  PUNTO(26);
  float sr = 0, sp = 0, r, p; int n = 0;
  for (int i = 0; i < 10; i++) { angulos(r, p); sr += r; sp += p; n++; delay(5); }
  refEjR = sr / n; refEjP = sp / n;
  Serial.printf("# Centro del ejercicio: roll %.1f pitch %.1f\n", refEjR, refEjP);
}
void mpuCalibrar() {
  if (!mpuOK) { Serial.println("# MPU6050 no detectado"); return; }
  Serial.println("# Calibrando MPU6050: deja el koala quieto...");
  delay(1000);
  double sr = 0, sp = 0, sx = 0, sy = 0, sz = 0, sg = 0;
  float ax, ay, az, gx, gy, gz, r, p; int n = 0;
  for (int i = 0; i < 500; i++) {
    if (mpuLeer(ax, ay, az, gx, gy, gz)) {
      angDesdeAcc(ax, ay, az, r, p);
      sr += r; sp += p; sx += gx; sy += gy; sz += gz;
      sg += sqrt(ax * ax + ay * ay + az * az);
      n++;
    }
    delay(5);
  }
  if (n) { refRoll = sr / n; refPitch = sp / n; gbx = sx / n; gby = sy / n; gbz = sz / n; gRef = sg / n; }
  Serial.printf("# MPU6050 calibrado (gravedad en reposo: %.3f g)\n", gRef);
}
const char *NOM_DIR[] = {"CENTRO", "IZQUIERDA", "DERECHA", "ADELANTE", "ATRAS"};

Dir dirDominante(float r, float p) {
  if (max(fabs(r), fabs(p)) < UMBRAL_CENTRO_DEG) return CENTRO;
  if (fabs(p) >= fabs(r)) return (p > 0) ? IZQUIERDA : DERECHA;
  return (r < 0) ? ADELANTE : ATRAS;
}
float gradosHacia(Dir d, float r, float p) {
  switch (d) {
    case IZQUIERDA: return p;
    case DERECHA:   return -p;
    case ADELANTE:  return -r;
    case ATRAS:     return r;
    default:        return max(fabs(r), fabs(p));
  }
}

// ====================== EJERCICIOS ======================
int ej = 0; float metaEj = 0, meta2Ej = 0; uint32_t mantenerEj = 0, tiempoEj = 0, tolEj = 0;
Dir dirObj = CENTRO;
uint32_t tEstado = 0, tLect = 0, tCumple = 0, tUltOk = 0, tLive = 0, tPrevLev = 0, tGuia = 0;
bool cumpliendo = false;
float picoL = 0, picoR = 0, mejorMant = 0, angMax = 0, picoG = 0;
uint32_t activoMs = 0, soltadas = 0;
bool agarrando = false; uint32_t tUltAgarre = 0;
Dir dirMant = CENTRO;
bool monitor = false; int pistaPrueba = 0;
float axPrev = 0, ayPrev = 0, azPrev = 0;
bool primeraLev = true;

bool esPresion(int e)  { return e >= 1 && e <= 3; }
bool usaInclin(int e)  { return e == 4 || e == 6; }
bool esCombinado(int e){ return e == 6 || e == 7; }

void iniciarEj(int tipo, float meta, uint32_t mant, uint32_t tiempo, int dir, float meta2, uint32_t tol) {
  medirBateria();
  if (bateriaCritica()) { evento("ERROR,BATERIA"); return; }
  if (tipo < 1 || tipo > 7) { evento("ERROR,TIPO"); return; }
  ej = tipo;

  float defMeta = 0, defMeta2 = 0; uint32_t defMant = 0;
  switch (tipo) {
    case 1: case 2: case 3: defMeta = DEF_UMBRAL_N; defMant = DEF_MANTENER_MS; break;
    case 4: defMeta = DEF_INCL_DEG; defMant = DEF_INCL_MS; break;
    case 5: defMeta = DEF_LEV_G;    defMant = DEF_LEV_MS;  break;
    case 6: defMeta = DEF_ABRAZO_N; defMeta2 = DEF_COMB_DEG; defMant = DEF_COMB_INCL_MS; break;
    case 7: defMeta = DEF_ABRAZO_N; defMeta2 = DEF_COMB_G;   defMant = DEF_COMB_MOV_MS;  break;
  }
  metaEj     = meta   > 0 ? meta   : defMeta;
  meta2Ej    = meta2  > 0 ? meta2  : defMeta2;
  mantenerEj = mant   > 0 ? mant   : defMant;
  tiempoEj   = tiempo > 0 ? tiempo : (esCombinado(tipo) ? DEF_TIEMPO_COMB_MS : DEF_TIEMPO_MS);
  tolEj      = tol    > 0 ? min(tol, (uint32_t)2000) : DEF_TOLERANCIA_MS;
  dirObj     = (usaInclin(tipo) && dir >= 1 && dir <= 4) ? (Dir)dir : CENTRO;

  cumpliendo = false; picoL = picoR = mejorMant = angMax = picoG = 0; activoMs = 0; soltadas = 0;
  agarrando = false; dirMant = CENTRO; primeraLev = true; tGuia = 0;
  estado = PREPARACION; tEstado = millis();
  Serial.printf("# EJ %d | meta %.2f | meta2 %.2f | mantener %lu ms | tiempo %lu ms | tol %lu ms | dir %s\n",
                ej, metaEj, meta2Ej, (unsigned long)mantenerEj, (unsigned long)tiempoEj,
                (unsigned long)tolEj, dirObj == CENTRO ? "CUALQUIERA" : NOM_DIR[dirObj]);
  evento("EJ,PREP," + String(tipo) + "," + String(dirObj == CENTRO ? "CUALQUIERA" : NOM_DIR[dirObj]));
}

void actualizarCumple(bool ok) {
  uint32_t now = millis();
  if (ok) { if (!cumpliendo) { cumpliendo = true; tCumple = now; } tUltOk = now; }
  else if (cumpliendo && now - tUltOk > tolEj) cumpliendo = false;
  if (cumpliendo) mejorMant = max(mejorMant, (float)(now - tCumple));
}

bool actualizarAgarre(float fL, float fR) {
  uint32_t now = millis();
  if (fL >= metaEj && fR >= metaEj) { agarrando = true; tUltAgarre = now; }
  else if (agarrando && now - tUltAgarre > tolEj) {
    agarrando = false; soltadas++;
    evento("GUIA,SOLTO");
  }
  return agarrando;
}

void guiaDireccion(Dir dAct) {
  if (dirObj == CENTRO || dAct == CENTRO || dAct == dirObj) return;
  if (millis() - tGuia < 1500) return;
  tGuia = millis();
  evento(String("GUIA,DIRECCION,") + NOM_DIR[dAct] + "," + NOM_DIR[dirObj]);
}

void terminar(bool ok) {
  PUNTO(30);
  estado = RESPUESTA; tEstado = millis();
  String r = "RES," + String(ej) + "," + String(ok ? 1 : 0) + ",";
  switch (ej) {
    case 1: case 2: case 3:
      r += String(picoL, 1) + "," + String(picoR, 1) + "," + String((uint32_t)mejorMant); break;
    case 4:
      r += String(angMax, 1) + "," + NOM_DIR[dirMant] + "," + String((uint32_t)mejorMant) + "," +
           (dirObj == CENTRO ? "CUALQUIERA" : NOM_DIR[dirObj]); break;
    case 5:
      r += String(picoG, 2) + "," + String(activoMs) + "," + String(angMax, 1); break;
    case 6:
      r += String(picoL, 1) + "," + String(picoR, 1) + "," + String(angMax, 1) + "," + NOM_DIR[dirMant] + "," +
           String((uint32_t)mejorMant) + "," + String(soltadas); break;
    case 7:
      r += String(picoL, 1) + "," + String(picoR, 1) + "," + String(picoG, 2) + "," + String(activoMs) + "," +
           String(soltadas); break;
  }
  evento(r);
  if (ok) {
    reproducir(AUDIO_BIEN);
    if (!esPresion(ej) || PATAS_EN_PRESION) {
      if (PATAS_DESPUES_AUDIO) patasTrasAudio = true;      // se moveran al terminar el audio
      else patasProgramar(RETRASO_PATAS_MS);
    }
  } else {
    reproducir(AUDIO_MAL);
  }
}

// ---------- 1-3 presion ----------
void evaluarPresion() {
  PUNTO(21);
  float fL = fuerzaL(), fR = fuerzaR();
  picoL = max(picoL, fL); picoR = max(picoR, fR);
  bool ok = false;
  if (ej == 1) ok = fR >= metaEj && fR >= RATIO_LADO * fL;
  if (ej == 2) ok = fL >= metaEj && fL >= RATIO_LADO * fR;
  if (ej == 3) ok = fL >= metaEj && fR >= metaEj;
  actualizarCumple(ok);
  if (millis() - tLive >= 200) { tLive = millis(); evento("LIVE," + String(fL, 1) + "," + String(fR, 1)); }
  if (cumpliendo && millis() - tCumple >= mantenerEj) terminar(true);
}

// ---------- 4 inclinar ----------
void evaluarInclinar() {
  PUNTO(22);
  float r, p; angulosEj(r, p);
  Dir dAct = dirDominante(r, p);
  float ang = gradosHacia(dirObj, r, p);
  if (ang > angMax) { angMax = ang; dirMant = (dirObj != CENTRO) ? dirObj : dAct; }
  actualizarCumple(ang >= metaEj);
  guiaDireccion(dAct);
  if (millis() - tLive >= 200) {
    tLive = millis();
    evento("LIVE," + String(r, 1) + "," + String(p, 1) + "," + NOM_DIR[dAct] + "," + String(ang, 1));
  }
  if (cumpliendo && millis() - tCumple >= mantenerEj) terminar(true);
}

// ---------- 5 levantar/mover ----------
bool medirMovimiento(float &movOut, float &giroOut, uint32_t &dtOut) {
  movOut = 0; giroOut = 0; dtOut = 0;
  float ax, ay, az, gx, gy, gz;
  if (!mpuLeer(ax, ay, az, gx, gy, gz)) return false;
  uint32_t ahora = millis();
  if (primeraLev) { axPrev = ax; ayPrev = ay; azPrev = az; tPrevLev = ahora; primeraLev = false; return false; }
  float mov    = fabs(sqrt(ax * ax + ay * ay + az * az) - gRef);
  float cambio = sqrt(sq(ax - axPrev) + sq(ay - ayPrev) + sq(az - azPrev));
  axPrev = ax; ayPrev = ay; azPrev = az;
  giroOut = sqrt(sq(gx - gbx) + sq(gy - gby) + sq(gz - gbz));
  float r, p; angDesdeAcc(ax, ay, az, r, p); r -= refRoll; p -= refPitch;
  angMax = max(angMax, max(fabs(r), fabs(p)));
  movOut = max(mov, cambio);
  picoG  = max(picoG, movOut);
  dtOut = ahora - tPrevLev;
  tPrevLev = ahora;
  float umbral = (ej == 7) ? meta2Ej : metaEj;
  return (mov >= umbral || cambio >= umbral || giroOut >= GIRO_MOV_DPS);
}

void evaluarLevantar() {
  PUNTO(23);
  float mov, giro; uint32_t dt;
  if (medirMovimiento(mov, giro, dt)) activoMs += dt;
  if (millis() - tLive >= 200) {
    tLive = millis();
    evento("LIVE," + String(mov, 2) + "," + String(activoMs) + "," + String(giro, 0));
  }
  if (activoMs >= mantenerEj) terminar(true);
}

// ---------- 6 abrazar e inclinar ----------
void evaluarAbrazarInclinar() {
  PUNTO(24);
  float fL = fuerzaL(), fR = fuerzaR();
  picoL = max(picoL, fL); picoR = max(picoR, fR);
  bool abrazo = actualizarAgarre(fL, fR);
  float r, p; angulosEj(r, p);
  Dir dAct = dirDominante(r, p);
  float ang = gradosHacia(dirObj, r, p);
  if (abrazo && ang > angMax) { angMax = ang; dirMant = (dirObj != CENTRO) ? dirObj : dAct; }
  actualizarCumple(abrazo && ang >= meta2Ej);
  if (abrazo) guiaDireccion(dAct);
  if (millis() - tLive >= 200) {
    tLive = millis();
    evento("LIVE," + String(fL, 1) + "," + String(fR, 1) + "," + NOM_DIR[dAct] + "," + String(ang, 1));
  }
  if (cumpliendo && millis() - tCumple >= mantenerEj) terminar(true);
}

// ---------- 7 abrazar y llevar ----------
void evaluarAbrazarLlevar() {
  PUNTO(25);
  float fL = fuerzaL(), fR = fuerzaR();
  picoL = max(picoL, fL); picoR = max(picoR, fR);
  bool abrazo = actualizarAgarre(fL, fR);
  float mov, giro; uint32_t dt;
  bool moviendo = medirMovimiento(mov, giro, dt);
  if (abrazo && moviendo) activoMs += dt;
  if (millis() - tLive >= 200) {
    tLive = millis();
    evento("LIVE," + String(fL, 1) + "," + String(fR, 1) + "," + String(mov, 2) + "," + String(activoMs));
  }
  if (activoMs >= mantenerEj) terminar(true);
}

void actualizarEj() {
  PUNTO(20);
  switch (estado) {
    case MENU: break;
    case PREPARACION:
      if (millis() - tEstado >= 1500) {
        if (usaInclin(ej)) recentrar();
        estado = EVALUANDO; tEstado = millis(); tLect = 0; tPrevLev = millis(); primeraLev = true;
        evento("EJ,AHORA");
      }
      break;
    case EVALUANDO:
      if (millis() - tLect >= 75) {
        tLect = millis();
        switch (ej) {
          case 1: case 2: case 3: evaluarPresion(); break;
          case 4: evaluarInclinar(); break;
          case 5: evaluarLevantar(); break;
          case 6: evaluarAbrazarInclinar(); break;
          case 7: evaluarAbrazarLlevar(); break;
        }
      }
      if (estado == EVALUANDO && millis() - tEstado >= tiempoEj) terminar(false);
      break;
    case RESPUESTA:
      if (!audioTerminado() || patasPend) break;
      if (patasTrasAudio) {                                // audio terminado: ahora las patas
        patasTrasAudio = false;
        if (patasIniciar(false)) { tFinPatas = millis() + DUR_PATAS_MS; break; }
      }
      if (patasActivas && (int32_t)(millis() - tFinPatas) < 0) break;
      patasDetener(); estado = MENU; ej = 0; evento("EJ,LISTO");
      break;
  }
}

void cancelarTodo() {
  audioStop(); patasDetener();
  estado = MENU; ej = 0;
  evento("CANCELADO");
}

// ====================== ORDENES ======================
int partir(const String &s, String *p, int maxp) {
  int n = 0, ini = 0;
  while (n < maxp) {
    int k = s.indexOf(',', ini);
    if (k < 0) { p[n++] = s.substring(ini); break; }
    p[n++] = s.substring(ini, k); ini = k + 1;
  }
  for (int i = 0; i < n; i++) p[i].trim();
  return n;
}

void ayuda() {
  Serial.println("# Ordenes: HOLA TIME ESTADO START EJ END X BAT - Diagnostico: DIAG DIAG_OK");
  Serial.println("# EJ,tipo,meta,mantener_ms,tiempo_ms,dir(0-4),meta2,tolerancia_ms");
  Serial.println("# Atajos: 1-7 ejercicio - t monitor - b bateria - s patas - a audio - l LED - x cancelar");
}

void procesar(String c) {
  PUNTO(12);
  c.trim();
  if (!c.length()) return;

  if (c.length() == 1) {
    char k = tolower(c.charAt(0));
    if (k == 'x') { cancelarTodo(); return; }
    if (estado != MENU) { evento("OCUPADO"); return; }
    if (k >= '1' && k <= '7') { iniciarEj(k - '0', 0, 0, 0, 0, 0, 0); return; }
    switch (k) {
      case 't': monitor = !monitor; Serial.printf("# Monitor: %s\n", monitor ? "ON" : "OFF"); return;
      case 'b': reportarBateria(); return;
      case 's': patasIniciar(true); return;
      case 'a': pistaPrueba = pistaPrueba % 4 + 1; Serial.printf("# Sonido %02d\n", pistaPrueba); reproducir(pistaPrueba); return;
      case 'l': ledPintar(led.Color(0, 255, 0)); delay(600); ledPintar(led.Color(255, 160, 0)); delay(600);
                ledPintar(led.Color(255, 0, 0)); delay(600); ledSegunBateria(); return;
      case 'm': ayuda(); return;
    }
  }

  String p[12]; int n = partir(c, p, 12);
  String cmd = p[0]; cmd.toUpperCase();

  if (cmd == "X" || cmd == "CANCEL") { cancelarTodo(); return; }
  if (cmd == "BAT") { reportarBateria(); return; }
  if (cmd == "DIAG") {
    Serial.printf("# Firmware: %s\n", FW);
    Serial.println("# Motivos: 1 encendido, 3 software, 4 fallo, 5 WDT interrupcion, 6 WDT tarea, 7 WDT otro, 9 bajo voltaje");
    Serial.printf("# Arranques: %lu | bajo voltaje: %lu\n",
                  (unsigned long)prefs.getUInt("arr", 0), (unsigned long)prefs.getUInt("brown", 0));
    Serial.printf("# Historial (motivo:etapa): %s\n", prefs.getString("hist", "").c_str());
    Serial.printf("# Caidas (motivo@antes>punto/tiempo): %s\n", prefs.getString("caidas", "(ninguna)").c_str());
    Serial.printf("# Reinicios I2C del MPU: %lu | errores I2C desde el arranque: %lu\n",
                  (unsigned long)prefs.getUInt("i2cR", 0), (unsigned long)i2cErrTotal);
    Serial.printf("# Memoria libre: %lu bytes (minima %lu)\n",
                  (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap());
    Serial.printf("# Audios pedidos: %lu | sonaron (BUSY): %lu | sin respuesta: %lu | DFPlayer %s\n",
                  (unsigned long)prefs.getUInt("aPed", 0), (unsigned long)prefs.getUInt("aBusy", 0),
                  (unsigned long)prefs.getUInt("aSin", 0), dfOK ? "OK" : "NO detectado");
    return;
  }
  if (cmd == "DIAG_OK") {
    prefs.putUInt("arr", 0); prefs.putUInt("brown", 0); prefs.putString("hist", "");
    prefs.putString("caidas", ""); prefs.putUInt("i2cR", 0);
    prefs.putUInt("aPed", 0); prefs.putUInt("aBusy", 0); prefs.putUInt("aSin", 0);
    histDiag = ""; Serial.println("# Diagnostico en 0"); return;
  }
  if (cmd == "HOLA") {
    medirBateria(); actualizarSemana();
    evento("HOLA," + String(FW) + "," + String(batPct) + "," + String(batV, 2) + "," + String(horaValida ? 1 : 0) + "," +
           String(hechasSemana) + "," + String(metaSemana) + "," + String(hechaHoy() ? 1 : 0));
    return;
  }
  if (estado != MENU) { evento("OCUPADO"); return; }

  if (cmd == "TIME" && n >= 2) {
    timeval tv = {(time_t)strtoul(p[1].c_str(), nullptr, 10), 0};
    settimeofday(&tv, nullptr);
    if (n >= 3) tzMin = p[2].toInt();
    horaValida = true; actualizarSemana();
    evento("OK,TIME");
  }
  else if (cmd == "ESTADO" && n >= 4) {
    metaSemana = p[1].toInt(); hechasSemana = p[2].toInt();
    semanaId = semanaActual();
    if (p[3].toInt() == 1) diaHechoId = diaActual();
    else if (hechaHoy()) diaHechoId = -1;
    guardar(); evento("OK,ESTADO");
  }
  else if (cmd == "SCHED")   evento("OK,SCHED");
  else if (cmd == "PEND")    evento("PEND,FIN,0");
  else if (cmd == "PEND_OK") evento("OK,PEND");
  else if (cmd == "START") {
    actualizarSemana();
    if (hechaHoy())                 { evento("RECHAZO,YA_HOY"); return; }
    if (hechasSemana >= metaSemana) { evento("RECHAZO,SEMANA"); return; }
    sesionActiva = true; evento("SESION,INICIO");
  }
  else if (cmd == "END") {
    if (!sesionActiva) { evento("ERROR,SIN_SESION"); return; }
    sesionActiva = false;
    actualizarSemana();
    diaHechoId = diaActual(); hechasSemana++; guardar();
    evento("SESION,FIN," + String(hechasSemana) + "," + String(metaSemana));
  }
  else if (cmd == "EJ" && n >= 2) {
    iniciarEj(p[1].toInt(),
              n >= 3 ? p[2].toFloat() : 0,
              n >= 4 ? strtoul(p[3].c_str(), nullptr, 10) : 0,
              n >= 5 ? strtoul(p[4].c_str(), nullptr, 10) : 0,
              n >= 6 ? p[5].toInt() : 0,
              n >= 7 ? p[6].toFloat() : 0,
              n >= 8 ? strtoul(p[7].c_str(), nullptr, 10) : 0);
  }
  else evento("ERROR,ORDEN");
}

void monitorVivo() {
  static uint32_t t = 0;
  if (!monitor || millis() - t < 300) return;
  t = millis();
  PUNTO(90);
  float mL = leerMV(PIN_FSR_L), mR = leerMV(PIN_FSR_R), r, p; angulosEj(r, p);
  Serial.printf("Izq %5.1fN | Der %5.1fN | roll %6.1f pitch %6.1f | %s | BUSY %s | BLE %s\n",
                fuerzaN(mL, A_L, B_L, VMAX_L), fuerzaN(mR, A_R, B_R, VMAX_R), r, p,
                NOM_DIR[dirDominante(r, p)],
                sonando() ? "sonando" : "libre", bleConectado ? "conectado" : "libre");
}

// ====================== SETUP / LOOP ======================
void setup() {
  pinMode(PIN_VIBRA_ANTIGUO, OUTPUT); digitalWrite(PIN_VIBRA_ANTIGUO, LOW);
  pinMode(PIN_BUSY, INPUT_PULLUP);
  Serial.begin(115200);

  led.begin(); led.setBrightness(BRILLO_LED); led.clear(); led.show();
  for (int i = 0; i < 3; i++) {                       // 3 destellos morados = arranque
    led.setPixelColor(0, led.Color(160, 0, 255)); led.show(); delay(150);   // sin PUNTO: no borra la caja negra
    led.setPixelColor(0, 0); led.show(); delay(150);
  }

  delay(1100);
  Serial.println("\n# ===== KOALA TERAPEUTICO v7.2.3 (NimBLE) =====");

  colaCmd = xQueueCreate(8, 128);
  prefs.begin("koala", false);
  cargar();

  esp_reset_reason_t motivo = esp_reset_reason();
  diagInicio((int)motivo);
  registrarCaida((int)motivo);
  Serial.printf("# Motivo del ultimo reinicio: %d%s\n", (int)motivo, motivo == ESP_RST_BROWNOUT ? " (BAJO VOLTAJE)" : "");

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_FSR_L, ADC_11db);
  analogSetPinAttenuation(PIN_FSR_R, ADC_11db);
  analogSetPinAttenuation(PIN_BAT, ADC_11db);
  medirBateria();
  Serial.printf("# BATERIA: %d %% (%.2f V)\n", batPct, batV);

  dfSerial.begin(9600, SERIAL_8N1, PIN_DF_RX, PIN_DF_TX);
  delay(1000);
  dfOK = df.begin(dfSerial, DF_CON_ACK, true);
  if (!dfOK) { delay(500); dfOK = df.begin(dfSerial, DF_CON_ACK, true); }
  if (dfOK) { delay(300); df.volume(VOLUMEN); }
  Serial.println(dfOK ? "# DFPlayer OK" : "# DFPlayer NO detectado");
  etapa(2);

  mpuOK = mpuIniciar();
  Serial.println(mpuOK ? "# MPU6050 OK" : "# MPU6050 NO detectado");
  mpuCalibrar();
  etapa(3);

  servo.setPeriodHertz(50);
  patasDetener();

  iniciarBLE();
  etapa(4);

  if (SONIDO_AL_ENCENDER) {
    reproducir(1);
    uint32_t t0 = millis();
    while (!audioTerminado() && millis() - t0 < MAX_AUDIO_MS) { ledUpdate(); delay(10); }
  }
  etapa(5);
  ayuda();
}

void loop() {
  char b[128];
  PUNTO(10);
  while (xQueueReceive(colaCmd, b, 0) == pdTRUE) procesar(String(b));
  PUNTO(11);
  if (Serial.available()) procesar(Serial.readStringUntil('\n'));

  actualizarEj();
  PUNTO(40);
  patasUpdate();
  ledUpdate();
  vigilarBLE();
  monitorVivo();

  static bool m10 = false, m60 = false;
  if (!m10 && millis() > 10000) { m10 = true; etapa(6); }
  if (!m60 && millis() > 60000) { m60 = true; etapa(7); }

  static uint32_t tBat = 0;
  if (estado == MENU && !patasActivas && !audioActivo && millis() - tBat >= 30000) {
    tBat = millis(); medirBateria();
    if (batV < BAT_BAJA_V) reportarBateria();
  }
}
// ===== FIN DEL CODIGO v7.2.3 =====
