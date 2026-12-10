/*
  KOALA TERAPÉUTICO – FIRMWARE v6.2 (NimBLE + agenda + alarma + diagnóstico)
  ===============================================================
  ESP32 NodeMCU-32S · Paquete esp32 3.3.x · NimBLE-Arduino 2.x
  (NO actualizar el paquete esp32 a 4.x: NimBLE deja de funcionar)

  CAMBIOS RESPECTO A v6.1
    - Diagnóstico sin laptop: guarda en memoria cada arranque con su motivo y la
      última etapa que alcanzó. Comandos DIAG (ver) y DIAG_OK (borrar).
    - Señal de "vivo": mientras nadie está conectado por Bluetooth, el LED da un
      destello AZUL cada 3 s. Si el destello se ve, el programa sigue funcionando.
    - Vigilancia del Bluetooth: si el anuncio (advertising) se detiene, lo reinicia.
    - Opción SONIDO_AL_ENCENDER para desactivar el audio de arranque.

  ETAPAS GUARDADAS
    1 inicio · 2 DFPlayer · 3 MPU · 4 BLE iniciado · 5 audio de arranque terminado
    6 loop funcionando 10 s · 7 loop funcionando 60 s

  MOTIVOS DE REINICIO (esp_reset_reason)
    1 encendido · 3 software · 4 fallo del programa (panic) · 5/6/7 watchdog
    9 bajo voltaje (brownout)

  CONEXIONES
    FSR izquierdo GPIO34 · FSR derecho GPIO35 (divisor 4,7 kΩ)
    MPU6050 SDA GPIO21 · SCL GPIO22 · Servo GPIO27
    DFPlayer TX->GPIO16 · RX<-GPIO17 · BUSY GPIO25
    Batería GPIO32 (100k/100k) · Vibrador GPIO26 · LED RGB GPIO13

  LIBRERÍAS: ESP32Servo · DFRobotDFPlayerMini · Adafruit NeoPixel · NimBLE-Arduino 2.x

  AUDIOS: 1 recordatorio · 2 presión bien · 3 insuficiente · 4 movimiento bien
  EJERCICIOS: 1 der · 2 izq · 3 ambos · 4 inclinar · 5 levantar/mover

  PROTOCOLO (igual que v6)
    App -> Koala: HOLA · TIME · SCHED · ESTADO · CFG · START · EJ · END · X · BAT · PEND · PEND_OK · ALARMA
    Koala -> App: HOLA · EJ,PREP/AHORA/LISTO · LIVE · RES · SESION · RECHAZO · ALARMA · BAT · OCUPADO · ERROR
    Solo Monitor Serie: DIAG · DIAG_OK · BROWN_OK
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
#include <sys/time.h>
#include <time.h>

// ====================== TIPOS ======================
enum Dir    { CENTRO, IZQUIERDA, DERECHA, ADELANTE, ATRAS };
enum Estado { MENU, PREPARACION, EVALUANDO, RESPUESTA };
struct Paso { int us; uint16_t ms; };

const char *FW = "koala-v6.2n";
const char *NOMBRE_BLE = "Koala";

// ====================== AJUSTES ======================
const int8_t POTENCIA_BLE_DBM   = -3;     // potencia de la radio BLE (dBm)
const bool   USAR_CARPETA_MP3   = false;  // true: /mp3/0001.mp3… · false: raíz por orden de copia
const bool   SONIDO_AL_ENCENDER = false;   // false: no suena el audio al encender
const bool   LED_VIVO           = true;   // destello azul cada 3 s sin conexión

// ====================== PINES ======================
const int PIN_FSR_L = 34, PIN_FSR_R = 35, PIN_SDA = 21, PIN_SCL = 22;
const int PIN_SERVO = 27, PIN_DF_RX = 16, PIN_DF_TX = 17, PIN_BUSY = 25;
const int PIN_BAT = 32, PIN_VIBRA = 26, PIN_LED = 13;

// ====================== EJERCICIOS ======================
const float    DEF_UMBRAL_N      = 2.5;
const uint32_t DEF_MANTENER_MS   = 2000;
const float    DEF_INCL_DEG      = 12.0;
const uint32_t DEF_INCL_MS       = 700;
const float    DEF_LEV_G         = 0.08;
const uint32_t DEF_LEV_MS        = 1500;
const uint32_t DEF_TIEMPO_MS     = 10000;
const float    RATIO_LADO        = 1.1;
const uint32_t TOLERANCIA_MS     = 300;
const float    UMBRAL_CENTRO_DEG = 7.0;
const float    GIRO_MOV_DPS      = 25.0;

// ====================== ALARMA ======================
const uint32_t ESPERA_ALARMA_MIN  = 15;
const uint32_t DURACION_ALARMA_MS = 10UL * 60 * 1000;
const uint32_t PAUSA_ALARMA_MS    = 5000;

// ====================== FSR ======================
const float VCC_MV = 3300.0, R_DIV_OHM = 4700.0, PISO_MV = 142.0;
const float A_L = 9.16216e-4, B_L = 1.89626, VMAX_L = 1569.9;
const float A_R = 0.181354,   B_R = 0.731621, VMAX_R = 2354.9;

// ====================== SERVO ======================
const int PARAR_US = 1500, GIRO_1_US = 1800, GIRO_2_US = 1300;
const uint16_t GIRO_MS = 220, PAUSA_CORTA_MS = 150, PAUSA_LADOS_MS = 200;

// ====================== AUDIO ======================
const int      VOLUMEN          = 30;
const uint32_t MAX_AUDIO_MS     = 15000;
const uint32_t ESPERA_INICIO_MS = 1000;
const uint32_t DUR_RESPALDO_MS[5] = {0, 3000, 3000, 3000, 4000};

// ====================== BATERÍA / LED ======================
const float FACTOR_BAT = 2.0, BAT_BAJA_V = 3.40, BAT_CRITICA_V = 3.30;
const int NUM_LEDS = 1; const uint8_t BRILLO_LED = 40;

// ====================== OBJETOS ======================
Servo servo;
DFRobotDFPlayerMini df;
HardwareSerial dfSerial(2);
Adafruit_NeoPixel led(NUM_LEDS, PIN_LED, NEO_GRB + NEO_KHZ800);
Preferences prefs;
bool dfOK = false, mpuOK = false;

// ====================== DIAGNÓSTICO ======================
// Guarda la etapa alcanzada en el arranque actual (sobrescribe el último elemento del historial)
String histDiag;
void etapa(int e) {
  int k = histDiag.lastIndexOf(':');
  if (k < 0) return;
  histDiag = histDiag.substring(0, k + 1) + String(e);
  prefs.putString("hist", histDiag);
}
void diagInicio(int motivo) {
  prefs.putUInt("arr", prefs.getUInt("arr", 0) + 1);
  histDiag = prefs.getString("hist", "");
  if (histDiag.length()) histDiag += ",";
  histDiag += String(motivo) + ":1";                 // motivo:etapa
  if (histDiag.length() > 120) histDiag = histDiag.substring(histDiag.indexOf(',', histDiag.length() - 120) + 1);
  prefs.putString("hist", histDiag);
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

// Si el anuncio se detuvo y nadie está conectado, lo vuelve a iniciar
void vigilarBLE() {
  static uint32_t t = 0;
  if (millis() - t < 5000) return;
  t = millis();
  if (pAdv && !bleConectado && !pAdv->isAdvertising()) {
    Serial.println("# Anuncio BLE detenido: reiniciando");
    pAdv->start();
  }
}

// ====================== HORA / AGENDA ======================
bool horaValida = false; int32_t tzMin = -300;
bool recKoala = true;
int16_t horario[7] = {-1, -1, -1, -1, -1, -1, -1};
uint8_t metaSemana = 3, hechasSemana = 0;
long semanaId = -1, diaHechoId = -1, alarmaDiaId = -1;
uint32_t pend[10]; uint8_t nPend = 0;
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
  prefs.putBool("rk", recKoala);
  prefs.putBytes("hor", horario, sizeof(horario));
  prefs.putUChar("meta", metaSemana); prefs.putUChar("hechas", hechasSemana);
  prefs.putLong("sem", semanaId); prefs.putLong("diaH", diaHechoId); prefs.putLong("alD", alarmaDiaId);
  prefs.putBytes("pend", pend, sizeof(pend)); prefs.putUChar("np", nPend);
}
void cargar() {
  recKoala = prefs.getBool("rk", true);
  if (prefs.getBytesLength("hor") == sizeof(horario)) prefs.getBytes("hor", horario, sizeof(horario));
  metaSemana = prefs.getUChar("meta", 3); hechasSemana = prefs.getUChar("hechas", 0);
  semanaId = prefs.getLong("sem", -1); diaHechoId = prefs.getLong("diaH", -1); alarmaDiaId = prefs.getLong("alD", -1);
  if (prefs.getBytesLength("pend") == sizeof(pend)) prefs.getBytes("pend", pend, sizeof(pend));
  nPend = prefs.getUChar("np", 0);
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

// ====================== BATERÍA + LED ======================
float batV = 4.2; int batPct = 100;
uint32_t colorLed = 0; bool ledParpadeo = false, ledOn = true; uint32_t tLed = 0;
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
void ledPintar(uint32_t c) { for (int i = 0; i < NUM_LEDS; i++) led.setPixelColor(i, c); led.show(); }
void ledSegunBateria() {
  ledParpadeo = bateriaCritica();
  colorLed = ledParpadeo ? led.Color(255, 0, 0) : batPct > 50 ? led.Color(0, 255, 0)
           : batPct >= 20 ? led.Color(255, 160, 0) : led.Color(255, 0, 0);
  ledOn = true; tLed = millis(); ledPintar(colorLed);
}
void ledUpdate() {
  // Destello azul de "vivo" cada 3 s mientras nadie está conectado
  static uint32_t tVivo = 0; static bool enVivo = false;
  if (LED_VIVO && !bleConectado) {
    if (!enVivo && millis() - tVivo >= 3000) { enVivo = true; tVivo = millis(); ledPintar(led.Color(0, 0, 255)); return; }
    if (enVivo && millis() - tVivo >= 120)   { enVivo = false; ledPintar(ledOn ? colorLed : 0); }
  }
  if (!ledParpadeo || millis() - tLed < 500) return;
  tLed = millis(); ledOn = !ledOn; if (!enVivo) ledPintar(ledOn ? colorLed : 0);
}
void medirBateria() { batV = leerBateriaV(); batPct = porcentaje(batV); ledSegunBateria(); }
void reportarBateria() {
  medirBateria();
  evento("BAT," + String(batPct) + "," + String(batV, 2));
  if (batV < BAT_CRITICA_V) Serial.println("# Bateria CRITICA: actuadores bloqueados");
  else if (batV < BAT_BAJA_V) Serial.println("# Bateria baja: cargar pronto");
}

// ====================== VIBRADOR ======================
const uint16_t PAT_AVISO[]  = {150, 150, 150, 0};
const uint16_t PAT_PRUEBA[] = {600, 0};
const uint16_t PAT_FALLO[]  = {120, 120, 120, 120, 120, 0};
const uint16_t *vibPat = nullptr; int vibIdx = 0; uint32_t vibT0 = 0;
void vibraSet(bool on) { digitalWrite(PIN_VIBRA, on ? HIGH : LOW); }
void vibrar(const uint16_t *p) { if (bateriaCritica()) return; vibPat = p; vibIdx = 0; vibT0 = millis(); vibraSet(true); }
void vibraContinua() { if (bateriaCritica()) return; vibPat = nullptr; vibraSet(true); }
void vibraStop() { vibPat = nullptr; vibraSet(false); }
void vibraUpdate() {
  if (!vibPat || millis() - vibT0 < vibPat[vibIdx]) return;
  vibIdx++; vibT0 = millis();
  if (vibPat[vibIdx] == 0) { vibraStop(); return; }
  vibraSet(vibIdx % 2 == 0);
}

// ====================== AUDIO ======================
bool audioActivo = false, audioEmpezo = false, sinBusy = false;
uint32_t audioT0 = 0; int pistaActual = 0;
bool sonando() { return digitalRead(PIN_BUSY) == LOW; }
void reproducir(int n) {
  if (!dfOK) { Serial.printf("# (sin DFPlayer) sonido %02d\n", n); audioActivo = false; return; }
  if (USAR_CARPETA_MP3) df.playMp3Folder(n); else df.play(n);
  pistaActual = n;
  audioActivo = true; audioEmpezo = false; sinBusy = false; audioT0 = millis();
}
bool audioTerminado() {
  if (!audioActivo) return true;
  uint32_t t = millis() - audioT0;
  if (sinBusy) { if (t >= DUR_RESPALDO_MS[pistaActual]) { audioActivo = false; return true; } return false; }
  if (!audioEmpezo) {
    if (sonando()) audioEmpezo = true;
    else if (t > ESPERA_INICIO_MS) { sinBusy = true; Serial.println("# Aviso: BUSY no responde, uso tiempo fijo"); }
    return false;
  }
  if (!sonando() || t > MAX_AUDIO_MS) { audioActivo = false; return true; }
  return false;
}
void audioStop() { if (dfOK) df.stop(); audioActivo = false; }

// ====================== PATAS ======================
const Paso SEC[] = {
  {GIRO_1_US, GIRO_MS}, {PARAR_US, PAUSA_CORTA_MS}, {GIRO_2_US, GIRO_MS}, {PARAR_US, PAUSA_LADOS_MS},
  {GIRO_2_US, GIRO_MS}, {PARAR_US, PAUSA_CORTA_MS}, {GIRO_1_US, GIRO_MS}, {PARAR_US, PAUSA_LADOS_MS}};
const int N_PASOS = sizeof(SEC) / sizeof(SEC[0]);
bool patasActivas = false, patasUnCiclo = false; int pasoIdx = 0; uint32_t pasoT0 = 0;
void patasIniciar(bool unCiclo) {
  if (bateriaCritica()) return;
  if (!servo.attached()) servo.attach(PIN_SERVO, 500, 2500);
  patasActivas = true; patasUnCiclo = unCiclo; pasoIdx = 0; pasoT0 = millis();
  servo.writeMicroseconds(SEC[0].us);
}
void patasDetener() {
  patasActivas = false;
  if (servo.attached()) { servo.writeMicroseconds(PARAR_US); delay(30); servo.detach(); }
}
void patasUpdate() {
  if (!patasActivas || millis() - pasoT0 < SEC[pasoIdx].ms) return;
  if (++pasoIdx >= N_PASOS) { if (patasUnCiclo) { patasDetener(); return; } pasoIdx = 0; }
  pasoT0 = millis(); servo.writeMicroseconds(SEC[pasoIdx].us);
}

// ====================== MPU6050 ======================
const uint8_t MPU = 0x68;
float refRoll = 0, refPitch = 0, gbx = 0, gby = 0, gbz = 0;
float gRef = 1.0;
void mpuW(uint8_t r, uint8_t v) { Wire.beginTransmission(MPU); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
bool mpuLeer(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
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
bool mpuIniciar() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setTimeOut(50);
  Wire.beginTransmission(MPU);
  if (Wire.endTransmission() != 0) return false;
  mpuW(0x6B, 0x00); mpuW(0x1C, 0x08); mpuW(0x1B, 0x08); mpuW(0x1A, 0x04);
  delay(100); return true;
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
Dir dirActual = CENTRO;
Dir clasificar(float umbral) {
  float r, p; angulos(r, p);
  if (dirActual == CENTRO) {
    if (fabs(p) >= fabs(r) && fabs(p) > umbral) dirActual = (p > 0) ? IZQUIERDA : DERECHA;
    else if (fabs(r) > umbral)                  dirActual = (r < 0) ? ADELANTE : ATRAS;
  } else if (fabs(r) < UMBRAL_CENTRO_DEG && fabs(p) < UMBRAL_CENTRO_DEG) dirActual = CENTRO;
  return dirActual;
}

// ====================== ALARMA ======================
bool alarmaActiva = false, alarmaPrueba = false, alarmaEsperando = false;
uint32_t alarmaT0 = 0, alarmaPausaT0 = 0;
void alarmaIniciar(bool prueba) {
  alarmaActiva = true; alarmaPrueba = prueba; alarmaEsperando = false; alarmaT0 = millis();
  reproducir(1);
  evento("ALARMA,INICIO");
}
void alarmaDetener(bool atendida) {
  if (!alarmaActiva) return;
  alarmaActiva = false; audioStop();
  if (alarmaPrueba) return;
  alarmaDiaId = diaActual();
  if (atendida) evento("ALARMA,ATENDIDA");
  else {
    uint32_t ep = (uint32_t)time(nullptr);
    if (nPend < 10) pend[nPend++] = ep;
    evento("ALARMA,NO_ATENDIDA," + String(ep));
  }
  guardar();
}
void alarmaUpdate() {
  if (!alarmaActiva) return;
  if (millis() - alarmaT0 >= DURACION_ALARMA_MS) { alarmaDetener(false); return; }
  if (!alarmaEsperando) { if (audioTerminado()) { alarmaEsperando = true; alarmaPausaT0 = millis(); } }
  else if (millis() - alarmaPausaT0 >= PAUSA_ALARMA_MS) { reproducir(1); alarmaEsperando = false; }
}
void revisarAgenda() {
  if (!horaValida || !recKoala || alarmaActiva || sesionActiva) return;
  actualizarSemana();
  struct tm t; ahoraLocal(t);
  long dia = diaActual();
  int prog = horario[t.tm_wday];
  if (prog < 0 || alarmaDiaId == dia || diaHechoId == dia || hechasSemana >= metaSemana) return;
  int m = t.tm_hour * 60 + t.tm_min;
  int ini = prog + ESPERA_ALARMA_MIN;
  if (m >= ini && m < ini + (int)(DURACION_ALARMA_MS / 60000)) alarmaIniciar(false);
}

// ====================== EJERCICIOS ======================
Estado estado = MENU;
int ej = 0; float metaEj = 0; uint32_t mantenerEj = 0, tiempoEj = 0;
uint32_t tEstado = 0, tLect = 0, tCumple = 0, tUltOk = 0, tLive = 0, tPrevLev = 0;
bool cumpliendo = false, salioCentro = false;
float picoL = 0, picoR = 0, mejorMant = 0, angMax = 0, picoG = 0;
uint32_t activoMs = 0;
Dir dirMant = CENTRO;
bool monitor = false; int pistaPrueba = 0;
float axPrev = 0, ayPrev = 0, azPrev = 0;
bool primeraLev = true;

bool esPresion(int e) { return e >= 1 && e <= 3; }

void iniciarEj(int tipo, float meta, uint32_t mant, uint32_t tiempo) {
  medirBateria();
  if (bateriaCritica()) { evento("ERROR,BATERIA"); return; }
  if (tipo < 1 || tipo > 5) { evento("ERROR,TIPO"); return; }
  if (alarmaActiva) alarmaDetener(true);
  ej = tipo;
  metaEj     = meta   > 0 ? meta   : (esPresion(tipo) ? DEF_UMBRAL_N : tipo == 4 ? DEF_INCL_DEG : DEF_LEV_G);
  mantenerEj = mant   > 0 ? mant   : (esPresion(tipo) ? DEF_MANTENER_MS : tipo == 4 ? DEF_INCL_MS : DEF_LEV_MS);
  tiempoEj   = tiempo > 0 ? tiempo : DEF_TIEMPO_MS;
  cumpliendo = false; picoL = picoR = mejorMant = angMax = picoG = 0; activoMs = 0;
  dirActual = CENTRO; salioCentro = false; primeraLev = true;
  estado = PREPARACION; tEstado = millis();
  evento("EJ,PREP," + String(tipo));
  if (esPresion(tipo)) vibrar(PAT_AVISO);
}

void terminar(bool ok) {
  estado = RESPUESTA; tEstado = millis();
  String r = "RES," + String(ej) + "," + String(ok ? 1 : 0) + ",";
  if (esPresion(ej)) r += String(picoL, 1) + "," + String(picoR, 1) + "," + String((uint32_t)mejorMant);
  else if (ej == 4)  r += String(angMax, 1) + "," + NOM_DIR[dirMant] + "," + String((uint32_t)mejorMant);
  else               r += String(picoG, 2) + "," + String(activoMs) + "," + String(angMax, 1);
  evento(r);
  if (ok) {
    if (esPresion(ej)) { reproducir(2); vibraContinua(); }
    else               { reproducir(4); patasIniciar(false); }
  } else {
    reproducir(3);
    if (esPresion(ej)) vibrar(PAT_FALLO);
  }
}

void evaluarPresion() {
  float fL = fuerzaL(), fR = fuerzaR();
  picoL = max(picoL, fL); picoR = max(picoR, fR);
  bool ok = false;
  if (ej == 1) ok = fR >= metaEj && fR >= RATIO_LADO * fL;
  if (ej == 2) ok = fL >= metaEj && fL >= RATIO_LADO * fR;
  if (ej == 3) ok = fL >= metaEj && fR >= metaEj;
  if (ok) { if (!cumpliendo) { cumpliendo = true; tCumple = millis(); } tUltOk = millis(); }
  else if (cumpliendo && millis() - tUltOk > TOLERANCIA_MS) cumpliendo = false;
  if (cumpliendo) mejorMant = max(mejorMant, (float)(millis() - tCumple));
  if (millis() - tLive >= 200) { tLive = millis(); evento("LIVE," + String(fL, 1) + "," + String(fR, 1)); }
  if (cumpliendo && millis() - tCumple >= mantenerEj) terminar(true);
}

void evaluarInclinar() {
  float r, p; angulos(r, p);
  angMax = max(angMax, max(fabs(r), fabs(p)));
  if (millis() - tLive >= 200) { tLive = millis(); evento("LIVE," + String(r, 1) + "," + String(p, 1)); }
  Dir d = clasificar(metaEj);
  if (d == CENTRO) { salioCentro = true; cumpliendo = false; return; }
  if (!salioCentro) return;
  if (!cumpliendo || d != dirMant) { cumpliendo = true; tCumple = millis(); dirMant = d; }
  mejorMant = max(mejorMant, (float)(millis() - tCumple));
  if (millis() - tCumple >= mantenerEj) terminar(true);
}

void evaluarLevantar() {
  float ax, ay, az, gx, gy, gz;
  if (!mpuLeer(ax, ay, az, gx, gy, gz)) return;
  uint32_t ahora = millis();
  if (primeraLev) { axPrev = ax; ayPrev = ay; azPrev = az; tPrevLev = ahora; primeraLev = false; return; }
  float mov    = fabs(sqrt(ax * ax + ay * ay + az * az) - gRef);
  float cambio = sqrt(sq(ax - axPrev) + sq(ay - ayPrev) + sq(az - azPrev));
  axPrev = ax; ayPrev = ay; azPrev = az;
  float giro = sqrt(sq(gx - gbx) + sq(gy - gby) + sq(gz - gbz));
  float r, p; angDesdeAcc(ax, ay, az, r, p); r -= refRoll; p -= refPitch;
  angMax = max(angMax, max(fabs(r), fabs(p)));
  picoG  = max(picoG, max(mov, cambio));
  if (mov >= metaEj || cambio >= metaEj || giro >= GIRO_MOV_DPS) activoMs += ahora - tPrevLev;
  tPrevLev = ahora;
  if (ahora - tLive >= 200) {
    tLive = ahora;
    evento("LIVE," + String(max(mov, cambio), 2) + "," + String(activoMs) + "," + String(giro, 0));
  }
  if (activoMs >= mantenerEj) terminar(true);
}

void actualizarEj() {
  switch (estado) {
    case MENU: break;
    case PREPARACION:
      if (millis() - tEstado >= 1500) { estado = EVALUANDO; tEstado = millis(); tLect = 0; tPrevLev = millis(); evento("EJ,AHORA"); }
      break;
    case EVALUANDO:
      if (millis() - tLect >= 75) {
        tLect = millis();
        if (esPresion(ej)) evaluarPresion(); else if (ej == 4) evaluarInclinar(); else evaluarLevantar();
      }
      if (estado == EVALUANDO && millis() - tEstado >= tiempoEj) terminar(false);
      break;
    case RESPUESTA:
      if (audioTerminado()) { patasDetener(); vibraStop(); estado = MENU; ej = 0; evento("EJ,LISTO"); }
      break;
  }
}

void cancelarTodo() {
  if (alarmaActiva) { alarmaActiva = false; audioStop(); }
  audioStop(); patasDetener(); vibraStop();
  estado = MENU; ej = 0;
  evento("CANCELADO");
}

// ====================== ÓRDENES ======================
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

void enviarCfg() {
  String s = "CFG," + String(recKoala ? 1 : 0);
  for (int i = 0; i < 7; i++) s += "," + String(horario[i]);
  s += "," + String(metaSemana) + "," + String(hechasSemana) + "," + String(hechaHoy() ? 1 : 0);
  evento(s);
}

void ayuda() {
  Serial.println("# Ordenes: HOLA TIME SCHED ESTADO CFG START EJ END X BAT PEND PEND_OK ALARMA");
  Serial.println("# Diagnostico: DIAG · DIAG_OK · BROWN_OK");
  Serial.println("# Atajos: 1-5 ejercicio · t monitor · b bateria · v vibrador · s patas · a audio · l LED · x cancelar");
}

void procesar(String c) {
  c.trim();
  if (!c.length()) return;

  if (c.length() == 1) {
    char k = tolower(c.charAt(0));
    if (k == 'x') { cancelarTodo(); return; }
    if (estado != MENU) { evento("OCUPADO"); return; }
    if (k >= '1' && k <= '5') { iniciarEj(k - '0', 0, 0, 0); return; }
    switch (k) {
      case 't': monitor = !monitor; Serial.printf("# Monitor: %s\n", monitor ? "ON" : "OFF"); return;
      case 'b': reportarBateria(); return;
      case 'v': vibrar(PAT_PRUEBA); return;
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
  if (cmd == "BROWN_OK") { prefs.putUInt("brown", 0); Serial.println("# Contador de bajo voltaje en 0"); return; }
  if (cmd == "DIAG") {
    Serial.printf("# Arranques: %lu | bajo voltaje: %lu\n",
                  (unsigned long)prefs.getUInt("arr", 0), (unsigned long)prefs.getUInt("brown", 0));
    Serial.printf("# Historial (motivo:etapa): %s\n", prefs.getString("hist", "").c_str());
    return;
  }
  if (cmd == "DIAG_OK") {
    prefs.putUInt("arr", 0); prefs.putUInt("brown", 0); prefs.putString("hist", "");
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
  else if (cmd == "SCHED" && n >= 9) {
    recKoala = p[1].toInt() == 1;
    for (int i = 0; i < 7; i++) horario[i] = constrain(p[2 + i].toInt(), -1, 1439);
    guardar(); evento("OK,SCHED");
  }
  else if (cmd == "ESTADO" && n >= 4) {
    metaSemana = p[1].toInt(); hechasSemana = p[2].toInt();
    semanaId = semanaActual();
    if (p[3].toInt() == 1) diaHechoId = diaActual();
    else if (hechaHoy()) diaHechoId = -1;
    guardar(); evento("OK,ESTADO");
  }
  else if (cmd == "CFG") enviarCfg();
  else if (cmd == "START") {
    if (alarmaActiva) alarmaDetener(true);
    actualizarSemana();
    if (hechaHoy())                 { evento("RECHAZO,YA_HOY"); return; }
    if (hechasSemana >= metaSemana) { evento("RECHAZO,SEMANA"); return; }
    alarmaDiaId = diaActual(); guardar();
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
    iniciarEj(p[1].toInt(), n >= 3 ? p[2].toFloat() : 0,
              n >= 4 ? strtoul(p[3].c_str(), nullptr, 10) : 0,
              n >= 5 ? strtoul(p[4].c_str(), nullptr, 10) : 0);
  }
  else if (cmd == "PEND") {
    for (int i = 0; i < nPend; i++) evento("ALARMA,NO_ATENDIDA," + String(pend[i]));
    evento("PEND,FIN," + String(nPend));
  }
  else if (cmd == "PEND_OK") { nPend = 0; guardar(); evento("OK,PEND"); }
  else if (cmd == "ALARMA") alarmaIniciar(true);
  else evento("ERROR,ORDEN");
}

void monitorVivo() {
  static uint32_t t = 0;
  if (!monitor || millis() - t < 300) return;
  t = millis();
  float mL = leerMV(PIN_FSR_L), mR = leerMV(PIN_FSR_R), r, p; angulos(r, p);
  struct tm tt; bool h = ahoraLocal(tt);
  Serial.printf("Izq %5.1fN | Der %5.1fN | roll %6.1f pitch %6.1f | BUSY %s | BLE %s%s | %s %02d:%02d\n",
                fuerzaN(mL, A_L, B_L, VMAX_L), fuerzaN(mR, A_R, B_R, VMAX_R), r, p,
                sonando() ? "sonando" : "libre", bleConectado ? "conectado" : "libre",
                (pAdv && pAdv->isAdvertising()) ? " (anunciando)" : "",
                h ? "hora" : "sin hora", h ? tt.tm_hour : 0, h ? tt.tm_min : 0);
}

// ====================== SETUP / LOOP ======================
void setup() {
  pinMode(PIN_VIBRA, OUTPUT); vibraSet(false);
  pinMode(PIN_BUSY, INPUT_PULLUP);
  Serial.begin(115200);
  delay(2000);
  Serial.println("\n# ===== KOALA TERAPEUTICO v6.2 (NimBLE) =====");

  colaCmd = xQueueCreate(8, 128);
  prefs.begin("koala", false);
  cargar();

  // Diagnóstico de arranque
  esp_reset_reason_t motivo = esp_reset_reason();
  uint32_t nBrown = prefs.getUInt("brown", 0);
  if (motivo == ESP_RST_BROWNOUT) prefs.putUInt("brown", ++nBrown);
  diagInicio((int)motivo);
  Serial.printf("# Motivo del ultimo reinicio: %d%s\n", (int)motivo, motivo == ESP_RST_BROWNOUT ? " (BAJO VOLTAJE)" : "");

  led.begin(); led.setBrightness(BRILLO_LED); led.clear(); led.show();
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_FSR_L, ADC_11db);
  analogSetPinAttenuation(PIN_FSR_R, ADC_11db);
  analogSetPinAttenuation(PIN_BAT, ADC_11db);
  medirBateria();
  Serial.printf("# BATERIA: %d %% (%.2f V)\n", batPct, batV);

  dfSerial.begin(9600, SERIAL_8N1, PIN_DF_RX, PIN_DF_TX);
  delay(1000);
  dfOK = df.begin(dfSerial, true, true);
  if (!dfOK) { delay(500); dfOK = df.begin(dfSerial, false, true); }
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
  while (xQueueReceive(colaCmd, b, 0) == pdTRUE) procesar(String(b));
  if (Serial.available()) procesar(Serial.readStringUntil('\n'));

  actualizarEj();
  alarmaUpdate();
  patasUpdate();
  vibraUpdate();
  ledUpdate();
  vigilarBLE();
  monitorVivo();

  // Marcas de diagnóstico: el loop siguió funcionando 10 s y 60 s
  static bool m10 = false, m60 = false;
  if (!m10 && millis() > 10000) { m10 = true; etapa(6); }
  if (!m60 && millis() > 60000) { m60 = true; etapa(7); }

  static uint32_t tAg = 0, tBat = 0;
  if (estado == MENU && millis() - tAg >= 5000) { tAg = millis(); revisarAgenda(); }
  if (estado == MENU && !patasActivas && !alarmaActiva && millis() - tBat >= 30000) {
    tBat = millis(); medirBateria();
    if (batV < BAT_BAJA_V) reportarBateria();
  }
}
