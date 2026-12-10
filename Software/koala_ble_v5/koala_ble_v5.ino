/*
  KOALA TERAPÉUTICO – FIRMWARE v5 (BLE + agenda + alarma)
  ===============================================================
  ESP32 NodeMCU-32S

  CONEXIONES
    FSR izquierdo .......... GPIO34 (divisor 4,7 kΩ)
    FSR derecho ............ GPIO35 (divisor 4,7 kΩ)
    MPU6050 ................ SDA GPIO21 · SCL GPIO22
    Servo MG90S (continuo) . GPIO27
    DFPlayer Mini .......... TX módulo -> GPIO16 · RX módulo <- GPIO17 (1 kΩ)
    DFPlayer BUSY .......... GPIO25 (resistencia en serie; LOW = sonando)
    Batería ................ GPIO32 (divisor 100 kΩ / 100 kΩ)
    Motor vibrador ......... GPIO26 -> MOSFET IRL540
    LED RGB ................ DIN -> GPIO13

  LIBRERÍAS: ESP32Servo · DFRobotDFPlayerMini · Adafruit NeoPixel
             (BLE y Preferences vienen con el núcleo ESP32)
  Si al compilar sale "Sketch too big": Herramientas > Partition Scheme > "Huge APP".

  microSD (raíz): 01 recordatorio · 02 presión bien · 03 insuficiente · 04 movimiento bien

  RESPUESTA DEL KOALA (igual que antes)
    Presión bien   -> 02 + vibración mientras suena
    Movimiento bien-> 04 + patas mientras suena
    Insuficiente   -> 03 (+ 5 pulsos de vibración solo en presión)

  TIPOS DE EJERCICIO
    1 presión derecha · 2 presión izquierda · 3 presión ambos
    4 inclinar el peluche · 5 levantar / mover el peluche

  ALARMA DEL KOALA
    Hora programada + 15 min sin iniciar sesión -> suena 01 (se repite) hasta 10 min.
    Si nadie inicia sesión -> deja de sonar y registra ALARMA,NO_ATENDIDA.
    No suena si ya hizo la sesión hoy o si ya cumplió las sesiones de la semana.

  ---------------------------------------------------------------
  PROTOCOLO (texto, una orden por línea; igual por BLE o Monitor Serie)
  BLE: servicio tipo "UART" (Nordic). Escribir en ...0002, recibir de ...0003.
       Los mensajes del koala terminan en '\n' (pueden llegar en trozos de 20 bytes).

  App -> Koala
    HOLA                               estado general
    TIME,<epoch_utc>,<tz_min>          fija la hora (Perú: tz_min = -300)
    SCHED,<koala 0/1>,<dom>,<lun>,<mar>,<mie>,<jue>,<vie>,<sab>
                                       minutos del día del recordatorio (-1 = sin recordatorio)
                                       ej: SCHED,1,-1,600,-1,600,-1,930,-1  (lun 10:00, mié 10:00, vie 15:30)
    ESTADO,<meta_semana>,<hechas_semana>,<hecha_hoy 0/1>
    CFG                                devuelve la configuración guardada
    START                              inicia sesión (apaga la alarma)
    EJ,<tipo>[,<meta>,<mantener_ms>,<tiempo_ms>]
                                       presión: meta en N · inclinar: meta en grados
                                       levantar: meta en g de movimiento
    END                                termina la sesión (cuenta para el día y la semana)
    X                                  cancela lo que esté haciendo
    BAT                                batería
    PEND / PEND_OK                     alarmas no atendidas guardadas / borrarlas
    ALARMA                             prueba la alarma ahora (no registra nada)

  Koala -> App
    HOLA,<fw>,<bat%>,<batV>,<hora_ok>,<hechas>,<meta>,<hecha_hoy>
    EJ,PREP,<tipo> · EJ,AHORA · EJ,LISTO
    LIVE,...                           datos en vivo (5 por segundo)
      presión:  LIVE,<fIzq_N>,<fDer_N>
      inclinar: LIVE,<roll>,<pitch>
      levantar: LIVE,<mov_g>,<activo_ms>
    RES,<tipo>,<ok 0/1>,...
      presión:  RES,t,ok,<picoIzq_N>,<picoDer_N>,<mantenido_ms>
      inclinar: RES,4,ok,<angulo_max>,<direccion>,<mantenido_ms>
      levantar: RES,5,ok,<pico_g>,<activo_ms>,<angulo_max>
    SESION,INICIO · SESION,FIN,<hechas>,<meta> · RECHAZO,YA_HOY · RECHAZO,SEMANA
    ALARMA,INICIO · ALARMA,ATENDIDA · ALARMA,NO_ATENDIDA,<epoch>
    BAT,<bat%>,<batV> · OCUPADO · ERROR,<motivo>

  Atajos del Monitor Serie: 1–5 ejercicio con valores por defecto ·
    t monitor · b batería · v vibrador · s patas · a audio · l LED · x cancelar · m ayuda
*/

#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <DFRobotDFPlayerMini.h>
#include <Adafruit_NeoPixel.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>
#include <sys/time.h>
#include <time.h>

// ====================== TIPOS ======================
enum Dir    { CENTRO, IZQUIERDA, DERECHA, ADELANTE, ATRAS };
enum Estado { MENU, PREPARACION, EVALUANDO, RESPUESTA };
struct Paso { int us; uint16_t ms; };

const char *FW = "koala-v5";
const char *NOMBRE_BLE = "Koala";

// ====================== PINES ======================
const int PIN_FSR_L = 34, PIN_FSR_R = 35, PIN_SDA = 21, PIN_SCL = 22;
const int PIN_SERVO = 27, PIN_DF_RX = 16, PIN_DF_TX = 17, PIN_BUSY = 25;
const int PIN_BAT = 32, PIN_VIBRA = 26, PIN_LED = 13;

// ====================== EJERCICIOS (valores por defecto) ======================
const float    DEF_UMBRAL_N      = 2.5;    // presión
const uint32_t DEF_MANTENER_MS   = 2000;
const float    DEF_INCL_DEG      = 12.0;   // inclinar
const uint32_t DEF_INCL_MS       = 700;
const float    DEF_LEV_G         = 0.15;   // levantar: movimiento mínimo (g)
const uint32_t DEF_LEV_MS        = 1500;   //           tiempo de movimiento acumulado
const uint32_t DEF_TIEMPO_MS     = 10000;  // tiempo máximo por intento
const float    RATIO_LADO        = 1.1;
const uint32_t TOLERANCIA_MS     = 300;    // caídas breves permitidas al mantener
const float    UMBRAL_CENTRO_DEG = 7.0;
const float    GIRO_MOV_DPS      = 60.0;   // giro que también cuenta como movimiento

// ====================== ALARMA ======================
const uint32_t ESPERA_ALARMA_MIN  = 15;    // minutos después de la hora programada
const uint32_t DURACION_ALARMA_MS = 10UL * 60 * 1000;
const uint32_t PAUSA_ALARMA_MS    = 5000;  // pausa entre repeticiones del sonido 01
const bool     SONIDO_AL_ENCENDER = true;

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
const uint32_t DUR_RESPALDO_MS[5] = {0, 3000, 3000, 3000, 4000};  // si BUSY falla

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

// ====================== BLE ======================
#define SVC_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CMD_UUID "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define EVT_UUID "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
BLECharacteristic *pEvt = nullptr;
volatile bool bleConectado = false;
QueueHandle_t colaCmd;
String rxBuf;

void encolar(String s) {
  s.trim();
  if (!s.length()) return;
  char b[128]; strncpy(b, s.c_str(), 127); b[127] = 0;
  xQueueSend(colaCmd, b, 0);
}
class SrvCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s)    { bleConectado = true; }
  void onDisconnect(BLEServer *s) { bleConectado = false; BLEDevice::startAdvertising(); }
};
class CmdCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) {
    String v = String(c->getValue().c_str());
    rxBuf += v;
    int k;
    while ((k = rxBuf.indexOf('\n')) >= 0) { encolar(rxBuf.substring(0, k)); rxBuf = rxBuf.substring(k + 1); }
    if (rxBuf.length() && v.length() < 20) { encolar(rxBuf); rxBuf = ""; }   // orden sin '\n'
    if (rxBuf.length() > 200) rxBuf = "";
  }
};

// Envía un evento por Serial y BLE (en trozos de 20 bytes, terminado en '\n')
void evento(const String &s) {
  Serial.println("EVT " + s);
  if (!bleConectado || !pEvt) return;
  String m = s + "\n";
  for (int i = 0; i < (int)m.length(); i += 20) {
    String p = m.substring(i, min((int)m.length(), i + 20));
    pEvt->setValue((uint8_t *)p.c_str(), p.length());
    pEvt->notify();
    delay(4);
  }
}

// ====================== HORA / AGENDA (guardada en memoria) ======================
bool horaValida = false; int32_t tzMin = -300;
bool recKoala = true;
int16_t horario[7] = {-1, -1, -1, -1, -1, -1, -1};   // 0 = domingo ... 6 = sábado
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
  return diaActual() - ((t.tm_wday + 6) % 7);          // semana de lunes a domingo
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
  if (v <= tv[0]) return 0; if (v >= tv[9]) return 100;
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
  if (!ledParpadeo || millis() - tLed < 500) return;
  tLed = millis(); ledOn = !ledOn; ledPintar(ledOn ? colorLed : 0);
}
void medirBateria() { batV = leerBateriaV(); batPct = porcentaje(batV); ledSegunBateria(); }
void reportarBateria() {
  medirBateria();
  evento("BAT," + String(batPct) + "," + String(batV, 2));
  if (batV < BAT_CRITICA_V) Serial.println("# Bateria CRITICA: actuadores bloqueados");
  else if (batV < BAT_BAJA_V) Serial.println("# Bateria baja: cargar pronto");
}

// ====================== VIBRADOR ======================
const uint16_t PAT_AVISO[] = {150, 150, 150, 0};
const uint16_t PAT_PRUEBA[] = {600, 0};
const uint16_t PAT_FALLO[] = {120, 120, 120, 120, 120, 0};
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

// ====================== AUDIO (BUSY + respaldo por tiempo) ======================
bool audioActivo = false, audioEmpezo = false, sinBusy = false;
uint32_t audioT0 = 0; int pistaActual = 0;
bool sonando() { return digitalRead(PIN_BUSY) == LOW; }
void reproducir(int n) {
  if (!dfOK) { Serial.printf("# (sin DFPlayer) sonido %02d\n", n); audioActivo = false; return; }
  df.play(n); pistaActual = n;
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
void mpuW(uint8_t r, uint8_t v) { Wire.beginTransmission(MPU); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
bool mpuLeer(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) { int16_t h = Wire.read(); v[i] = (h << 8) | Wire.read(); }
  ax = v[0] / 8192.0; ay = v[1] / 8192.0; az = v[2] / 8192.0;   // ±4 g
  gx = v[4] / 65.5;   gy = v[5] / 65.5;   gz = v[6] / 65.5;     // ±500 °/s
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
  Wire.beginTransmission(MPU);
  if (Wire.endTransmission() != 0) return false;
  mpuW(0x6B, 0x00); mpuW(0x1C, 0x08); mpuW(0x1B, 0x08); mpuW(0x1A, 0x04);
  delay(100); return true;
}
void mpuCalibrar() {
  if (!mpuOK) { Serial.println("# MPU6050 no detectado"); return; }
  Serial.println("# Calibrando MPU6050: deja el koala quieto...");
  delay(1000);
  double sr = 0, sp = 0, sx = 0, sy = 0, sz = 0; float ax, ay, az, gx, gy, gz, r, p; int n = 0;
  for (int i = 0; i < 500; i++) {
    if (mpuLeer(ax, ay, az, gx, gy, gz)) { angDesdeAcc(ax, ay, az, r, p); sr += r; sp += p; sx += gx; sy += gy; sz += gz; n++; }
    delay(5);
  }
  if (n) { refRoll = sr / n; refPitch = sp / n; gbx = sx / n; gby = sy / n; gbz = sz / n; }
  Serial.println("# MPU6050 calibrado");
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
  dirActual = CENTRO; salioCentro = false;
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
    if (esPresion(ej)) { reproducir(2); vibraContinua(); }   // presión: 02 + vibración
    else               { reproducir(4); patasIniciar(false); } // movimiento: 04 + patas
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
  float mov = fabs(sqrt(ax * ax + ay * ay + az * az) - 1.0);
  float giro = sqrt(sq(gx - gbx) + sq(gy - gby) + sq(gz - gbz));
  float r, p; angDesdeAcc(ax, ay, az, r, p); r -= refRoll; p -= refPitch;
  angMax = max(angMax, max(fabs(r), fabs(p)));
  picoG = max(picoG, mov);
  uint32_t ahora = millis();
  if (mov >= metaEj || giro >= GIRO_MOV_DPS) activoMs += ahora - tPrevLev;
  tPrevLev = ahora;
  if (ahora - tLive >= 200) { tLive = ahora; evento("LIVE," + String(mov, 2) + "," + String(activoMs)); }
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
  Serial.println("# Atajos: 1-5 ejercicio · t monitor · b bateria · v vibrador · s patas · a audio · l LED · x cancelar");
}

void procesar(String c) {
  c.trim();
  if (!c.length()) return;

  // ---- Atajos de una letra (Monitor Serie) ----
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
    if (hechaHoy())                   { evento("RECHAZO,YA_HOY"); return; }
    if (hechasSemana >= metaSemana)   { evento("RECHAZO,SEMANA"); return; }
    alarmaDiaId = diaActual(); guardar();          // ya no suena hoy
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
  Serial.printf("Izq %5.1fN | Der %5.1fN | roll %6.1f pitch %6.1f | BUSY %s | %s %02d:%02d\n",
                fuerzaN(mL, A_L, B_L, VMAX_L), fuerzaN(mR, A_R, B_R, VMAX_R), r, p,
                sonando() ? "sonando" : "libre", h ? "hora" : "sin hora", h ? tt.tm_hour : 0, h ? tt.tm_min : 0);
}

// ====================== SETUP / LOOP ======================
void setup() {
  pinMode(PIN_VIBRA, OUTPUT); vibraSet(false);
  pinMode(PIN_BUSY, INPUT_PULLUP);
  Serial.begin(115200);
  delay(2000);
  Serial.println("\n# ===== KOALA TERAPEUTICO v5 =====");

  colaCmd = xQueueCreate(8, 128);
  prefs.begin("koala", false);
  cargar();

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

  mpuOK = mpuIniciar();
  Serial.println(mpuOK ? "# MPU6050 OK" : "# MPU6050 NO detectado");
  mpuCalibrar();

  servo.setPeriodHertz(50);
  patasDetener();

  BLEDevice::init(NOMBRE_BLE);
  BLEDevice::setMTU(185);
  BLEServer *srv = BLEDevice::createServer();
  srv->setCallbacks(new SrvCB());
  BLEService *svc = srv->createService(SVC_UUID);
  pEvt = svc->createCharacteristic(EVT_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pEvt->addDescriptor(new BLE2902());
  BLECharacteristic *cmd = svc->createCharacteristic(CMD_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  cmd->setCallbacks(new CmdCB());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("# BLE listo: busca el dispositivo \"Koala\"");

  if (SONIDO_AL_ENCENDER) {
    reproducir(1);
    uint32_t t0 = millis();
    while (!audioTerminado() && millis() - t0 < MAX_AUDIO_MS) { ledUpdate(); delay(10); }
  }
  ayuda();
}

void loop() {
  // Órdenes por BLE
  char b[128];
  while (xQueueReceive(colaCmd, b, 0) == pdTRUE) procesar(String(b));
  // Órdenes por Monitor Serie
  if (Serial.available()) procesar(Serial.readStringUntil('\n'));

  actualizarEj();
  alarmaUpdate();
  patasUpdate();
  vibraUpdate();
  ledUpdate();
  monitorVivo();

  static uint32_t tAg = 0, tBat = 0;
  if (estado == MENU && millis() - tAg >= 5000) { tAg = millis(); revisarAgenda(); }
  if (estado == MENU && !patasActivas && !alarmaActiva && millis() - tBat >= 30000) {
    tBat = millis(); medirBateria();
    if (batV < BAT_BAJA_V) reportarBateria();
  }
}
