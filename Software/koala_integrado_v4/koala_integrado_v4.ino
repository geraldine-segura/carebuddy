/*
  KOALA TERAPÉUTICO – PROGRAMA INTEGRADO v4 (con LED de batería)
  ===============================================================
  ESP32 NodeMCU-32S

  CONEXIONES
    FSR izquierdo .......... GPIO34 (divisor 4,7 kΩ)
    FSR derecho ............ GPIO35 (divisor 4,7 kΩ)
    MPU6050 ................ SDA GPIO21 · SCL GPIO22
    Servo MG90S (continuo) . GPIO27
    DFPlayer Mini .......... TX módulo -> GPIO16 (RX2) · RX módulo <- GPIO17 (TX2, con 1 kΩ)
    DFPlayer BUSY .......... GPIO25 (con resistencia en serie; LOW = reproduciendo)
    Batería ................ GPIO32 (divisor 100 kΩ / 100 kΩ, tomado después del switch)
    Motor vibrador ......... GPIO26 -> MOSFET IRL540
    LED indicador (RGB) .... DIN -> GPIO13 (220–470 Ω en serie) · 5V · GND

  LIBRERÍAS: ESP32Servo · DFRobotDFPlayerMini · Adafruit NeoPixel

  microSD (raíz, FAT32), copiados UNO POR UNO y EN ORDEN:
    01.mp3 recordatorio
    02.mp3 ejercicio de presión bien hecho
    03.mp3 intento insuficiente
    04.mp3 ejercicio de movimiento bien hecho

  FLUJO
    Encendido -> % de batería (y LED) -> sonido 01 -> menú
    PRESIÓN (1 Derecha · 2 Izquierda · 3 Ambos)
      inicio: 3 pulsos de vibración
      bien:   sonido 02 + vibración mientras suena
      mal:    sonido 03 + 5 pulsos de vibración
    MOVIMIENTO (4)
      bien:   sonido 04 + patas mientras suena
      mal:    sonido 03

  LED SEGÚN BATERÍA
    > 50 %  verde
    20–50 % amarillo
    < 20 %  rojo
    crítica rojo parpadeando (actuadores bloqueados)

  MONITOR SERIE: 115200 baudios, "Nueva línea"
    1 2 3 4  ejercicios      t monitor en vivo    b batería
    c recalibrar MPU         v vibrador           s patas      a audio
    l probar LED             m menú               x cancelar
*/

#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <DFRobotDFPlayerMini.h>
#include <Adafruit_NeoPixel.h>

// ====================== TIPOS (arriba para evitar errores del IDE) ======================
enum Dir    { CENTRO, IZQUIERDA, DERECHA, ADELANTE, ATRAS };
enum Estado { MENU, PREPARACION, EVALUANDO, RESPUESTA };
struct Paso { int us; uint16_t ms; };

// ====================== PINES ======================
const int PIN_FSR_L = 34;
const int PIN_FSR_R = 35;
const int PIN_SDA   = 21;
const int PIN_SCL   = 22;
const int PIN_SERVO = 27;
const int PIN_DF_RX = 16;
const int PIN_DF_TX = 17;
const int PIN_BUSY  = 25;
const int PIN_BAT   = 32;
const int PIN_VIBRA = 26;
const int PIN_LED   = 13;

// ====================== EJERCICIOS (ajustables) ======================
const float    UMBRAL_N            = 2.5;    // fuerza mínima a alcanzar (N equivalentes)
const uint32_t MANTENER_MS         = 2000;   // tiempo que debe mantenerla
const float    RATIO_LADO          = 1.1;    // en der/izq el lado pedido debe superar al otro (1.0 = sin exigir)
const uint32_t TIEMPO_INTENTO_MS   = 10000;  // tiempo máximo para lograrlo
const uint32_t MANTENER_MOV_MS     = 700;
const float    UMBRAL_MOV_DEG      = 12.0;
const float    UMBRAL_CENTRO_DEG   = 7.0;
const uint32_t TOLERANCIA_MS = 300;   // caídas breves permitidas al mantener la fuerza

// ====================== FSR (curva ajustada a la calibración) ======================
// G[µS] = 1e6·V / (R·(VCC−V))   ;   F[N] = a·G^b
const float VCC_MV = 3300.0, R_DIV_OHM = 4700.0, PISO_MV = 142.0;
const float A_L = 9.16216e-4, B_L = 1.89626, VMAX_L = 1569.9;
const float A_R = 0.181354,   B_R = 0.731621, VMAX_R = 2354.9;

// ====================== SERVO (rotación continua) ======================
const int PARAR_US = 1500, GIRO_1_US = 1800, GIRO_2_US = 1300;
const uint16_t GIRO_MS = 220, PAUSA_CORTA_MS = 150, PAUSA_LADOS_MS = 200;

// ====================== AUDIO ======================
const int      VOLUMEN          = 30;     // 0–30 (bájalo si el parlante distorsiona)
const uint32_t MAX_AUDIO_MS     = 15000;  // seguridad si BUSY no responde
const uint32_t ESPERA_INICIO_MS = 1000;   // tiempo máximo para que BUSY baje

// ====================== BATERÍA ======================
const float    FACTOR_BAT     = 2.0;      // divisor 100k/100k
const float    BAT_BAJA_V     = 3.40, BAT_CRITICA_V = 3.30;
const uint32_t PERIODO_BAT_MS = 30000;

// ====================== LED (ajustables) ======================
const int      NUM_LEDS        = 1;       // cantidad de LEDs en la tira/módulo
const uint8_t  BRILLO_LED      = 40;      // 0–255 (bajo para ahorrar batería)
const int      PCT_VERDE       = 50;      // > 50 %  verde
const int      PCT_AMARILLO    = 20;      // 20–50 % amarillo; < 20 % rojo
const uint32_t PARPADEO_MS     = 500;     // parpadeo en batería crítica

// ====================== OBJETOS ======================
Servo servo;
DFRobotDFPlayerMini df;
HardwareSerial dfSerial(2);
Adafruit_NeoPixel led(NUM_LEDS, PIN_LED, NEO_GRB + NEO_KHZ800);
bool dfOK = false, mpuOK = false;

// ====================== FSR ======================
float leerMV(int pin, int n = 10) {
  uint32_t s = 0;
  for (int i = 0; i < n; i++) s += analogReadMilliVolts(pin);
  return (float)s / n;
}
float fuerzaN(float mv, float a, float b, float vmax) {
  if (mv <= PISO_MV + 5) return 0.0;
  if (mv > vmax) mv = vmax;
  float g = 1e6 * mv / (R_DIV_OHM * (VCC_MV - mv));
  return a * pow(g, b);
}
float fuerzaL() { return fuerzaN(leerMV(PIN_FSR_L), A_L, B_L, VMAX_L); }
float fuerzaR() { return fuerzaN(leerMV(PIN_FSR_R), A_R, B_R, VMAX_R); }

// ====================== BATERÍA ======================
float batV = 4.2;
int   batPct = 100;
float leerBateriaV() {
  uint32_t s = 0;
  for (int i = 0; i < 32; i++) { s += analogReadMilliVolts(PIN_BAT); delay(1); }
  return (s / 32.0) * FACTOR_BAT / 1000.0;
}
int porcentaje(float v) {
  const float tv[] = {3.30, 3.40, 3.50, 3.60, 3.70, 3.80, 3.90, 4.00, 4.10, 4.20};
  const int   tp[] = {   0,    5,   10,   20,   35,   50,   65,   80,   90,  100};
  if (v <= tv[0]) return 0;
  if (v >= tv[9]) return 100;
  for (int i = 0; i < 9; i++)
    if (v < tv[i + 1]) return tp[i] + (v - tv[i]) / (tv[i + 1] - tv[i]) * (tp[i + 1] - tp[i]);
  return 100;
}
bool bateriaCritica() { return batV < BAT_CRITICA_V; }

// ====================== LED SEGÚN BATERÍA ======================
uint32_t colorLed = 0;
bool ledParpadeo = false, ledEncendido = true;
uint32_t tLed = 0;

void ledPintar(uint32_t c) {
  for (int i = 0; i < NUM_LEDS; i++) led.setPixelColor(i, c);
  led.show();
}
void ledSegunBateria() {
  ledParpadeo = bateriaCritica();
  if (ledParpadeo)              colorLed = led.Color(255, 0, 0);     // rojo parpadeando
  else if (batPct > PCT_VERDE)  colorLed = led.Color(0, 255, 0);     // verde
  else if (batPct >= PCT_AMARILLO) colorLed = led.Color(255, 160, 0); // amarillo
  else                          colorLed = led.Color(255, 0, 0);     // rojo
  ledEncendido = true; tLed = millis();
  ledPintar(colorLed);
}
void ledUpdate() {
  if (!ledParpadeo || millis() - tLed < PARPADEO_MS) return;
  tLed = millis(); ledEncendido = !ledEncendido;
  ledPintar(ledEncendido ? colorLed : 0);
}
void ledPrueba() {
  Serial.println("# Prueba LED: verde, amarillo, rojo");
  ledPintar(led.Color(0, 255, 0));   delay(700);
  ledPintar(led.Color(255, 160, 0)); delay(700);
  ledPintar(led.Color(255, 0, 0));   delay(700);
  ledSegunBateria();
}

void reportarBateria() {
  batV = leerBateriaV();
  batPct = porcentaje(batV);
  Serial.printf("# BATERIA: %d %% (%.2f V)%s\n", batPct, batV,
                batV < BAT_CRITICA_V ? "  << CRITICA: cargar, actuadores bloqueados" :
                batV < BAT_BAJA_V    ? "  << BAJA: cargar pronto" : "");
  ledSegunBateria();
}

// ====================== VIBRADOR ======================
const uint16_t PAT_RECORDATORIO[] = {150, 150, 150, 0};
const uint16_t PAT_EXITO[]        = {600, 0};
const uint16_t PAT_FALLO[]        = {120, 120, 120, 120, 120, 0};
const uint16_t *vibPat = nullptr; int vibIdx = 0; uint32_t vibT0 = 0;

void vibraSet(bool on) { digitalWrite(PIN_VIBRA, on ? HIGH : LOW); }
void vibrar(const uint16_t *p) {
  if (bateriaCritica()) return;
  vibPat = p; vibIdx = 0; vibT0 = millis(); vibraSet(true);
}
void vibraStop() { vibPat = nullptr; vibraSet(false); }
void vibraUpdate() {
  if (!vibPat || millis() - vibT0 < vibPat[vibIdx]) return;
  vibIdx++; vibT0 = millis();
  if (vibPat[vibIdx] == 0) { vibraStop(); return; }
  vibraSet(vibIdx % 2 == 0);
}
// Vibración continua mientras suena el audio (se apaga con vibraStop)
void vibraContinua() {
  if (bateriaCritica()) return;
  vibPat = nullptr;
  vibraSet(true);
}

// ====================== AUDIO con BUSY (+ respaldo por tiempo) ======================
const uint32_t DUR_RESPALDO_MS[5] = {0, 3000, 3000, 3000, 4000};  // ajusta a la duración de tus mp3
bool audioActivo = false, audioEmpezo = false, sinBusy = false;
uint32_t audioT0 = 0; int pistaActual = 0;
bool sonando() { return digitalRead(PIN_BUSY) == LOW; }

void reproducir(int n) {
  if (!dfOK) { Serial.printf("# (sin DFPlayer) sonido %02d\n", n); audioActivo = false; return; }
  df.play(n);
  pistaActual = n;
  audioActivo = true; audioEmpezo = false; sinBusy = false; audioT0 = millis();
}
bool audioTerminado() {
  if (!audioActivo) return true;
  uint32_t t = millis() - audioT0;
  if (sinBusy) {                                   // BUSY no respondió: usar tiempo fijo
    if (t >= DUR_RESPALDO_MS[pistaActual]) { audioActivo = false; return true; }
    return false;
  }
  if (!audioEmpezo) {
    if (sonando()) audioEmpezo = true;
    else if (t > ESPERA_INICIO_MS) { sinBusy = true; Serial.println("# Aviso: BUSY no responde, uso tiempo fijo"); }
    return false;
  }
  if (!sonando() || t > MAX_AUDIO_MS) { audioActivo = false; return true; }
  return false;
}
void audioStop() { if (dfOK) df.stop(); audioActivo = false; }

// ====================== PATAS (servo, no bloqueante) ======================
const Paso SEC[] = {
  {GIRO_1_US, GIRO_MS}, {PARAR_US, PAUSA_CORTA_MS}, {GIRO_2_US, GIRO_MS}, {PARAR_US, PAUSA_LADOS_MS},
  {GIRO_2_US, GIRO_MS}, {PARAR_US, PAUSA_CORTA_MS}, {GIRO_1_US, GIRO_MS}, {PARAR_US, PAUSA_LADOS_MS}};
const int N_PASOS = sizeof(SEC) / sizeof(SEC[0]);
bool patasActivas = false, patasUnCiclo = false; int pasoIdx = 0; uint32_t pasoT0 = 0;

void patasIniciar(bool unCiclo) {
  if (bateriaCritica()) { Serial.println("# Bateria critica: patas bloqueadas"); return; }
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
  pasoT0 = millis();
  servo.writeMicroseconds(SEC[pasoIdx].us);
}

// ====================== MPU6050 ======================
const uint8_t MPU = 0x68;
float refRoll = 0, refPitch = 0;
void mpuW(uint8_t r, uint8_t v) { Wire.beginTransmission(MPU); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
bool mpuAcc(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU, (uint8_t)6) != 6) return false;
  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();
  ax = x / 8192.0; ay = y / 8192.0; az = z / 8192.0;
  return true;
}
void angCrudos(float &r, float &p) {
  float ax, ay, az;
  if (!mpuAcc(ax, ay, az)) { r = p = 0; return; }
  r = atan2(ay, az) * 180.0 / PI;
  p = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
}
void angulos(float &r, float &p) { angCrudos(r, p); r -= refRoll; p -= refPitch; }
bool mpuIniciar() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.beginTransmission(MPU);
  if (Wire.endTransmission() != 0) return false;
  mpuW(0x6B, 0x00); mpuW(0x1C, 0x08); mpuW(0x1B, 0x08); mpuW(0x1A, 0x04);
  delay(100);
  return true;
}
void mpuCalibrar() {
  if (!mpuOK) { Serial.println("# MPU6050 no detectado"); return; }
  Serial.println("# Calibrando MPU6050: deja el koala quieto...");
  delay(1000);
  double sr = 0, sp = 0; float r, p;
  for (int i = 0; i < 500; i++) { angCrudos(r, p); sr += r; sp += p; delay(5); }
  refRoll = sr / 500; refPitch = sp / 500;
  Serial.println("# MPU6050 calibrado");
}
const char *NOM_DIR[] = {"CENTRO", "IZQUIERDA", "DERECHA", "ADELANTE", "ATRAS"};
Dir dirActual = CENTRO;
Dir clasificar() {
  float r, p; angulos(r, p);
  if (dirActual == CENTRO) {
    if (fabs(p) >= fabs(r) && fabs(p) > UMBRAL_MOV_DEG) dirActual = (p > 0) ? IZQUIERDA : DERECHA;
    else if (fabs(r) > UMBRAL_MOV_DEG)                  dirActual = (r < 0) ? ADELANTE : ATRAS;
  } else if (fabs(r) < UMBRAL_CENTRO_DEG && fabs(p) < UMBRAL_CENTRO_DEG) dirActual = CENTRO;
  return dirActual;
}

// ====================== MÁQUINA DE ESTADOS ======================
Estado estado = MENU;
int ej = 0;   // 1 derecha, 2 izquierda, 3 ambos, 4 movimiento
const char *NOM_EJ[] = {"", "PRESION DERECHA", "PRESION IZQUIERDA", "PRESION AMBOS LADOS", "MOVIMIENTO"};
uint32_t tEstado = 0, tLect = 0, tCumple = 0;
bool cumpliendo = false, salioCentro = false;
float picoL = 0, picoR = 0, mejorMantenido = 0;
Dir dirMantenida = CENTRO;
bool monitor = false; int pistaPrueba = 0;

void menu() {
  Serial.println();
  Serial.println("# ============ KOALA - ELIGE EJERCICIO ============");
  Serial.println("#  PRESION:    1 Derecha   2 Izquierda   3 Ambos");
  Serial.println("#  MOVIMIENTO: 4 Mover el peluche");
  Serial.printf ("#  Meta presion: %.1f N durante %.1f s (max %lu s)\n",
                 UMBRAL_N, MANTENER_MS / 1000.0, TIEMPO_INTENTO_MS / 1000);
  Serial.println("#  t monitor  b bateria  c calibrar MPU  v vibrador  s patas  a audio  l LED  x cancelar");
}

void cancelarTodo() {
  audioStop(); patasDetener(); vibraStop();
  estado = MENU; ej = 0;
  Serial.println("# Cancelado.");
}

void iniciar(int e) {
  reportarBateria();
  if (bateriaCritica()) { Serial.println("# No se inicia: bateria critica."); return; }
  ej = e; estado = PREPARACION; tEstado = millis();
  cumpliendo = false; picoL = picoR = 0; mejorMantenido = 0;
  dirActual = CENTRO; salioCentro = false;
  Serial.printf("\n# >>> %s: preparate...\n", NOM_EJ[e]);
  if (e <= 3) vibrar(PAT_RECORDATORIO);   // vibración solo en presión
}

void terminar(bool exito) {
  estado = RESPUESTA; tEstado = millis();
  if (ej <= 3) Serial.printf("# Picos: izquierda %.1f N | derecha %.1f N | mejor tiempo mantenido %.1f s\n",
                             picoL, picoR, mejorMantenido / 1000.0);
  if (exito) {
    Serial.println("# RESULTADO: BIEN HECHO");
    if (ej == 4) { reproducir(4); patasIniciar(false); }   // movimiento: sonido 04 + patas
    else         { reproducir(2); vibraContinua(); }       // presión: sonido 02 + vibración
  } else {
    Serial.println("# RESULTADO: NO FUE SUFICIENTE");
    reproducir(3);                                          // sonido 03 en ambos
    if (ej <= 3) vibrar(PAT_FALLO);                         // vibración solo en presión
  }
}

void evaluarPresion() {
  float fL = fuerzaL(), fR = fuerzaR();
  picoL = max(picoL, fL); picoR = max(picoR, fR);
  bool ok = false;
  if (ej == 1) ok = fR >= UMBRAL_N && fR >= RATIO_LADO * fL;
  if (ej == 2) ok = fL >= UMBRAL_N && fL >= RATIO_LADO * fR;
  if (ej == 3) ok = fL >= UMBRAL_N && fR >= UMBRAL_N;

    static uint32_t tUltimoOk = 0;
  if (ok) {
    if (!cumpliendo) { cumpliendo = true; tCumple = millis(); }
    tUltimoOk = millis();
  } else if (cumpliendo && millis() - tUltimoOk > TOLERANCIA_MS) {
    cumpliendo = false;
  }
  if (cumpliendo) mejorMantenido = max(mejorMantenido, (float)(millis() - tCumple));

  static uint32_t tp = 0;
  if (millis() - tp >= 300) {
    tp = millis();
    Serial.printf("  Izq %5.1f N | Der %5.1f N  %s\n", fL, fR, cumpliendo ? "manteniendo..." : "");
  }
  if (cumpliendo && millis() - tCumple >= MANTENER_MS) terminar(true);
}

void evaluarMovimiento() {
  Dir d = clasificar();
  if (d == CENTRO) { salioCentro = true; cumpliendo = false; return; }
  if (!salioCentro) return;
  if (!cumpliendo || d != dirMantenida) {
    cumpliendo = true; tCumple = millis(); dirMantenida = d;
    Serial.printf("  Inclinacion: %s\n", NOM_DIR[d]);
  }
  if (millis() - tCumple >= MANTENER_MOV_MS) {
    Serial.printf("# Movimiento logrado: %s\n", NOM_DIR[d]);
    terminar(true);
  }
}

void actualizar() {
  switch (estado) {
    case MENU: break;
    case PREPARACION:
      if (millis() - tEstado >= 1500) { estado = EVALUANDO; tEstado = millis(); tLect = 0; Serial.println("# ¡AHORA!"); }
      break;
    case EVALUANDO:
      if (millis() - tLect >= 75) { tLect = millis(); if (ej <= 3) evaluarPresion(); else evaluarMovimiento(); }
      if (estado == EVALUANDO && millis() - tEstado >= TIEMPO_INTENTO_MS) terminar(false);
      break;
    case RESPUESTA:
      if (audioTerminado()) { patasDetener(); vibraStop(); estado = MENU; ej = 0; menu(); }
      break;
  }
}

void monitorVivo() {
  static uint32_t t = 0;
  if (!monitor || millis() - t < 200) return;
  t = millis();
  float mL = leerMV(PIN_FSR_L), mR = leerMV(PIN_FSR_R), r, p;
  angulos(r, p);
  Serial.printf("Izq %4.0fmV %5.1fN | Der %4.0fmV %5.1fN | roll %6.1f pitch %6.1f %s | BUSY %s\n",
                mL, fuerzaN(mL, A_L, B_L, VMAX_L), mR, fuerzaN(mR, A_R, B_R, VMAX_R),
                r, p, NOM_DIR[clasificar()], sonando() ? "sonando" : "libre");
}

void comandos() {
  if (!Serial.available()) return;
  String c = Serial.readStringUntil('\n'); c.trim();
  if (!c.length()) return;
  char k = tolower(c.charAt(0));
  if (k == 'x') { cancelarTodo(); menu(); return; }
  if (estado != MENU) { Serial.println("# Ejercicio en curso (x para cancelar)"); return; }
  switch (k) {
    case '1': case '2': case '3': case '4': iniciar(k - '0'); break;
    case 'm': menu(); break;
    case 't': monitor = !monitor; Serial.printf("# Monitor: %s\n", monitor ? "ON" : "OFF"); break;
    case 'b': reportarBateria(); break;
    case 'c': mpuCalibrar(); break;
    case 'v': Serial.println("# Prueba vibrador"); vibrar(PAT_EXITO); break;
    case 's': Serial.println("# Prueba patas (1 ciclo)"); patasIniciar(true); break;
    case 'a': pistaPrueba = pistaPrueba % 4 + 1; Serial.printf("# Prueba sonido %02d\n", pistaPrueba); reproducir(pistaPrueba); break;
    case 'l': ledPrueba(); break;
    default:  Serial.println("# Comando no reconocido (m = menu)");
  }
}

// ====================== SETUP / LOOP ======================
void setup() {
  pinMode(PIN_VIBRA, OUTPUT); vibraSet(false);
  pinMode(PIN_BUSY, INPUT_PULLUP);
  Serial.begin(115200);
  delay(2000);
  Serial.println("\n# ===== KOALA TERAPEUTICO =====");

  led.begin();
  led.setBrightness(BRILLO_LED);
  led.clear(); led.show();

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_FSR_L, ADC_11db);
  analogSetPinAttenuation(PIN_FSR_R, ADC_11db);
  analogSetPinAttenuation(PIN_BAT,   ADC_11db);

  // 1) Porcentaje de batería + color del LED
  reportarBateria();

  // 2) DFPlayer
  dfSerial.begin(9600, SERIAL_8N1, PIN_DF_RX, PIN_DF_TX);
  delay(1000);
  dfOK = df.begin(dfSerial, true, true);
  if (!dfOK) { delay(500); dfOK = df.begin(dfSerial, false, true); }   // algunos clones no responden ACK
  if (dfOK) { delay(300); df.volume(VOLUMEN); Serial.println("# DFPlayer OK"); }
  else Serial.println("# DFPlayer NO detectado (revisar TX/RX, microSD y alimentacion)");

  // 3) MPU6050
  mpuOK = mpuIniciar();
  Serial.println(mpuOK ? "# MPU6050 OK" : "# MPU6050 NO detectado");
  mpuCalibrar();

  servo.setPeriodHertz(50);
  patasDetener();

  // 4) Sonido 01 de recordatorio al iniciar (solo audio)
  Serial.println("# Recordatorio: hora de tus ejercicios");
  reproducir(1);
  uint32_t t0 = millis();
  while (!audioTerminado() && millis() - t0 < MAX_AUDIO_MS) { ledUpdate(); delay(10); }

  menu();
}

void loop() {
  comandos();
  actualizar();
  patasUpdate();
  vibraUpdate();
  ledUpdate();
  monitorVivo();

  // Revisión periódica de batería (solo en reposo, para no leer con picos del servo)
  static uint32_t tBat = 0;
  if (estado == MENU && !patasActivas && millis() - tBat >= PERIODO_BAT_MS) {
    tBat = millis();
    batV = leerBateriaV();
    batPct = porcentaje(batV);
    ledSegunBateria();
    if (batV < BAT_BAJA_V) reportarBateria();
  }
}
