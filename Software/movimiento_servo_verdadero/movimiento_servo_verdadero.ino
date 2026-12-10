

#include <Arduino.h>
#include <ESP32Servo.h>

Servo servo;

const int PIN_SERVO = 27;

const int PARAR = 1500;
const int GIRO_1 = 1800;
const int GIRO_2 = 1300;

// Empezamos con un tiempo corto
const int TIEMPO_MOV = 220;

void detener() {
  servo.writeMicroseconds(PARAR);
}

void moverPatas() {

  // LADO 1
  Serial.println("Lado 1");

  servo.writeMicroseconds(GIRO_1);
  delay(TIEMPO_MOV);

  detener();
  delay(150);

  servo.writeMicroseconds(GIRO_2);
  delay(TIEMPO_MOV);

  detener();
  delay(50);

  // LADO 2
  Serial.println("Lado 2");

  servo.writeMicroseconds(GIRO_2);
  delay(TIEMPO_MOV);

  detener();
  delay(150);

  servo.writeMicroseconds(GIRO_1);
  delay(TIEMPO_MOV);

  detener();

  Serial.println("Movimiento terminado");
}

void setup() {
  Serial.begin(115200);

  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, 1000, 2000);

  detener();

  Serial.println("Prueba de patas");
  Serial.println("Escribe m");
}

void loop() {
  if (Serial.available()) {
    char comando = Serial.read();

    if (comando == 'm') {
      moverPatas();
    }
  }
}

