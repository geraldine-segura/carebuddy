#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

Adafruit_MPU6050 mpu;

// =====================================================
// REFERENCIA DE POSICION
// =====================================================

float rollReferencia = 0.0;
float pitchReferencia = 0.0;

// Offset del giroscopio
float offGx = 0.0;
float offGy = 0.0;
float offGz = 0.0;



// =====================================================
// UMBRALES
// =====================================================

// Para reconocer una direccion
const float UMBRAL_MOVIMIENTO = 12.0;

// Para considerar que regreso al centro
const float UMBRAL_CENTRO = 7.0;


// =====================================================
// ESTADO
// =====================================================

String direccionActual = "CENTRO";


// =====================================================
// CALIBRAR POSICION DE REFERENCIA
// =====================================================

void calibrarReferencia() {

  const int N = 500;

  float sumaRoll = 0;
  float sumaPitch = 0;

  float sumaGx = 0;
  float sumaGy = 0;
  float sumaGz = 0;

  float sumaMagnitud = 0;


  Serial.println();
  Serial.println("================================");
  Serial.println("CALIBRANDO POSICION DE REFERENCIA");
  Serial.println("DEJA LA CAJA QUIETA EN CENTRO");
  Serial.println("================================");

  delay(2000);


  for (int i = 0; i < N; i++) {

    sensors_event_t a, g, temp;

    mpu.getEvent(&a, &g, &temp);


    float ax = a.acceleration.x;
    float ay = a.acceleration.y;
    float az = a.acceleration.z;


    float roll =
      atan2(ay, az) * 180.0 / PI;


    float pitch =
      atan2(
        -ax,
        sqrt(
          ay * ay +
          az * az
        )
      ) * 180.0 / PI;


    sumaRoll += roll;
    sumaPitch += pitch;


    sumaGx += g.gyro.x;
    sumaGy += g.gyro.y;
    sumaGz += g.gyro.z;


    float magnitud =
      sqrt(
        ax * ax +
        ay * ay +
        az * az
      );


    sumaMagnitud += magnitud;


    delay(5);
  }


  rollReferencia =
    sumaRoll / N;

  pitchReferencia =
    sumaPitch / N;


  offGx =
    sumaGx / N;

  offGy =
    sumaGy / N;

  offGz =
    sumaGz / N;


  float gravedadPromedio =
    sumaMagnitud / N;


  Serial.println();
  Serial.println("CALIBRACION TERMINADA");


  Serial.print("Roll referencia: ");
  Serial.print(rollReferencia, 2);
  Serial.println(" grados");


  Serial.print("Pitch referencia: ");
  Serial.print(pitchReferencia, 2);
  Serial.println(" grados");


  Serial.print("Offset Gx: ");
  Serial.println(offGx, 4);


  Serial.print("Offset Gy: ");
  Serial.println(offGy, 4);


  Serial.print("Offset Gz: ");
  Serial.println(offGz, 4);


  Serial.print("Magnitud gravedad: ");
  Serial.print(gravedadPromedio, 3);
  Serial.println(" m/s2");


  Serial.println();
  Serial.println(
    "La posicion actual corresponde a CENTRO."
  );

  Serial.println();
}


// =====================================================
// ACTUALIZAR DIRECCION
// =====================================================

void actualizarDireccion(
  float roll,
  float pitch
) {

  // ---------------------------------------------------
  // SI ESTAMOS EN CENTRO
  // ---------------------------------------------------

  if (direccionActual == "CENTRO") {


    // Elegir el eje dominante
    if (abs(pitch) > abs(roll)) {


      // IZQUIERDA = Pitch positivo
      if (
        pitch >= UMBRAL_MOVIMIENTO
      ) {

        direccionActual =
          "IZQUIERDA";

      }


      // DERECHA = Pitch negativo
      else if (
        pitch <= -UMBRAL_MOVIMIENTO
      ) {

        direccionActual =
          "DERECHA";

      }

    }


    else {


      // ATRAS = Roll positivo
      if (
        roll >= UMBRAL_MOVIMIENTO
      ) {

        direccionActual =
          "ATRAS";

      }


      // ADELANTE = Roll negativo
      else if (
        roll <= -UMBRAL_MOVIMIENTO
      ) {

        direccionActual =
          "ADELANTE";

      }

    }
  }


  // ---------------------------------------------------
  // SI YA ESTAMOS EN UNA DIRECCION
  // ---------------------------------------------------

  else {


    // Solo regresar a CENTRO cuando ambos
    // angulos estén dentro del umbral central
    if (
      abs(roll) < UMBRAL_CENTRO &&
      abs(pitch) < UMBRAL_CENTRO
    ) {

      direccionActual =
        "CENTRO";

    }
  }
}


// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  delay(1000);


  Wire.begin(21, 22);


  if (!mpu.begin()) {

    Serial.println(
      "No se encontro el MPU6050."
    );

    while (1) {

      delay(10);

    }
  }


  Serial.println("MPU6050 conectado.");


  mpu.setAccelerometerRange(
    MPU6050_RANGE_4_G
  );


  mpu.setGyroRange(
    MPU6050_RANGE_500_DEG
  );


  mpu.setFilterBandwidth(
    MPU6050_BAND_21_HZ
  );


  calibrarReferencia();


  Serial.println("===============================");
  Serial.println("DETECCION DE DIRECCION ACTIVA");

  Serial.print("Umbral movimiento: ");
  Serial.print(UMBRAL_MOVIMIENTO);
  Serial.println(" grados");

  Serial.print("Umbral centro: ");
  Serial.print(UMBRAL_CENTRO);
  Serial.println(" grados");

  Serial.println("===============================");
  Serial.println();
}


// =====================================================
// LOOP
// =====================================================

void loop() {

  sensors_event_t a, g, temp;

  mpu.getEvent(
    &a,
    &g,
    &temp
  );


  // ===================================================
  // ACELERACION
  // ===================================================

  float ax =
    a.acceleration.x;

  float ay =
    a.acceleration.y;

  float az =
    a.acceleration.z;


  // ===================================================
  // ANGULOS ABSOLUTOS
  // ===================================================

  float rollAbsoluto =
    atan2(
      ay,
      az
    ) * 180.0 / PI;


  float pitchAbsoluto =
    atan2(
      -ax,
      sqrt(
        ay * ay +
        az * az
      )
    ) * 180.0 / PI;


  // ===================================================
  // ANGULOS RESPECTO A LA POSICION INICIAL
  // ===================================================

  float roll =
    rollAbsoluto -
    rollReferencia;


  float pitch =
    pitchAbsoluto -
    pitchReferencia;


  // ===================================================
  // ACTUALIZAR DIRECCION
  // ===================================================

  actualizarDireccion(
    roll,
    pitch
  );


  // ===================================================
  // MOSTRAR RESULTADOS
  // ===================================================

  Serial.print("Roll: ");

  Serial.print(
    roll,
    1
  );


  Serial.print(" | Pitch: ");

  Serial.print(
    pitch,
    1
  );


  Serial.print(" | Direccion: ");

  Serial.println(
    direccionActual
  );


  delay(100);
}