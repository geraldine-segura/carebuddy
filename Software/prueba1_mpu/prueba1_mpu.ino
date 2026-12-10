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
// CALIBRAR POSICION INICIAL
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

    // Angulos absolutos medidos por acelerometro
    float roll = atan2(ay, az) * 180.0 / PI;

    float pitch = atan2(
      -ax,
      sqrt(ay * ay + az * az)
    ) * 180.0 / PI;

    sumaRoll += roll;
    sumaPitch += pitch;

    sumaGx += g.gyro.x;
    sumaGy += g.gyro.y;
    sumaGz += g.gyro.z;

    float magnitud = sqrt(
      ax * ax +
      ay * ay +
      az * az
    );

    sumaMagnitud += magnitud;

    delay(5);
  }

  // Referencia de orientacion
  rollReferencia = sumaRoll / N;
  pitchReferencia = sumaPitch / N;

  // Bias del giroscopio
  offGx = sumaGx / N;
  offGy = sumaGy / N;
  offGz = sumaGz / N;

  float gravedadPromedio = sumaMagnitud / N;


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
  Serial.println("La posicion actual ahora corresponde a 0 grados.");
  Serial.println();
}


// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);
  delay(1000);

  Wire.begin(21, 22);

  if (!mpu.begin()) {

    Serial.println("No se encontro el MPU6050.");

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
}


// =====================================================
// LOOP
// =====================================================

void loop() {

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  float ax = a.acceleration.x;
  float ay = a.acceleration.y;
  float az = a.acceleration.z;


  // ---------------------------------------------------
  // ANGULOS ABSOLUTOS
  // ---------------------------------------------------

  float rollAbsoluto =
    atan2(ay, az) * 180.0 / PI;

  float pitchAbsoluto =
    atan2(
      -ax,
      sqrt(
        ay * ay +
        az * az
      )
    ) * 180.0 / PI;


  // ---------------------------------------------------
  // ANGULOS RESPECTO A LA POSICION INICIAL
  // ---------------------------------------------------

  float roll =
    rollAbsoluto - rollReferencia;

  float pitch =
    pitchAbsoluto - pitchReferencia;


  // ---------------------------------------------------
  // GIROSCOPIO CORREGIDO
  // ---------------------------------------------------

  float gx =
    g.gyro.x - offGx;

  float gy =
    g.gyro.y - offGy;

  float gz =
    g.gyro.z - offGz;


  // ---------------------------------------------------
  // MAGNITUD DE ACELERACION
  // ---------------------------------------------------

  float magnitudA =
    sqrt(
      ax * ax +
      ay * ay +
      az * az
    );


  // ---------------------------------------------------
  // MOSTRAR RESULTADOS
  // ---------------------------------------------------

  Serial.print("Ax: ");
  Serial.print(ax, 2);

  Serial.print(" Ay: ");
  Serial.print(ay, 2);

  Serial.print(" Az: ");
  Serial.print(az, 2);


  Serial.print(" | |A|: ");
  Serial.print(magnitudA, 2);


  Serial.print(" | Roll: ");
  Serial.print(roll, 1);

  Serial.print(" Pitch: ");
  Serial.print(pitch, 1);


  Serial.print(" | Gx: ");
  Serial.print(gx, 2);

  Serial.print(" Gy: ");
  Serial.print(gy, 2);

  Serial.print(" Gz: ");
  Serial.println(gz, 2);


  delay(100);
}