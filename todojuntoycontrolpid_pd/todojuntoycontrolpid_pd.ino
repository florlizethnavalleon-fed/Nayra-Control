#include <Wire.h>
#include <MPU6050.h>
#include "Kalman.h"
#include "MS5837.h"

//=========================
// OBJETOS
//=========================

MPU6050 mpu;
MS5837 sensor;

Kalman kalmanX;
Kalman kalmanY;

//=========================
// VARIABLES
//=========================

unsigned long timer;

double dt;

double accX, accY, accZ;
double gyroX, gyroY, gyroZ;

double kalAngleX;
double kalAngleY;

float presionSuperficie;
float gx_offset = 0;
float gy_offset = 0;
float gz_offset = 0;

//========================
// REFERENCIAS
//========================

float profundidad_ref = 0.50;      // metros

//========================
// PID profundidad
//========================

float kp_z = 40;
float ki_z = 0;
float kd_z = 8;

float error_z = 0;
float errorAnt_z = 0;
float integral_z = 0;

float pitch_ref = 0;

//========================
// PD pitch
//========================

float kp_pitch = 2.5;
float kd_pitch = 0.4;

float error_pitch = 0;
float errorAnt_pitch = 0;

float control = 0;

//========================
// Masa móvil
//========================

float posicionMasa = 0;

const float recorridoMax = 40.0; // mm

const float pasosPorMM = 400;


//=========================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Wire.begin(21,22);

  Wire.setClock(100000);

  Serial.println("Iniciando sistema...");

  //-------------------------
  // MPU6050
  //-------------------------

  mpu.initialize();

  if(!mpu.testConnection()){

    Serial.println("MPU6050 NO encontrado");

    while(1);

  }

  Serial.println("Calibrando giroscopio... No mover el sensor.");

long sx = 0;
long sy = 0;
long sz = 0;

for (int i = 0; i < 1000; i++) {

  int16_t ax, ay, az, gx, gy, gz;

  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  sx += gx;
  sy += gy;
  sz += gz;

  delay(2);
}

gx_offset = sx / 1000.0;
gy_offset = sy / 1000.0;
gz_offset = sz / 1000.0;

Serial.println("Calibración terminada.");

  Serial.println("MPU6050 OK");

  //-------------------------
  // MS5837
  //-------------------------

  if(!sensor.init()){

    Serial.println("MS5837 NO encontrado");

    while(1);

  }

  sensor.setModel(MS5837::MS5837_30BA);

  sensor.setFluidDensity(997.0);

  Serial.println("MS5837 OK");

  //-------------------------
  // Calibración superficie
  //-------------------------

  Serial.println("Calibrando presión...");

  float suma=0;

  for(int i=0;i<20;i++){

      sensor.read();

      suma+=sensor.pressure();

      delay(100);

  }

  presionSuperficie=suma/20.0;

  Serial.print("Presión superficie = ");

  Serial.println(presionSuperficie);

  //-------------------------
  // Inicializar Kalman
  //-------------------------

  int16_t ax,ay,az,gx,gy,gz;

  mpu.getMotion6(&ax,&ay,&az,&gx,&gy,&gz);

  accX=ax/16384.0;
  accY=ay/16384.0;
  accZ=az/16384.0;

  double roll=atan2(accY,accZ)*RAD_TO_DEG;

  double pitch=atan2(-accX,sqrt(accY*accY+accZ*accZ))*RAD_TO_DEG;

  kalmanX.setAngle(roll);

  kalmanY.setAngle(pitch);

  kalAngleX=roll;

  kalAngleY=pitch;

  timer=micros();

  Serial.println("Sistema listo");
}

void loop() {

  //-------------------------
  // Tiempo
  //-------------------------

  dt = (micros() - timer) / 1000000.0;
  timer = micros();

  //-------------------------
  // Leer MPU6050
  //-------------------------

  int16_t ax, ay, az, gx, gy, gz;

  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  accX = ax / 16384.0;
  accY = ay / 16384.0;
  accZ = az / 16384.0;

  gyroX = (gx - gx_offset) / 131.0;
  gyroY = (gy - gy_offset) / 131.0;
  gyroZ = (gz - gz_offset) / 131.0;

  double roll = atan2(accY, accZ) * RAD_TO_DEG;

  double pitch = atan2(-accX,
                       sqrt(accY * accY + accZ * accZ))
                 * RAD_TO_DEG;

  kalAngleX = kalmanX.getAngle(roll, gyroX, dt);
  kalAngleY = kalmanY.getAngle(pitch, gyroY, dt);

  //-------------------------
  // Leer MS5837
  //-------------------------

  sensor.read();

  float presion = sensor.pressure();

  float temperatura = sensor.temperature();

  // Actualizar variable GLOBAL
  float profundidad = (presion - presionSuperficie) * 0.010197;

  if (profundidad < 0)
    profundidad = 0;

  //-------------------------
  // PID PROFUNDIDAD
  //-------------------------

  error_z = profundidad_ref - profundidad;

  integral_z += error_z * dt;

  float derivada_z =
      (error_z - errorAnt_z) / dt;

  pitch_ref =
      kp_z * error_z +
      ki_z * integral_z +
      kd_z * derivada_z;

  // Limitar pitch deseado

  if (pitch_ref > 30)
    pitch_ref = 30;

  if (pitch_ref < -30)
    pitch_ref = -30;

  errorAnt_z = error_z;

  //-------------------------
  // PD PITCH
  //-------------------------

  error_pitch =
      pitch_ref - kalAngleY;

  float derivada_pitch =
      (error_pitch - errorAnt_pitch) / dt;

  control =
      kp_pitch * error_pitch +
      kd_pitch * derivada_pitch;

  errorAnt_pitch = error_pitch;

  //-------------------------
  // Posición masa móvil
  //-------------------------

  posicionMasa += control * dt;

  if (posicionMasa > 40.0)
    posicionMasa = 40.0;

  if (posicionMasa < -40.0)
    posicionMasa = -40.0;

  //-------------------------
  // Conversión a pasos
  //-------------------------

  long pasosObjetivo =
      (long)(posicionMasa * pasosPorMM);

  //-------------------------
  // Monitor Serial
  //-------------------------

Serial.print(millis());

Serial.print(",");

Serial.print(temperatura,2);

Serial.print(",");

Serial.print(presion,2);

Serial.print(",");

Serial.print(profundidad_ref,3);

Serial.print(",");

Serial.print(profundidad,3);

Serial.print(",");

Serial.print(pitch_ref,2);

Serial.print(",");

Serial.print(kalAngleY,2);

Serial.print(",");

Serial.print(kalAngleX,2);

Serial.print(",");

Serial.print(control,2);

Serial.print(",");

Serial.print(posicionMasa,2);

Serial.print(",");

Serial.println(pasosObjetivo);
  delay(20);
}
