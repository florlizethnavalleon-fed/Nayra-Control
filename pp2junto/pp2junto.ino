#include <Wire.h>
#include "Kalman.h"
#include "MS5837.h"
#include <MPU6050.h>

//==========================
// OBJETOS
//==========================

Kalman kalmanX;
Kalman kalmanY;

MPU6050 mpu;
MS5837 sensor;

//==========================
// VARIABLES IMU
//==========================

unsigned long timer;
double dt;

double accX, accY, accZ;
double gyroX, gyroY, gyroZ;

double kalAngleX;
double kalAngleY;

//==========================
// VARIABLES MS5837
//==========================

float presionSuperficie = 0.0;
float presionActual = 0.0;
float profundidad = 0.0;
float temperatura = 0.0;

//==========================

void setup() {

  Serial.begin(115200);
  delay(1000);

  Wire.begin(21,22);
  Wire.setClock(100000);

  Serial.println("--------------------------------");
  Serial.println("Inicializando sistema...");
  Serial.println("--------------------------------");

  //--------------------------
  // MPU6050
  //--------------------------

  mpu.initialize();

  if(!mpu.testConnection()){
    Serial.println("Error MPU6050");
    while(1);
  }

  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);

  Serial.println("MPU6050 OK");

  //--------------------------
  // MS5837
  //--------------------------

  if(!sensor.init()){
    Serial.println("Error MS5837");
    while(1);
  }

  sensor.setModel(MS5837::MS5837_30BA);
  sensor.setFluidDensity(997.0);

  Serial.println("MS5837 OK");

  //--------------------------
  // Calibración presión
  //--------------------------

  Serial.println("Calibrando superficie...");

  float suma = 0;

  for(int i=0;i<20;i++){

    sensor.read();

    suma += sensor.pressure();

    delay(100);

  }

  presionSuperficie = suma/20.0;

  Serial.print("Presion superficie = ");
  Serial.print(presionSuperficie);
  Serial.println(" mbar");

  //--------------------------
  // Inicializar Kalman
  //--------------------------

  int16_t ax,ay,az,gx,gy,gz;

  mpu.getMotion6(&ax,&ay,&az,&gx,&gy,&gz);

  accX = ax/16384.0;
  accY = ay/16384.0;
  accZ = az/16384.0;

  double roll =
      atan2(accY,accZ)*RAD_TO_DEG;

  double pitch =
      atan2(-accX,sqrt(accY*accY+accZ*accZ))*RAD_TO_DEG;

  kalmanX.setAngle(roll);
  kalmanY.setAngle(pitch);

  timer = micros();

  Serial.println("--------------------------------");
  Serial.println("Sistema listo");
  Serial.println("--------------------------------");
}

void loop() {

  //--------------------------
  // Tiempo
  //--------------------------

  dt = (double)(micros()-timer)/1000000.0;

  timer = micros();

  //--------------------------
  // Leer IMU
  //--------------------------

  int16_t ax,ay,az,gx,gy,gz;

  mpu.getMotion6(&ax,&ay,&az,&gx,&gy,&gz);

  accX = ax/16384.0;
  accY = ay/16384.0;
  accZ = az/16384.0;

  gyroX = gx/131.0;
  gyroY = gy/131.0;
  gyroZ = gz/131.0;

  double accRoll =
      atan2(accY,accZ)*RAD_TO_DEG;

  double accPitch =
      atan2(-accX,sqrt(accY*accY+accZ*accZ))*RAD_TO_DEG;

  kalAngleX =
      kalmanX.getAngle(accRoll,gyroX,dt);

  kalAngleY =
      kalmanY.getAngle(accPitch,gyroY,dt);

  //--------------------------
  // Leer MS5837
  //--------------------------

  sensor.read();

  presionActual = sensor.pressure();

  temperatura = sensor.temperature();

  profundidad =
      (presionActual-presionSuperficie)*0.010197;

  if(profundidad<0)
    profundidad=0;

  //--------------------------
  // Mostrar datos
  //--------------------------

  Serial.println("--------------------------------");

  Serial.print("Pitch: ");
  Serial.print(kalAngleY,2);
  Serial.println(" grados");

  Serial.print("Roll: ");
  Serial.print(kalAngleX,2);
  Serial.println(" grados");

  Serial.print("Presion: ");
  Serial.print(presionActual,2);
  Serial.println(" mbar");

  Serial.print("Temperatura: ");
  Serial.print(temperatura,2);
  Serial.println(" C");

  Serial.print("Profundidad: ");
  Serial.print(profundidad,3);
  Serial.println(" m");

  delay(20);

}
