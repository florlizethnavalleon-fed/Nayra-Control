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

  dt=(micros()-timer)/1000000.0;

  timer=micros();

  //-------------------------
  // Leer IMU
  //-------------------------

  int16_t ax,ay,az,gx,gy,gz;

  mpu.getMotion6(&ax,&ay,&az,&gx,&gy,&gz);

  accX=ax/16384.0;
  accY=ay/16384.0;
  accZ=az/16384.0;
  
  gyroX = (gx - gx_offset) / 131.0;
  gyroY = (gy - gy_offset) / 131.0;
  gyroZ = (gz - gz_offset) / 131.0;
  double roll=atan2(accY,accZ)*RAD_TO_DEG;

  double pitch=atan2(-accX,sqrt(accY*accY+accZ*accZ))*RAD_TO_DEG;

  kalAngleX=kalmanX.getAngle(roll,gyroX,dt);

  kalAngleY=kalmanY.getAngle(pitch,gyroY,dt);

  //-------------------------
  // Leer MS5837
  //-------------------------

  sensor.read();

  float presion=sensor.pressure();

  float temperatura=sensor.temperature();

  float profundidad=(presion-presionSuperficie)*0.010197;

  if(profundidad<0)

      profundidad=0;

  //-------------------------
  // Mostrar datos
  //-------------------------

  Serial.print("Pitch: ");

  Serial.print(kalAngleY,2);

  Serial.print("°   ");

  Serial.print("Roll: ");

  Serial.print(kalAngleX,2);

  Serial.print("°   ");

  Serial.print("Prof: ");

  Serial.print(profundidad,3);

  Serial.print(" m   ");

  Serial.print("Presion: ");

  Serial.print(presion,2);

  Serial.print(" mbar   ");

  Serial.print("Temp: ");

  Serial.print(temperatura,2);

  Serial.println(" C");

  delay(20);

}
