#include <Wire.h>
#include "Kalman.h"        // Librería TKJElectronics
#include <MPU6050.h>       // O la que uses (MPU6050_light, Adafruit, etc.)

Kalman kalmanX;  // Roll
Kalman kalmanY;  // Pitch

MPU6050 mpu;

unsigned long timer;
double dt;

double accX, accY, accZ;
double gyroX, gyroY, gyroZ;

double gyroXangle, gyroYangle; // Ángulos solo con giroscopio
double compAngleX, compAngleY; // Ángulo con filtro complementario (comparación)
double kalAngleX, kalAngleY;   // Ángulos con Kalman (los que usarás)

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);        // SDA=21, SCL=22 en ESP32
  
  mpu.initialize();
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);

  // Calibración inicial
  Serial.println("Calibrando IMU...");
  delay(1000);

  timer = micros();
}

void loop() {
  dt = (double)(micros() - timer) / 1000000;  // Tiempo en segundos
  timer = micros();

  // Leer datos del IMU
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  accX = ax / 16384.0;  // Normalizar según rango
  accY = ay / 16384.0;
  accZ = az / 16384.0;
  
  gyroX = gx / 131.0;   // °/s
  gyroY = gy / 131.0;
  gyroZ = gz / 131.0;

  // Calcular ángulos desde acelerómetro
  double accXangle = atan2(accY, accZ) * RAD_TO_DEG;
  double accYangle = atan2(-accX, sqrt(accY*accY + accZ*accZ)) * RAD_TO_DEG;

  // Filtro Kalman
  kalAngleX = kalmanX.getAngle(accXangle, gyroX, dt);
  kalAngleY = kalmanY.getAngle(accYangle, gyroY, dt);

  // Imprimir (Pitch = kalAngleY es el más importante para ti)
  Serial.printf("Pitch: %.2f° | Roll: %.2f° | dt: %.4fs\n", kalAngleY, kalAngleX, dt);

  delay(10);  // Ajusta según tu loop (ideal 50-100 Hz)
}
