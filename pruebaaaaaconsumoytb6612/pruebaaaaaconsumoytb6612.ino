const int pinPWMA = 23;
const int pinAIN2 = 26;
const int pinAIN1 = 25;
const int pinBIN1 = 27;
const int pinBIN2 = 14;
const int pinPWMB = 22;
const int pinSTBY = 13;

const int freq = 5000;
const int resolution = 8;
const int channelA = 0;
const int channelB = 1;

const int pinMotorA[3] = { pinPWMA, pinAIN2, pinAIN1 };
const int pinMotorB[3] = { pinPWMB, pinBIN1, pinBIN2 };

int trigIzq = 18;
int echoIzq = 19;
int trigFront = 5;
int echoFront = 21;
int trigDer = 15;
int echoDer = 4;

int sensorIzquierdo = 32;
int sensorDerecho = 33;

long duracion;
long distanciaIzq, distanciaFront, distanciaDer;

enum Movimiento { DETENER, AVANZAR, GIRO_IZQ, GIRO_DER, RETROCEDER, BUSCAR };
Movimiento movActual = DETENER;
unsigned long ultimoCambio = 0;
const unsigned long tiempoMin = 250;

void setup() {
  Serial.begin(115200);

  pinMode(pinAIN2, OUTPUT);
  pinMode(pinAIN1, OUTPUT);
  pinMode(pinBIN1, OUTPUT);
  pinMode(pinBIN2, OUTPUT);
  pinMode(pinSTBY, OUTPUT);

  ledcSetup(channelA, freq, resolution);
  ledcAttachPin(pinPWMA, channelA);
  ledcSetup(channelB, freq, resolution);
  ledcAttachPin(pinPWMB, channelB);

  pinMode(trigIzq, OUTPUT);
  pinMode(echoIzq, INPUT);
  pinMode(trigFront, OUTPUT);
  pinMode(echoFront, INPUT);
  pinMode(trigDer, OUTPUT);
  pinMode(echoDer, INPUT);

  pinMode(sensorIzquierdo, INPUT);
  pinMode(sensorDerecho, INPUT);

  digitalWrite(pinSTBY, HIGH);
}

long medirDistancia(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  duracion = pulseIn(echoPin, HIGH, 20000);
  if (duracion == 0) return 999;
  return duracion * 0.034 / 2;
}

void moveMotorForward(const int pinMotor[3], int speed, int channel) {
  digitalWrite(pinMotor[1], HIGH);
  digitalWrite(pinMotor[2], LOW);
  ledcWrite(channel, speed);
}

void moveMotorBackward(const int pinMotor[3], int speed, int channel) {
  digitalWrite(pinMotor[1], LOW);
  digitalWrite(pinMotor[2], HIGH);
  ledcWrite(channel, speed);
}

void stopMotor(int channel) {
  ledcWrite(channel, 0);
}

void detener() {
  digitalWrite(pinAIN1, LOW);
  digitalWrite(pinAIN2, LOW);
  digitalWrite(pinBIN1, LOW);
  digitalWrite(pinBIN2, LOW);
  stopMotor(channelA);
  stopMotor(channelB);
  Serial.println("Detenido.");
}

void avanzar() {
  moveMotorForward(pinMotorA, 245, channelA);
  moveMotorForward(pinMotorB, 245, channelB);
  Serial.println("Avanzando...");
}

void retroceder(int velocidad = 255) {
  moveMotorBackward(pinMotorA, velocidad, channelA);
  moveMotorBackward(pinMotorB, velocidad, channelB);
  Serial.println("Retrocediendo...");
}

void girarIzquierda(int velocidad = 255) {
  moveMotorBackward(pinMotorA, velocidad, channelA);
  moveMotorForward(pinMotorB, velocidad, channelB);
  Serial.println("Girando izquierda...");
}

void girarDerecha(int velocidad = 255) {
  moveMotorForward(pinMotorA, velocidad, channelA);
  moveMotorBackward(pinMotorB, velocidad, channelB);
  Serial.println("Girando derecha...");
}

static bool giroIzq = true;
void fBuscar() {
  detener();
  delay(50);
  if (giroIzq) girarIzquierda(255);
  else girarDerecha(255);
  giroIzq = !giroIzq;
  delay(300);
  detener();
}

void fRetroceder() {
  detener();
  delay(100);
  retroceder(250);
  delay(800);
  detener();
  delay(100);
}

void ejecutarMovimiento(Movimiento nuevoMov) {
  if (nuevoMov == movActual) return;
  movActual = nuevoMov;
  ultimoCambio = millis();

  switch (movActual) {
    case RETROCEDER: fRetroceder(); break;
    case AVANZAR: avanzar(); break;
    case GIRO_IZQ: girarIzquierda(150); break;
    case GIRO_DER: girarDerecha(150); break;
    case BUSCAR: fBuscar(); break;
  }
}

void loop() {
  int negroIzq = analogRead(sensorIzquierdo);
  int negroDer = analogRead(sensorDerecho);
  distanciaIzq = medirDistancia(trigIzq, echoIzq);
  delay(40);
  distanciaFront = medirDistancia(trigFront, echoFront);
  delay(40);
  distanciaDer = medirDistancia(trigDer, echoDer);
  delay(40);

  Serial.print("  Izq: "); Serial.print(distanciaIzq);
  Serial.print("  Front: "); Serial.print(distanciaFront);
  Serial.print("  Der: "); Serial.println(distanciaDer);

  Movimiento nuevoMov = movActual;

  if (negroIzq > 1000 || negroDer > 1000) {
    if (movActual != RETROCEDER) {
      Serial.println("Línea detectada → Prioridad RETROCEDER");
      ejecutarMovimiento(RETROCEDER);
    }
    return;
  }

  if (distanciaFront <= 17) {
    nuevoMov = AVANZAR;
  } else if (distanciaIzq <= 15 && distanciaIzq < distanciaDer) {
    nuevoMov = GIRO_IZQ;
  } else if (distanciaDer <= 15 && distanciaDer < distanciaIzq) {
    nuevoMov = GIRO_DER;
  } else {
    nuevoMov = BUSCAR;
  }

  if (millis() - ultimoCambio > tiempoMin) {
    ejecutarMovimiento(nuevoMov);
  }
  delay(50);
}
