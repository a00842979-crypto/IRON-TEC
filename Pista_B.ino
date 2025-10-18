//Reto RoBorregos Principiantes 2025 - Pista B
//Autor: Natalia Salas
//Descripción: Seguidor de línea con control PID adaptativo, detección de bifurcación amarilla, bonus automático (línea blanca sobre negro), y display LCD I2C.

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// -------------------- LCD --------------------
LiquidCrystal_I2C lcd(0x27, 16, 2);

// -------------------- Pines sensores KY-033 --------------------
#define SENSOR_IZQ A2
#define SENSOR_CEN A3
#define SENSOR_DER A4

// -------------------- Motores L298N --------------------
#define ENA 7
#define IN1 8
#define IN2 12
#define IN3 13
#define IN4 A0
#define ENB A1

// -------------------- Constantes PID --------------------
float Kp = 25.0;
float Ki = 0.0;
float Kd = 8.0;

// -------------------- Velocidades --------------------
int baseSpeed = 160;
int minSpeed = 120;
int maxSpeed = 255;

// -------------------- Variables PID --------------------
float error = 0, lastError = 0, integral = 0, derivative = 0, outputPID = 0;

// -------------------- Variables de sensores --------------------
int lecturaIzq, lecturaCen, lecturaDer;
float umbralNegro = 600;   // valor fijo para negro
float umbralBlanco = 300;  // valor fijo para blanco
bool modoInvertido = false; // bonus activo = línea blanca sobre negro
bool bifurcacionDetectada = false;

// -------------------- Tiempo --------------------
unsigned long lastPIDTime = 0;
unsigned long lastLCDUpdate = 0;
unsigned long lastStableTime = 0;
bool mostrarPID = false;

//                    CONFIGURACIÓN INICIAL
void setup() {
  pinMode(SENSOR_IZQ, INPUT);
  pinMode(SENSOR_CEN, INPUT);
  pinMode(SENSOR_DER, INPUT);

  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("RoBorregos 2025");
  lcd.setCursor(0, 1);
  lcd.print("Pista B - Setup");
  delay(2000);
  lcd.clear();
  lcd.print("Calibrando...");
  delay(1000);

  // Valores fijos calibrados a 2 cm de altura
  umbralNegro = 600;   // superficie negra
  umbralBlanco = 300;  // superficie blanca

  lcd.clear();
  lcd.print("Listo p/ Competir");
  lcd.setCursor(0, 1);
  lcd.print("Presiona Start!");
  delay(2000);
  lcd.clear();
}

//                    FUNCIONES DE MOTORES
void moverMotores(int velIzq, int velDer) {
  velIzq = constrain(velIzq, -255, 255);
  velDer = constrain(velDer, -255, 255);

  if (velIzq >= 0) { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); }
  else { digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); }

  if (velDer >= 0) { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); }
  else { digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); }

  analogWrite(ENA, abs(velIzq));
  analogWrite(ENB, abs(velDer));
}

void detener() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

//                    LECTURA DE SENSORES
void leerSensores() {
  lecturaIzq = analogRead(SENSOR_IZQ);
  lecturaCen = analogRead(SENSOR_CEN);
  lecturaDer = analogRead(SENSOR_DER);
}

// Determinar posición del robot respecto a la línea
float calcularError() {
  int izq = (lecturaIzq > umbralNegro) ? 1 : 0;
  int cen = (lecturaCen > umbralNegro) ? 1 : 0;
  int der = (lecturaDer > umbralNegro) ? 1 : 0;

  // En modo bonus invertido, se invierte la lógica
  if (modoInvertido) {
    izq = (lecturaIzq < umbralBlanco) ? 1 : 0;
    cen = (lecturaCen < umbralBlanco) ? 1 : 0;
    der = (lecturaDer < umbralBlanco) ? 1 : 0;
  }

  if (izq == 1 && cen == 0 && der == 0) return -1;  // línea a la izquierda
  if (izq == 1 && cen == 1 && der == 0) return -0.5;
  if (izq == 0 && cen == 1 && der == 0) return 0;
  if (izq == 0 && cen == 1 && der == 1) return 0.5;
  if (izq == 0 && cen == 0 && der == 1) return 1;

  // fuera de línea → mantener última dirección
  return lastError;
}

//                      CONTROL PID
void computePID() {
  unsigned long now = millis();
  if (now - lastPIDTime >= 15) { // cada 15 ms
    error = calcularError();
    integral += error;
    derivative = error - lastError;
    outputPID = Kp * error + Ki * integral + Kd * derivative;
    lastError = error;
    lastPIDTime = now;
  }
}

//                    SEGUIDOR DE LÍNEA
void seguirLinea() {
  computePID();

  int leftSpeed = baseSpeed + outputPID;
  int rightSpeed = baseSpeed - outputPID;

  // PID adaptativo: ajustar velocidad según error
  if (abs(error) < 0.3) {
    if (millis() - lastStableTime > 500) {
      baseSpeed = min(baseSpeed + 10, maxSpeed);
      lastStableTime = millis();
    }
  } else if (abs(error) > 0.7) {
    baseSpeed = max(baseSpeed - 10, minSpeed);
    lastStableTime = millis();
  }

  moverMotores(leftSpeed, rightSpeed);
}

//                    DETECCIÓN DE BIFURCACIÓN
void detectarBifurcacion() {
  // si los tres sensores ven negro al mismo tiempo → bifurcación
  if (lecturaIzq > umbralNegro && lecturaCen > umbralNegro && lecturaDer > umbralNegro) {
    bifurcacionDetectada = true;
    lcd.clear();
    lcd.print("Bifurcacion!");
    delay(200);
    activarBonus();
  }
}

//                    MODO BONUS (INVERTIDO)
void activarBonus() {
  if (!modoInvertido) {
    modoInvertido = true;
    lcd.clear();
    lcd.print("BONUS ACTIVADO!");
    delay(1000);
  }
}

//                    FIN DE PISTA
bool detectarFin() {
  // si los tres sensores detectan valores altos constantes → rojo (fin)
  if (lecturaIzq > 800 && lecturaCen > 800 && lecturaDer > 800) {
    detener();
    lcd.clear();
    lcd.print("Fin de Pista!");
    lcd.setCursor(0, 1);
    lcd.print("META ALCANZADA");
    while (true); // detener completamente
  }
  return false;
}

//                    ACTUALIZAR LCD
void actualizarLCD() {
  unsigned long now = millis();
  if (now - lastLCDUpdate > 1000) {
    lcd.clear();
    if (mostrarPID) {
      lcd.print("Err:");
      lcd.print(error, 2);
      lcd.setCursor(0, 1);
      lcd.print("Out:");
      lcd.print(outputPID, 1);
    } else {
      if (modoInvertido) lcd.print("Modo: Bonus");
      else lcd.print("Modo: Base");
      lcd.setCursor(0, 1);
      if (bifurcacionDetectada) lcd.print("Bifurcacion");
      else lcd.print("Siguiendo linea");
    }
    mostrarPID = !mostrarPID;
    lastLCDUpdate = now;
  }
}

//                    LOOP PRINCIPAL
void loop() {
  leerSensores();
  detectarBifurcacion();
  seguirLinea();
  detectarFin();
  actualizarLCD();
}
