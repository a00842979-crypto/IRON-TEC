//Reto RoBorregos Principiantes 2025 - Pista C
//Autora: Natalia Salas
//Función: Laberinto autónomo con detección de color, paredes, radar ultrasónico, memoria 4x4,LCD I2C y calibración EEPROM.

#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>

// -------------------- PINES --------------------
#define SERVO_RADAR 6
#define TRIG_FRONT 9
#define ECHO_FRONT 10
#define TRIG_RADAR 4
#define ECHO_RADAR 5
#define BTN_PIN A0

// Motores L298N
#define ENA 7
#define IN1 8
#define IN2 12
#define IN3 13
#define IN4 14 // A0 físico
#define ENB 15 // A1 físico

// Sensor color TCS3200
#define S0 2
#define S1 3
#define S2 16
#define S3 17
#define OUT 18

// -------------------- OBJETOS --------------------
Servo servoRadar;
LiquidCrystal_I2C lcd(0x27, 16, 2);

// -------------------- VARIABLES GLOBALES --------------------
long duration, distanceFront, distanceSide;
int colorRGB[3];
int colorRef[6][3];  // Verde, Rojo, Amarillo, Azul, Rosa, Negro
String colorNames[6] = {"Verde", "Rojo", "Amarillo", "Azul", "Rosa", "Negro"};
int visitado[4][4];
int posX = 0, posY = 0, orientacion = 0; // 0=Norte,1=Este,2=Sur,3=Oeste
unsigned long lastLCDUpdate = 0;
bool mostrarColor = true;
bool calibrando = false;

// -------------------- CONFIGURACIÓN --------------------
void setup() {
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  pinMode(TRIG_FRONT, OUTPUT); pinMode(ECHO_FRONT, INPUT);
  pinMode(TRIG_RADAR, OUTPUT); pinMode(ECHO_RADAR, INPUT);
  pinMode(BTN_PIN, INPUT_PULLUP);

  pinMode(S0, OUTPUT); pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT); pinMode(S3, OUTPUT);
  pinMode(OUT, INPUT);
  digitalWrite(S0, HIGH); digitalWrite(S1, LOW); // Escala 20%

  servoRadar.attach(SERVO_RADAR);
  lcd.init(); lcd.backlight();

  lcd.setCursor(0, 0); lcd.print("RoBorregos 2025");
  lcd.setCursor(0, 1); lcd.print("Pista C - Laberinto");
  delay(2000);

  // Determinar modo
  if (digitalRead(BTN_PIN) == LOW) {
    calibrando = true;
    calibrarColores();
  } else {
    cargarEEPROM();
  }

  lcd.clear();
  lcd.print("Listo para competir");
  lcd.setCursor(0, 1);
  lcd.print("Presiona boton...");
  while (digitalRead(BTN_PIN) != LOW);
  lcd.clear(); lcd.print("Inicio!");
  delay(500);
}

//                FUNCIONES DE COLOR (TCS3200)
void leerColor(int *rgb) {
  digitalWrite(S2, LOW); digitalWrite(S3, LOW);
  rgb[0] = pulseIn(OUT, LOW);
  digitalWrite(S2, HIGH); digitalWrite(S3, HIGH);
  rgb[1] = pulseIn(OUT, LOW);
  digitalWrite(S2, LOW); digitalWrite(S3, HIGH);
  rgb[2] = pulseIn(OUT, LOW);
}

int detectarColor() {
  int rgb[3];
  leerColor(rgb);
  int mejor = 0;
  long mejorDif = 999999;
  for (int i = 0; i < 6; i++) {
    long dif = abs(rgb[0] - colorRef[i][0]) +
               abs(rgb[1] - colorRef[i][1]) +
               abs(rgb[2] - colorRef[i][2]);
    if (dif < mejorDif) { mejorDif = dif; mejor = i; }
  }
  return mejor;
}

void calibrarColores() {
  lcd.clear();
  lcd.print("Modo Calibracion");
  delay(1500);

  for (int i = 0; i < 6; i++) {
    lcd.clear();
    lcd.print("Color: ");
    lcd.print(colorNames[i]);
    lcd.setCursor(0, 1);
    lcd.print("Presiona boton...");
    while (digitalRead(BTN_PIN) != LOW);
    delay(300);

    long sumR=0,sumG=0,sumB=0;
    for (int j = 0; j < 10; j++) {
      int rgb[3];
      leerColor(rgb);
      sumR += rgb[0]; sumG += rgb[1]; sumB += rgb[2];
      delay(50);
    }
    colorRef[i][0] = sumR/10;
    colorRef[i][1] = sumG/10;
    colorRef[i][2] = sumB/10;

    EEPROM.put(i*6, colorRef[i]);
    lcd.clear(); lcd.print("Guardado!");
    delay(600);
  }

  lcd.clear();
  lcd.print("Calibracion lista");
  delay(1500);
}

void cargarEEPROM() {
  for (int i = 0; i < 6; i++) {
    EEPROM.get(i*6, colorRef[i]);
  }
}

//                FUNCIONES DE ULTRASONIDO
long medirDistancia(int trig, int echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  return pulseIn(echo, HIGH) * 0.034 / 2;
}

//                CONTROL DE MOTORES
void mover(int velIzq, int velDer) {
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

//                NAVEGACIÓN Y DECISIONES
void avanzar() {
  distanceFront = medirDistancia(TRIG_FRONT, ECHO_FRONT);
  if (distanceFront < 10) {
    detener();
    decidirGiro();
  } else {
    mover(140, 140);
  }
}

void decidirGiro() {
  detener();
  servoRadar.write(30); delay(400);
  long distIzq = medirDistancia(TRIG_RADAR, ECHO_RADAR);
  servoRadar.write(150); delay(400);
  long distDer = medirDistancia(TRIG_RADAR, ECHO_RADAR);
  servoRadar.write(90);

  if (distIzq > 10 && distIzq > distDer) {
    girarIzquierda();
  } else if (distDer > 10) {
    girarDerecha();
  } else {
    girar180();
  }
}

void girarIzquierda() {
  mover(-130, 130);
  delay(400);
  mover(0, 0);
  orientacion = (orientacion + 3) % 4;
}

void girarDerecha() {
  mover(130, -130);
  delay(400);
  mover(0, 0);
  orientacion = (orientacion + 1) % 4;
}

void girar180() {
  mover(130, -130);
  delay(800);
  mover(0, 0);
  orientacion = (orientacion + 2) % 4;
}

//                GESTIÓN DE VISITAS Y COLORES
void registrarVisita() {
  visitado[posY][posX] = 1;
}

void moverCoordenadas() {
  if (orientacion == 0) posY--;
  if (orientacion == 1) posX++;
  if (orientacion == 2) posY++;
  if (orientacion == 3) posX--;
  posX = constrain(posX, 0, 3);
  posY = constrain(posY, 0, 3);
}

//                ACTUALIZAR LCD
void actualizarLCD(String colorDetectado, String estado) {
  unsigned long now = millis();
  if (now - lastLCDUpdate > 2000) {
    mostrarColor = !mostrarColor;
    lcd.clear();
    if (mostrarColor) {
      lcd.print("Color: "); lcd.print(colorDetectado);
    } else {
      lcd.print("Estado: "); lcd.print(estado);
    }
    lastLCDUpdate = now;
  }
}

//                LOOP PRINCIPAL
void loop() {
  int color = detectarColor();
  String colorStr = colorNames[color];

  actualizarLCD(colorStr, "Avanzando");

  if (colorStr == "Rojo") {
    detener();
    lcd.clear();
    lcd.print("META ALCANZADA!");
    while (true);
  }

  // Registrar color y movimiento
  registrarVisita();
  moverCoordenadas();
  delay(200);
  avanzar();
}
