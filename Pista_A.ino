// =================== CONFIGURACIÓN GENERAL ===================
#include <Wire.h>
#include <Servo.h>
#include <LiquidCrystal_I2C.h>

// --- Pantalla LCD ---
LiquidCrystal_I2C lcd(0x27, 16, 2); // si no prende, probar con 0x3F

// --- Servos ---
Servo servoRadar;      // servo que mueve el sensor ultrasónico
Servo servoCompuerta;  // servo que abre y cierra la compuerta
const int SERVO_RADAR_PIN = 11;
const int SERVO_COMPUERTA_PIN = 10; // cambiar si se conecta en otro pin

// --- Sensores ultrasónicos ---
// Sensor frontal (paredes o banderas)
#define TRIG1 8
#define ECHO1 9
// Sensor en la compuerta (pelota)
#define TRIG2 A2
#define ECHO2 A3

// --- Sensor de color ---
const int TCS_S0  = 2;
const int TCS_S1  = 3;
const int TCS_S2  = 4;
const int TCS_S3  = 5;
const int TCS_OUT = 6;

// --- Motores (L298N) ---
const int ENA = 7;
const int IN1 = 12;
const int IN2 = 13;
const int IN3 = A0;
const int IN4 = A1;
const int ENB = A4;

// --- Velocidades y tiempos (ajustar en pruebas reales) ---
int V_CRUCERO = 160;
int V_GIRO = 180;
int V_KICK = 200;
int T_CELL_MS = 1000;   // tiempo para recorrer una casilla (30x30 cm)
int T_TURN90_MS = 500;  // tiempo aproximado para girar 90°
int T_DROP_MS = 400;
int T_KICK_MS = 300;
int T_REPOS_MS = 300;

// --- Servo radar ---
const int ANG_LEFT = 45;
const int ANG_CENTER = 90;
const int ANG_RIGHT = 135;
const int SERVO_SETTLE_MS = 200;
const float DETECT_THRESH_CM = 5.0; // distancia de detección (5 cm)

// --- Sensor de color (lectura) ---
unsigned long T_SAMPLE_US = 3000;

// --- Sensor de pelota ---
float BALL_CATCH_CM = 10.0;

// =================== ESTRUCTURAS ===================
struct RGBf { float r, g, b; };
enum Accion { ACC_NONE=-1, ACC_HOLD=0, ACC_KICK=1, ACC_DROP=2, ACC_BONUS=3 };
enum ColorFlag { C_NINGUNO=0, C_VERDE=1, C_ROJO=2, C_CELESTE=3, C_AMARILLO=4 };

// =================== UMBRALES DE COLOR ===================
float TH_Y_R = 0.36, TH_Y_G = 0.36, TH_Y_B = 0.28;
float TH_C_G = 0.34, TH_C_B = 0.34, TH_C_R = 0.30;
float TH_RO_R = 0.45;
float TH_V_G = 0.45;
float EPS = 0.03;

// =================== FUNCIONES BASE ===================
Accion accionDe(ColorFlag cf){
  if (cf == C_VERDE) return ACC_HOLD;
  if (cf == C_AMARILLO) return ACC_KICK;
  if (cf == C_CELESTE) return ACC_DROP;
  if (cf == C_ROJO) return ACC_BONUS;
  return ACC_NONE;
}

// =================== MOTORES ===================
void motorIzq(int v){
  v = constrain(v, -255, 255);
  if (v >= 0){ digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW); analogWrite(ENA,v); }
  else { digitalWrite(IN1,LOW); digitalWrite(IN2,HIGH); analogWrite(ENA,-v); }
}

void motorDer(int v){
  v = constrain(v, -255, 255);
  if (v >= 0){ digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW); analogWrite(ENB,v); }
  else { digitalWrite(IN3,LOW); digitalWrite(IN4,HIGH); analogWrite(ENB,-v); }
}

void motor(int L,int R){ motorIzq(L); motorDer(R); }
void parar(){ motor(0,0); }

// =================== ULTRASÓNICOS ===================
float medirDistanciaCM(int trigPin, int echoPin){
  digitalWrite(trigPin,LOW); delayMicroseconds(2);
  digitalWrite(trigPin,HIGH); delayMicroseconds(10);
  digitalWrite(trigPin,LOW);
  long dur = pulseIn(echoPin,HIGH,30000);
  if(dur == 0) return 999;
  return dur * 0.0343 / 2;
}

// =================== SENSOR DE COLOR ===================
inline void tcsSelectRed(){ digitalWrite(TCS_S2,LOW); digitalWrite(TCS_S3,LOW); }
inline void tcsSelectBlue(){ digitalWrite(TCS_S2,LOW); digitalWrite(TCS_S3,HIGH); }
inline void tcsSelectGreen(){ digitalWrite(TCS_S2,HIGH); digitalWrite(TCS_S3,HIGH); }
inline void tcsScale20pct(){ digitalWrite(TCS_S0,HIGH); digitalWrite(TCS_S1,LOW); }

RGBf readNorm(){
  tcsSelectRed(); delayMicroseconds(200); unsigned long fR = pulseIn(TCS_OUT,HIGH,3000);
  tcsSelectGreen(); delayMicroseconds(200); unsigned long fG = pulseIn(TCS_OUT,HIGH,3000);
  tcsSelectBlue(); delayMicroseconds(200); unsigned long fB = pulseIn(TCS_OUT,HIGH,3000);
  float sum = fR+fG+fB; if(sum<1) sum=1;
  return {fR/sum, fG/sum, fB/sum};
}

ColorFlag clasificar(const RGBf& x){
  if(x.r > TH_RO_R && x.r > x.g+EPS && x.r > x.b+EPS) return C_ROJO;
  if(x.g > TH_V_G && x.g > x.r+EPS && x.g > x.b+EPS) return C_VERDE;
  if(x.r > TH_Y_R && x.g > TH_Y_G && x.b < TH_Y_B - EPS) return C_AMARILLO;
  if(x.g > TH_C_G && x.b > TH_C_B && x.r < TH_C_R + EPS) return C_CELESTE;
  return C_NINGUNO;
}

// =================== RADAR ===================
bool radarConfirmar(float umbral, float& dDer, float& dIzq){
  servoRadar.write(ANG_RIGHT); delay(SERVO_SETTLE_MS);
  dDer = medirDistanciaCM(TRIG1,ECHO1);
  servoRadar.write(ANG_LEFT); delay(SERVO_SETTLE_MS);
  dIzq = medirDistanciaCM(TRIG1,ECHO1);
  servoRadar.write(ANG_CENTER); delay(100);
  return ((dDer>0 && dDer<=umbral) || (dIzq>0 && dIzq<=umbral));
}

// =================== ACCIONES ===================
void accionHold(){
  lcd.clear(); lcd.print("HOLD: atrapando");
  while(true){
    float d = medirDistanciaCM(TRIG2,ECHO2);
    if(d <= BALL_CATCH_CM) break;
    motor(V_CRUCERO,V_CRUCERO);
  }
  parar();
  servoCompuerta.write(40); // cerrar cajita
  delay(400);
  servoCompuerta.write(90); // volver al centro
}

void accionDrop(){
  lcd.clear(); lcd.print("DROP: soltando");
  motor(-V_CRUCERO,-V_CRUCERO);
  delay(T_DROP_MS);
  parar();
  servoCompuerta.write(120); // abrir compuerta
  delay(500);
  servoCompuerta.write(90);
}

void accionKick(){
  lcd.clear(); lcd.print("KICK: empujando");
  motor(V_KICK,V_KICK);
  delay(T_KICK_MS);
  parar();
  motor(V_CRUCERO,V_CRUCERO);
  delay(T_REPOS_MS);
  parar();
}

// =================== MOVIMIENTO CONTROLADO ===================
bool avanzarVigilando(int ms, int v){
  unsigned long t0 = millis();
  while(millis()-t0 < (unsigned long)ms){
    float d = medirDistanciaCM(TRIG1,ECHO1);
    if(d>0 && d<=DETECT_THRESH_CM){
      parar();
      lcd.clear(); lcd.print("Objeto cerca");
      float dDer,dIzq;
      bool persiste = radarConfirmar(DETECT_THRESH_CM,dDer,dIzq);
      if(persiste){
        lcd.setCursor(0,1); lcd.print("Confirmado");
        return false;
      } else {
        lcd.setCursor(0,1); lcd.print("Falso aviso");
      }
    }
    motor(v,v);
    delay(20);
  }
  parar();
  return true;
}

void girarDerecha90(){ motor(V_GIRO,-V_GIRO); delay(T_TURN90_MS); parar(); }
void girarIzquierda90(){ motor(-V_GIRO,V_GIRO); delay(T_TURN90_MS); parar(); }

// =================== SETUP ===================
void setup(){
  Serial.begin(115200);
  lcd.init(); lcd.backlight();
  lcd.setCursor(0,0); lcd.print("Pista A lista");
  lcd.setCursor(0,1); lcd.print("Iniciando...");

  pinMode(TRIG1,OUTPUT); pinMode(ECHO1,INPUT);
  pinMode(TRIG2,OUTPUT); pinMode(ECHO2,INPUT);
  pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  pinMode(ENA,OUTPUT); pinMode(ENB,OUTPUT);
  pinMode(TCS_S0,OUTPUT); pinMode(TCS_S1,OUTPUT);
  pinMode(TCS_S2,OUTPUT); pinMode(TCS_S3,OUTPUT);
  pinMode(TCS_OUT,INPUT);

  servoRadar.attach(SERVO_RADAR_PIN);
  servoCompuerta.attach(SERVO_COMPUERTA_PIN);
  servoRadar.write(ANG_CENTER);
  servoCompuerta.write(90);
  tcsScale20pct();
  delay(1000);
  lcd.clear(); lcd.print("Listo para iniciar");
  delay(700);
}

// =================== LOOP ===================
void loop(){
  for(int i=1;i<=10;i++){
    lcd.clear();
    lcd.setCursor(0,0); lcd.print("Casilla "); lcd.print(i);

    bool libre = avanzarVigilando(T_CELL_MS, V_CRUCERO);
    if(!libre){
      lcd.setCursor(0,1); lcd.print("Objeto detectado");
      delay(1000);
    } else {
      lcd.setCursor(0,1); lcd.print("Camino libre");
    }

    RGBf x = readNorm();
    ColorFlag cf = clasificar(x);
    Accion ac = accionDe(cf);

    if(cf != C_NINGUNO){
      lcd.clear(); lcd.setCursor(0,0);
      lcd.print("Color: ");
      if(cf==C_VERDE) lcd.print("Verde");
      if(cf==C_AMARILLO) lcd.print("Amarillo");
      if(cf==C_CELESTE) lcd.print("Celeste");
      if(cf==C_ROJO) lcd.print("Rojo");
      lcd.setCursor(0,1);

      if(ac == ACC_HOLD){ lcd.print("Acc: HOLD"); accionHold(); }
      if(ac == ACC_KICK){ lcd.print("Acc: KICK"); accionKick(); }
      if(ac == ACC_DROP){ lcd.print("Acc: DROP"); accionDrop(); }
      if(ac == ACC_BONUS){ lcd.print("Acc: BONUS"); }
    }

    if(i==3) girarDerecha90();
    if(i==5) girarIzquierda90();
    if(i==8) girarDerecha90();
  }

  lcd.clear(); lcd.print("Recorrido listo!");
  parar();
  while(1);
}
