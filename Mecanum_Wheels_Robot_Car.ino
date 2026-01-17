#include <SoftwareSerial.h>

// Константы для пинов
#define BT_RX A0
#define BT_TX A1
#define TRIG_PIN A3
#define ECHO_PIN A2
#define PWM2A 11      // M1 motor
#define PWM2B 3       // M2 motor  
#define PWM0A 6       // M3 motor 
#define PWM0B 5       // M4 motor
#define DIR_CLK 4     // Data input clock line
#define DIR_EN 7      // Enable L293D
#define DIR_DATA 8    // Data line
#define DIR_LATCH 12  // Output latch clock

// Направления движения (оптимизированы для 4-х приводных Mecanum)
const byte MOVE_FORWARD = 0x27;     // Вперед
const byte MOVE_BACKWARD = 0xD8;    // Назад
const byte LEFT_MOVE = 0x74;        // Влево
const byte RIGHT_MOVE = 0x8B;       // Вправо
const byte LEFT_ROTATE = 0x6A;      // Поворот налево
const byte RIGHT_ROTATE = 0x95;     // Поворот направо
const byte UPPER_LEFT = 0x24;       // Вперед-влево
const byte UPPER_RIGHT = 0x03;      // Вперед-вправо
const byte LOWER_LEFT = 0x50;       // Назад-влево
const byte LOWER_RIGHT = 0x88;      // Назад-вправо
const byte DRIFT_LEFT = 0x14;       // Дрифт влево
const byte DRIFT_RIGHT = 0x0A;      // Дрифт вправо
const byte STOP = 0x00;             // Стоп

// Глобальные переменные
SoftwareSerial bluetooth(BT_RX, BT_TX);
volatile int frontDistance = 0;
volatile boolean avoidanceFlag = true;
unsigned long lastCommandTime = 0;
const unsigned long COMMAND_TIMEOUT = 300; // Таймаут команды в мс

// Скорости моторов (0-255)
byte motorSpeeds[4] = {200, 200, 200, 200}; // [M1, M2, M3, M4]

// Буфер для Bluetooth
char btBuffer[32];
byte btIndex = 0;

void setup() {
  // Инициализация последовательных портов
  bluetooth.begin(9600);
  Serial.begin(9600);
  
  // Настройка пинов
  pinMode(DIR_CLK, OUTPUT);
  pinMode(DIR_DATA, OUTPUT);
  pinMode(DIR_EN, OUTPUT);
  pinMode(DIR_LATCH, OUTPUT);
  pinMode(PWM0B, OUTPUT);
  pinMode(PWM0A, OUTPUT);
  pinMode(PWM2A, OUTPUT);
  pinMode(PWM2B, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  
  // Включение L293D
  digitalWrite(DIR_EN, HIGH);
  
  Serial.println("Mecanum Robot Ready");
}

void setMotorDirection(byte direction) {
  digitalWrite(DIR_LATCH, LOW);
  shiftOut(DIR_DATA, DIR_CLK, MSBFIRST, direction);
  digitalWrite(DIR_LATCH, HIGH);
}

void setMotorSpeeds() {
  analogWrite(PWM2A, motorSpeeds[0]);  // M1
  analogWrite(PWM2B, motorSpeeds[1]);  // M2
  analogWrite(PWM0A, motorSpeeds[2]);  // M3
  analogWrite(PWM0B, motorSpeeds[3]);  // M4
}

void move(byte direction) {
  setMotorDirection(direction);
  setMotorSpeeds();
  lastCommandTime = millis();
}

void stopMotors() {
  setMotorDirection(STOP);
  analogWrite(PWM2A, 0);
  analogWrite(PWM2B, 0);
  analogWrite(PWM0A, 0);
  analogWrite(PWM0B, 0);
}

float getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  
  long duration = pulseIn(ECHO_PIN, HIGH, 30000); // Таймаут 30ms
  if (duration == 0) return 999.0; // Нет отклика
  
  return duration * 0.034 / 2.0; // см
}

void processUltrasonicAvoidance() {
  frontDistance = getDistance();
  
  if (frontDistance > 0 && frontDistance <= 45) {
    if (frontDistance <= 20) {
      avoidanceFlag = !avoidanceFlag;
      stopMotors();
      delay(250);
      move(MOVE_BACKWARD);
      delay(200);
      stopMotors();
      delay(250);
      
      if (avoidanceFlag) {
        move(LEFT_ROTATE);
      } else {
        move(RIGHT_ROTATE);
      }
      delay(100);
    } else {
      stopMotors();
      delay(250);
      if (avoidanceFlag) {
        move(LEFT_ROTATE);
      } else {
        move(RIGHT_ROTATE);
      }
      delay(100);
    }
    stopMotors();
    delay(250);
  } else {
    move(MOVE_FORWARD);
  }
}

void processUltrasonicFollow() {
  frontDistance = getDistance();
  
  if (frontDistance >= 0 && frontDistance <= 10) {
    move(MOVE_BACKWARD);
  } else if (frontDistance > 10 && frontDistance <= 15) {
    stopMotors();
  } else {
    // Двигаться вперед с меньшей скоростью для плавности
    byte followSpeeds[4] = {170, 170, 170, 170};
    memcpy(motorSpeeds, followSpeeds, sizeof(followSpeeds));
    move(MOVE_FORWARD);
  }
}

void processBluetoothCommand(char cmd) {
  // Возвращаем стандартные скорости
  byte defaultSpeeds[4] = {200, 200, 200, 200};
  memcpy(motorSpeeds, defaultSpeeds, sizeof(defaultSpeeds));
  
  switch(cmd) {
    case 'A': move(MOVE_FORWARD); break;
    case 'B': move(MOVE_BACKWARD); break;
    case 'C': move(LEFT_MOVE); break;
    case 'D': move(RIGHT_MOVE); break;
    case 'E': move(LEFT_ROTATE); break;
    case 'F': move(RIGHT_ROTATE); break;
    case 'G': move(UPPER_LEFT); break;
    case 'H': move(UPPER_RIGHT); break;
    case 'I': move(LOWER_LEFT); break;
    case 'J': move(LOWER_RIGHT); break;
    case 'K': move(DRIFT_LEFT); break;
    case 'L': move(DRIFT_RIGHT); break;
    case 'T': processUltrasonicAvoidance(); break;
    case 'W': processUltrasonicFollow(); break;
    case 'S': stopMotors(); break;
    
    // Команды регулировки скорости
    case '1': motorSpeeds[0] = 100; break; // M1
    case '2': motorSpeeds[1] = 100; break; // M2
    case '3': motorSpeeds[2] = 100; break; // M3
    case '4': motorSpeeds[3] = 100; break; // M4
    case '5': for(int i=0; i<4; i++) motorSpeeds[i] = 255; break; // Max speed
    
    default: stopMotors(); break;
  }
  
  Serial.print("Command: ");
  Serial.println(cmd);
}

void loop() {
  // Чтение Bluetooth
  if (bluetooth.available()) {
    char c = bluetooth.read();
    
    // Простая проверка команды (символ + Enter или одиночный символ)
    if (c == '\n' || c == '\r') {
      if (btIndex > 0) {
        btBuffer[btIndex] = '\0';
        processBluetoothCommand(btBuffer[0]);
        btIndex = 0;
      }
    } else if (btIndex < sizeof(btBuffer) - 1) {
      btBuffer[btIndex++] = c;
    }
  }
  
  // Автостоп при таймауте команды
  if (millis() - lastCommandTime > COMMAND_TIMEOUT) {
    stopMotors();
  }
  
  // Небольшая задержка для стабильности
  delay(10);
}
