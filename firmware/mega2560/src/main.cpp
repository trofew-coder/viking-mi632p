// firmware/mega2560/src/main.cpp
// Протокол v3: $CMD;ARGS*CS\n (XOR-контрольная сумма)
// От 29.11.2026:
// - USB Serial (пины 0/1) — для отладки через USB
// - Serial2 (пины 16/17) — резерв для UART с Pi
// - Ethernet W5100 на SPI (пины 50-53) — HTTP JSON API
// - LCD временно отключён (I2C зависает если нет устройства)

#include <Arduino.h>
#include <Ethernet.h>
#include <SPI.h>

// --- Ethernet W5100 (SPI пины Mega 50-53) ---
static byte mymac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
static IPAddress myip(192, 168, 1, 2);
static IPAddress gwip(192, 168, 1, 1);
EthernetServer ethServer(80);

// --- ESC через Timer1 (пины 11=OC1A, 12=OC1B) ---
const int PIN_ESC_LEFT  = 11;
const int PIN_ESC_RIGHT = 12;
const int PIN_SERVO1 = 5;
const int PIN_SERVO2 = 4;
const int PIN_RELAY1 = 47;
const int PIN_RELAY2 = 48;
const int PIN_BLADE  = 49;
const int PIN_BUMP_F = 30, PIN_BUMP_R = 31;
const int PIN_TILT_L = 32, PIN_TILT_R = 33;
const int PIN_BATT   = A0, PIN_LED_OK = 13;

const unsigned long HEARTBEAT_TIMEOUT_MS = 2000;
const unsigned long SENSORS_REPORT_MS    = 5000;
const int BATT_DIV_RATIO = 11;

// ESC параметры
const int ESC_NEUTRAL = 1500;
const int ESC_MIN     = 1000;
const int ESC_MAX     = 2000;
const unsigned long TIMER1_TOP = 20000 - 1;

// Софт-сервы
const unsigned long SERVO_PULSE_PERIOD = 20000;
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2300;

// Буфер UART
char rxBuf[64];
uint8_t rxLen = 0;

// Состояние
unsigned long lastHB = 0, lastSR = 0;
bool systemSafe = true;
int16_t speedL = 0, speedR = 0;
bool _bladeOn = false;
char safeReason[32];
int clockH = 0, clockM = 0;
unsigned long clockLastSync = 0;

long remoteRot = 0;
char remoteEvt = 'R';
unsigned long remoteEvtAt = 0;

int servoAngle1 = 90, servoAngle2 = 90;
unsigned long servo1PulseStart = 0, servo2PulseStart = 0;

// --- ESC функции ---
void setESCLeft(int us) {
  us = constrain(us, ESC_MIN, ESC_MAX);
  OCR1A = (unsigned long)us * TIMER1_TOP / 10000UL;
}

void setESCRight(int us) {
  us = constrain(us, ESC_MIN, ESC_MAX);
  OCR1B = (unsigned long)us * TIMER1_TOP / 10000UL;
}

int16_t speedToUS(int16_t speed) {
  if (speed == 0) return ESC_NEUTRAL;
  if (speed > 0) return ESC_NEUTRAL + (int16_t)((float)speed / 255.0 * (ESC_MAX - ESC_NEUTRAL));
  return ESC_NEUTRAL + (int16_t)((float)speed / 255.0 * (ESC_NEUTRAL - ESC_MIN));
}

void setMotors(int16_t left, int16_t right) {
  left  = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  speedL = left; speedR = right;
  setESCLeft(speedToUS(left));
  setESCRight(speedToUS(right));
}

void setBlade(bool on) { _bladeOn = on; digitalWrite(PIN_BLADE, on ? HIGH : LOW); }
void setRelay1(bool on) { digitalWrite(PIN_RELAY1, on ? HIGH : LOW); }
void setRelay2(bool on) { digitalWrite(PIN_RELAY2, on ? HIGH : LOW); }

void emergencyStop(const char* reason) {
  setMotors(0, 0); setBlade(false); setRelay1(false); setRelay2(false);
  setESCLeft(ESC_NEUTRAL); setESCRight(ESC_NEUTRAL);
  systemSafe = false;
  strncpy(safeReason, reason, 31); safeReason[31] = '\0';
  Serial.print("SAFE;"); Serial.println(reason);
}

// --- Часы ---
void tickClock() {
  if (clockLastSync == 0) return;
  unsigned long elapsedMin = (millis() - clockLastSync) / 60000;
  if (elapsedMin == 0) return;
  unsigned long total = (unsigned long)clockH * 60 + clockM + elapsedMin;
  clockH = (total / 60) % 24; clockM = total % 60;
  clockLastSync += elapsedMin * 60000UL;
}

// --- Софт-сервы ---
void updateServos() {
  unsigned long now = micros();
  int us1 = SERVO_MIN_US + (int)((float)servoAngle1 / 180.0 * (SERVO_MAX_US - SERVO_MIN_US));
  int us2 = SERVO_MIN_US + (int)((float)servoAngle2 / 180.0 * (SERVO_MAX_US - SERVO_MIN_US));
  if (now - servo1PulseStart >= SERVO_PULSE_PERIOD) servo1PulseStart = now;
  if (now - servo2PulseStart >= SERVO_PULSE_PERIOD) servo2PulseStart = now;
  digitalWrite(PIN_SERVO1, (now - servo1PulseStart < (unsigned long)us1) ? HIGH : LOW);
  digitalWrite(PIN_SERVO2, (now - servo2PulseStart < (unsigned long)us2) ? HIGH : LOW);
}

// --- XOR-контрольная сумма ---
uint8_t xorChecksum(const char* s, uint8_t len) {
  uint8_t cs = 0;
  for (uint8_t i = 0; i < len; i++) cs ^= (uint8_t)s[i];
  return cs;
}

uint8_t parseHex2(const char* s) {
  uint8_t val = 0;
  for (uint8_t i = 0; i < 2; i++) {
    val <<= 4;
    char c = s[i];
    if (c >= '0' && c <= '9') val |= (c - '0');
    else if (c >= 'a' && c <= 'f') val |= (c - 'a' + 10);
    else if (c >= 'A' && c <= 'F') val |= (c - 'A' + 10);
  }
  return val;
}

// --- Протокол v3 ---
void processCommand(const char* cmd) {
  if (cmd[0] == '\0') return;
  
  // Пропускаем $ если есть
  const char* p = cmd;
  if (*p == '$') p++;
  
  lastHB = millis();
  digitalWrite(PIN_LED_OK, !digitalRead(PIN_LED_OK));

  char cmdCopy[64];
  strncpy(cmdCopy, p, 63); cmdCopy[63] = '\0';
  char* star = strchr(cmdCopy, '*');
  char* cmdType = cmdCopy;

  if (star) {
    *star = '\0';
    char* csStr = star + 1;
    if (strlen(csStr) >= 2) {
      uint8_t expectedCS = parseHex2(csStr);
      uint8_t realCS = xorChecksum(cmdCopy, strlen(cmdCopy));
      if (realCS != expectedCS) return;
    }
    char* semicolon = strchr(cmdCopy, ';');
    if (semicolon) {
      *semicolon = '\0';
      char* args = semicolon + 1;
      if (strcmp(cmdType, "DRV") == 0) {
        char* s2 = strchr(args, ';');
        if (!s2) { Serial.println("ERR;DRV_FORMAT"); return; }
        *s2 = '\0'; setMotors(atoi(args), atoi(s2 + 1)); Serial.println("ACK;DRV");
      } else if (strcmp(cmdType, "ESC") == 0) {
        char* s2 = strchr(args, ';');
        if (!s2) { Serial.println("ERR;ESC_FORMAT"); return; }
        *s2 = '\0'; setESCLeft(atoi(args)); setESCRight(atoi(s2 + 1));
        Serial.print("ACK;ESC;"); Serial.print(atoi(args)); Serial.print(";"); Serial.println(atoi(s2 + 1));
      } else if (strcmp(cmdType, "BLD") == 0) {
        setBlade(atoi(args) != 0); Serial.println("ACK;BLD");
      } else if (strcmp(cmdType, "HB") == 0) {
        if (!systemSafe) systemSafe = true;
        Serial.println("ACK;HB");
      } else if (strcmp(cmdType, "S1") == 0) {
        int a = constrain(atoi(args), 0, 180);
        servoAngle1 = a;
        Serial.print("ACK;S1;"); Serial.println(a);
      } else if (strcmp(cmdType, "S2") == 0) {
        int a = constrain(atoi(args), 0, 180);
        servoAngle2 = a;
        Serial.print("ACK;S2;"); Serial.println(a);
      } else if (strcmp(cmdType, "R1") == 0) {
        setRelay1(atoi(args) != 0);
        Serial.print("ACK;R1;"); Serial.println(atoi(args));
      } else if (strcmp(cmdType, "R2") == 0) {
        setRelay2(atoi(args) != 0);
        Serial.print("ACK;R2;"); Serial.println(atoi(args));
      } else if (strcmp(cmdType, "TIME") == 0) {
        char* i1 = strchr(args, ';');
        if (i1) {
          *i1 = '\0'; clockH = atoi(args); clockM = atoi(i1 + 1); clockLastSync = millis();
          char timeBuf[6];
          snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d", clockH, clockM);
          Serial.print("ACK;TIME;"); Serial.println(timeBuf);
        } else { Serial.println("ERR;TIME_FORMAT"); }
      } else if (strcmp(cmdType, "ROT") == 0) {
        remoteRot = atol(args);
      } else if (strcmp(cmdType, "BTN") == 0) {
        remoteEvt = 'C'; remoteEvtAt = millis();
      } else if (strcmp(cmdType, "RST") == 0) {
        remoteRot = 0; remoteEvt = 'Z'; remoteEvtAt = millis();
      } else {
        Serial.print("ERR;UNKNOWN_CMD:"); Serial.println(cmdType);
      }
    } else {
      if (strcmp(cmdType, "HB") == 0) {
        if (!systemSafe) systemSafe = true;
        Serial.println("ACK;HB");
      } else {
        Serial.print("ERR;UNKNOWN_CMD:"); Serial.println(cmdType);
      }
    }
  } else {
    // Простой формат без $ и *CS — используем cmdCopy (уже без $)
    if (strcmp(cmdCopy, "HB") == 0) {
      if (!systemSafe) systemSafe = true;
      Serial.println("ACK;HB");
    } else {
      char* semicolon = strchr(cmdCopy, ';');
      if (semicolon) {
        *semicolon = '\0';
        char* args = semicolon + 1;
        if (strcmp(cmdCopy, "DRV") == 0) {
          char* s2 = strchr(args, ';');
          if (s2) { *s2 = '\0'; setMotors(atoi(args), atoi(s2 + 1)); Serial.println("ACK;DRV"); }
        } else if (strcmp(cmdCopy, "BLD") == 0) {
          setBlade(atoi(args) != 0); Serial.println("ACK;BLD");
        } else if (strcmp(cmdCopy, "S1") == 0) {
          servoAngle1 = constrain(atoi(args), 0, 180);
          Serial.print("ACK;S1;"); Serial.println(servoAngle1);
        } else if (strcmp(cmdCopy, "S2") == 0) {
          servoAngle2 = constrain(atoi(args), 0, 180);
          Serial.print("ACK;S2;"); Serial.println(servoAngle2);
        } else if (strcmp(cmdCopy, "R1") == 0) {
          setRelay1(atoi(args) != 0); Serial.print("ACK;R1;"); Serial.println(atoi(args));
        } else if (strcmp(cmdCopy, "R2") == 0) {
          setRelay2(atoi(args) != 0); Serial.print("ACK;R2;"); Serial.println(atoi(args));
        } else if (strcmp(cmdCopy, "TIME") == 0) {
          char* i1 = strchr(args, ';');
          if (i1) { *i1 = '\0'; clockH = atoi(args); clockM = atoi(i1 + 1); clockLastSync = millis(); Serial.print("ACK;TIME;"); Serial.println(args); }
        } else if (strcmp(cmdCopy, "ROT") == 0) {
          remoteRot = atol(args);
        } else if (strcmp(cmdCopy, "BTN") == 0) {
          remoteEvt = 'C'; remoteEvtAt = millis();
        } else if (strcmp(cmdCopy, "RST") == 0) {
          remoteRot = 0; remoteEvt = 'Z'; remoteEvtAt = millis();
        }
      } else {
        Serial.print("ERR;UNKNOWN_CMD:"); Serial.println(cmdCopy);
      }
    }
  }
}

// --- Ethernet HTTP-сервер ---
static void handleHTTP() {
  EthernetClient client = ethServer.available();
  if (client) {
    while (client.connected()) {
      if (client.available()) {
        char line[1];
        client.readBytes(line, 1);
        if (line[0] == '\n') {
          long batt_mv = (long)analogRead(PIN_BATT) * 5000L / 1023L * BATT_DIV_RATIO;
          client.println("HTTP/1.1 200 OK");
          client.println("Content-Type: application/json");
          client.println("Connection: close");
          client.println("Access-Control-Allow-Origin: *");
          client.println();
          client.print("{\"bump_front\":");
          client.print(!digitalRead(PIN_BUMP_F));
          client.print(",\"bump_rear\":");
          client.print(!digitalRead(PIN_BUMP_R));
          client.print(",\"tilt_left\":");
          client.print(!digitalRead(PIN_TILT_L));
          client.print(",\"tilt_right\":");
          client.print(!digitalRead(PIN_TILT_R));
          client.print(",\"battery_mv\":");
          client.print(batt_mv);
          client.print(",\"speed_l\":");
          client.print(speedL);
          client.print(",\"speed_r\":");
          client.print(speedR);
          client.print(",\"blade_on\":");
          client.print(_bladeOn ? "true" : "false");
          client.print(",\"system_safe\":");
          client.print(systemSafe ? "true" : "false");
          client.print(",\"safe_reason\":\"");
          client.print(safeReason);
          client.println("\"}");
          break;
        }
      }
    }
    client.stop();
  }
}

// --- Датчики ---
void reportSensors() {
  int bumpF = !digitalRead(PIN_BUMP_F), bumpR = !digitalRead(PIN_BUMP_R);
  int tiltL = !digitalRead(PIN_TILT_L), tiltR = !digitalRead(PIN_TILT_R);
  long batt_mv = (long)analogRead(PIN_BATT) * 5000L / 1023L * BATT_DIV_RATIO;
  Serial.print("SENS;"); Serial.print(bumpF); Serial.print(";"); Serial.print(bumpR); Serial.print(";");
  Serial.print(tiltL); Serial.print(";"); Serial.print(tiltR); Serial.print(";"); Serial.println(batt_mv);
  if (tiltL || tiltR) emergencyStop("TILT");
}

// --- Init ESC ---
void initESC() {
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS12);
  ICR1 = TIMER1_TOP;
  pinMode(PIN_ESC_LEFT, OUTPUT);
  pinMode(PIN_ESC_RIGHT, OUTPUT);
  setESCLeft(ESC_NEUTRAL);
  setESCRight(ESC_NEUTRAL);
}

void setup() {
  safeReason[0] = '\0';

  pinMode(PIN_BLADE, OUTPUT); pinMode(PIN_BUMP_F, INPUT_PULLUP); pinMode(PIN_BUMP_R, INPUT_PULLUP);
  pinMode(PIN_TILT_L, INPUT_PULLUP); pinMode(PIN_TILT_R, INPUT_PULLUP); pinMode(PIN_BATT, INPUT);
  pinMode(PIN_LED_OK, OUTPUT); pinMode(PIN_RELAY1, OUTPUT); pinMode(PIN_RELAY2, OUTPUT);
  pinMode(PIN_SERVO1, OUTPUT); pinMode(PIN_SERVO2, OUTPUT);

  setBlade(false); setRelay1(false); setRelay2(false);
  digitalWrite(PIN_SERVO1, LOW); digitalWrite(PIN_SERVO2, LOW);

  // ESC Timer1
  initESC();

  // USB Serial — ДО Ethernet
  Serial.begin(115200);
  lastHB = millis();
  Serial.println("ACK;BOOT BLDC");
  delay(100);

  // Ethernet W5100 — ПОСЛЕ Serial
  Ethernet.begin(mymac, myip);
  ethServer.begin();
  Serial.println("ETH OK 192.168.1.2");
  delay(100);
}

void loop() {
  unsigned long now = millis();

  // HTTP-сервер
  handleHTTP();

  // Чтение UART — Serial (пины 0/1, USB)
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      if (rxLen > 0 && rxBuf[rxLen - 1] == '\r') rxBuf[--rxLen] = '\0';
      if (rxLen > 0) processCommand(rxBuf);
      rxLen = 0;
    } else {
      if (rxLen < 63) { rxBuf[rxLen++] = c; rxBuf[rxLen] = '\0'; }
      else { rxLen = 0; }
    }
  }

  // Heartbeat timeout
  if (now - lastHB > HEARTBEAT_TIMEOUT_MS) {
    if (systemSafe) emergencyStop("HEARTBEAT_LOST");
  } else {
    systemSafe = true;
  }

  // Датчики
  if (now - lastSR > SENSORS_REPORT_MS) {
    lastSR = now; reportSensors();
  }

  // Софт-сервы
  updateServos();
}
