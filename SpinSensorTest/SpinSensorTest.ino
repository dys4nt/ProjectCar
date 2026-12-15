/*
 * Uno R3 제자리 회전 및 센서 점검. 전원을 켜면 정지 상태로 기다린다.
 * USB 또는 HC-06(9600 baud)으로 cw, ccw, stop 중 하나를 보낸다.
 * cw 900처럼 시간을 ms로 지정할 수 있다. 차체 위에서 본 방향 기준.
 * 센서값은 회전 여부와 관계없이 양쪽 터미널에 매초 출력한다.
 */
#include <Arduino.h>
#include <SoftwareSerial.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

constexpr uint8_t SPIN_PWM = 150;          // 0~255, ProjectCar의 SPIN_PWM과 동일
constexpr uint16_t SPIN_MS = 900;          // PWM 150에서 실측한 90도 회전 시간
constexpr bool SWAP_MOTOR_CHANNELS = true;  // Motion.h와 동일하게 설정. true: A=오른쪽, B=왼쪽
constexpr bool REVERSE_LEFT = true, REVERSE_RIGHT = true;

constexpr uint8_t EN_A = 5, IN_1 = 3, IN_2 = 4;
constexpr uint8_t EN_B = 6, IN_3 = 2, IN_4 = 7;
constexpr uint8_t STOP_LED = 11;
constexpr uint8_t TRIG = 12, FRONT_ECHO = 10, RIGHT_ECHO = 13;
constexpr uint8_t IR_LEFT = A2, IR_CENTER = A1, IR_RIGHT = A0, LIGHT = A3;
SoftwareSerial bluetooth(9, 8);  // HC-06 TXD → D9, RXD ← D8

struct CommandBuffer {
  char text[20];
  uint8_t used;
  bool overflow;
  uint32_t lastByte;
};
CommandBuffer usbInput = {}, btInput = {};

int8_t spin = 0;  // 시계 방향 +1, 반시계 방향 -1, 정지 0
uint32_t spinStarted, lastSample, lastTx;
uint16_t spinDuration;
char report[88];
uint8_t txPos = 0;

void setMotion(int8_t direction, uint16_t duration) {
  // 방향 핀을 전환하는 동안 두 채널을 끈다.
  digitalWrite(EN_A, LOW);
  digitalWrite(EN_B, LOW);
  const int8_t left = REVERSE_LEFT ? -direction : direction;
  const int8_t right = REVERSE_RIGHT ? direction : -direction;
  const int8_t channelA = SWAP_MOTOR_CHANNELS ? right : left;
  const int8_t channelB = SWAP_MOTOR_CHANNELS ? left : right;
  digitalWrite(IN_1, channelA > 0);
  digitalWrite(IN_2, channelA < 0);
  digitalWrite(IN_3, channelB > 0);
  digitalWrite(IN_4, channelB < 0);
  // 정지 시 IN1~4 LOW, ENA/ENB HIGH로 제동한다.
  analogWrite(EN_A, direction ? SPIN_PWM : 255);
  analogWrite(EN_B, direction ? SPIN_PWM : 255);
  digitalWrite(STOP_LED, direction == 0);
  spin = direction;
  spinStarted = millis();
  spinDuration = duration;
}

void checkStopTime() {
  if (spin && millis() - spinStarted >= spinDuration) setMotion(0, 0);
}

void executeCommand(char *line) {
  char *command = strtok(line, " \t");
  if (!command) return;
  if (!strcmp(command, "stop") || !strcmp(command, "abort")) {
    setMotion(0, 0);
    return;
  }

  int8_t direction;
  if (!strcmp(command, "cw")) direction = 1;
  else if (!strcmp(command, "ccw")) direction = -1;
  else return;

  char *timeArg = strtok(nullptr, " \t");
  long duration = SPIN_MS;
  if (timeArg) {
    char *end;
    duration = strtol(timeArg, &end, 10);
    if (*end || duration < 1 || duration > 10000 || strtok(nullptr, " \t")) return;
  }
  setMotion(direction, duration);
}

void finishCommand(CommandBuffer &input) {
  if (input.used && !input.overflow) {
    input.text[input.used] = '\0';
    executeCommand(input.text);
  }
  input.used = 0;
  input.overflow = false;
}

void pollCommands(Stream &port, CommandBuffer &input) {
  for (uint8_t i = 0; i < 32 && port.available(); ++i) {
    const int c = port.read();
    if (c == '\r' || c == '\n') {
      finishCommand(input);
    } else if (c >= 0) {
      input.lastByte = millis();
      if (!c || input.used == sizeof(input.text) - 1) input.overflow = true;
      else input.text[input.used++] = (c >= 'A' && c <= 'Z') ? c + 32 : c;
    }
  }
  // 줄바꿈 없이 명령 전체를 한 번에 보내는 앱도 지원한다.
  if (!port.available() && (input.used || input.overflow) &&
      millis() - input.lastByte >= 50) finishCommand(input);
}

void sampleSensors() {
  // ProjectCar와 같은 공통 TRIG. 두 ECHO의 시작과 끝을 같은 루프에서 추적한다.
  // 단위는 cm. -1은 ECHO 응답 오류, 0은 측정 범위 밖이다.
  const uint8_t echoPins[] = {FRONT_ECHO, RIGHT_ECHO};
  int distance[] = {-1, -1};
  uint32_t riseUs[2] = {};
  bool risen[2] = {};
  bool done[] = {digitalRead(FRONT_ECHO) == HIGH, digitalRead(RIGHT_ECHO) == HIGH};
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  const uint32_t sent = micros();
  while (!done[0] || !done[1]) {
    const uint32_t now = micros();
    for (uint8_t i = 0; i < 2; ++i) {
      if (done[i]) continue;
      const bool high = digitalRead(echoPins[i]) == HIGH;
      if (!risen[i]) {
        if (now - sent >= 2500) done[i] = true;
        else if (high) {
          riseUs[i] = now;
          risen[i] = true;
        }
      } else {
        const uint32_t width = now - riseUs[i];
        if (width >= 9000) distance[i] = 0;
        else if (!high) distance[i] = (width + 29) / 58;
        else continue;
        done[i] = true;
      }
    }
    checkStopTime();
  }

  const int left = analogRead(IR_LEFT);
  const int center = analogRead(IR_CENTER);
  const int right = analogRead(IR_RIGHT);
  const int light = analogRead(LIGHT);
  const char *state = spin > 0 ? "CW" : (spin < 0 ? "CCW" : "STOP");
  snprintf(report, sizeof(report),
           "%s front(cm)=%d right(cm)=%d IR(L/C/R)=%d/%d/%d light(A3)=%d\r\n",
           state, distance[0], distance[1], left, center, right, light);
  Serial.print(report);
  txPos = 0;
}

void setup() {
  const uint8_t outputs[] = {EN_A, EN_B, IN_1, IN_2, IN_3, IN_4, STOP_LED, TRIG};
  for (uint8_t pin : outputs) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  setMotion(0, 0);
  pinMode(FRONT_ECHO, INPUT);
  pinMode(RIGHT_ECHO, INPUT);
  Serial.begin(9600);
  bluetooth.begin(9600);
  lastSample = millis();
}

void loop() {
  pollCommands(bluetooth, btInput);
  pollCommands(Serial, usbInput);
  checkStopTime();
  if (millis() - lastSample >= 1000) {
    lastSample += 1000;
    sampleSensors();
  }
  // SoftwareSerial 송신 중의 수신 공백을 줄이기 위해 한 글자씩 나누어 보낸다.
  if (report[txPos] && !btInput.used && !btInput.overflow && !bluetooth.available() &&
      millis() - lastTx >= 3) {
    bluetooth.write(report[txPos++]);
    lastTx = millis();
  }
}
