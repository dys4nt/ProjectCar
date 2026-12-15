/*
 * 2026 창의공학설계 자율주행차 (Arduino Uno R3)
 * 부팅 후 Ready 상태에서 대기한다. USB 또는 HC-06으로 run1, run2, run3 등을 보낸다.
 * 구간 2 평가 명령: stop, start. 배선과 보정 절차는 상위 폴더 README.md 참고.
 */
#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SoftwareSerial.h>
#include <string.h>
#include "Options.h"
#include "Grid.h"
#include "Motion.h"
#include "Survey.h"

#ifndef USE_LIGHT_SENSOR
bool manualCover = false;                      // 모듈 미장착 시 cover / clear로 시험
#endif
const uint8_t STOP_LED = 11;                   // 원격 stop에서 켜고 start에서 끈다.
#ifdef USE_LIGHT_SENSOR
constexpr bool USE_LCD = LIGHT_PIN != SDA && LIGHT_PIN != SCL;
#else
constexpr bool USE_LCD = true;
#endif
const uint8_t BT_RX = 9, BT_TX = 8;            // HC-06 TXD → D9, RXD ← D8
const uint8_t LCD_ADDRESS = 0x27;
const uint16_t COMMAND_GAP_MS = 50;            // 앱이 줄바꿈 없이 보낼 때
const uint16_t RESULT_PAGE_MS = 3500;

LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);
SoftwareSerial bluetooth(BT_RX, BT_TX);

enum Mode { IDLE, MAZE, LINK, GRID, PARK_ONLY };
Mode mode = IDLE;
bool launchPending = false, cancelled = false;
bool remoteHold = false, shadeHold = false, clockHeld = false;
bool findingTurnLine = false;
uint32_t heldSince = 0, pausedMs = 0;
bool shadeArmed = true, lastDark = false;
uint32_t lightChangedAt = 0;
int lastLight = -1;
uint32_t lastMazeLog = 0;
uint8_t covers = 0;

struct Receiver {
  char text[32];
  uint8_t used;
  bool overflow;
  uint32_t lastByte;
};
Receiver usbInput = {}, btInput = {};
void pollPort(Stream &port, Receiver &rx);
void finishCommand(Stream &port, Receiver &rx);
void arm(Mode selected);

bool displayResults = false, routePage = false, manualResult = false;
uint32_t pageSince = 0;
uint8_t wallsFound = 0, objectsFound = 0;
char order[5] = {};

void screen(const __FlashStringHelper *top, const __FlashStringHelper *bottom) {
  if (!USE_LCD) {
    Serial.print(top);
    Serial.write(' ');
    Serial.println(bottom);
    return;
  }
  lcd.clear();
  lcd.print(top);
  lcd.setCursor(0, 1);
  lcd.print(bottom);
}

void showMaze() {
  if (findingTurnLine) {
    screen(F("1  Maze"), F("Finding line"));
    return;
  }
#ifdef USE_LIGHT_SENSOR
  screen(F("1  Maze"), F("Light sensor"));
#else
  screen(F("1  Maze"), F("cover / clear"));
#endif
}

void syncHold() {
  const bool hold = remoteHold || shadeHold;
  if (hold && !clockHeld) {
    Motion::stop();
    heldSince = millis();
  }
  // 정지 이유가 바뀌어도 두 조건이 모두 해제될 때까지 모터와 주행 시간은 멈춘다.
  if (mode == MAZE && (hold || clockHeld)) {
    if (hold) screen(F("Paused"), remoteHold ? F("Send start") : F("Shade detected"));
    else showMaze();
  }
  if (!hold && clockHeld) pausedMs += millis() - heldSince;
  clockHeld = hold;
}

// 회전·주행 시간에서 암막과 원격 정지 시간을 뺀다.
uint32_t motionTime() {
  return (clockHeld ? heldSince : millis()) - pausedMs;
}

void trip(const __FlashStringHelper *reason) {
  Motion::stop();
  if (cancelled) return;                       // 최초 원인을 보존한다.
  cancelled = true;
  displayResults = false;
  Serial.println(reason);
  screen(F("Stopped"), reason);
  bluetooth.println(reason);
}

#ifdef USE_LIGHT_SENSOR
bool classifyLight(int reading) {
  // 한 번의 피크가 중간 밝기에서도 계속 암막으로 남지 않도록 확정된 정차 상태를 기준으로 삼는다.
  return shadeHold ? reading > LIGHT_BRIGHT_ADC : reading >= LIGHT_DARK_ADC;
}
#endif

bool coverIsDark() {
#ifdef USE_LIGHT_SENSOR
  lastLight = analogRead(LIGHT_PIN);
  return classifyLight(lastLight);
#else
  return manualCover;
#endif
}

// 이미 읽은 센서와 실제 바퀴 명령을 한 줄로 묶는다. USB TX 공간이 부족하면 다음 루프에 재시도한다.
void logMazeDrive(const __FlashStringHelper *phase, const Motion::LineReading *sample,
                  int left, int right) {
  if (!MAZE_LOG_INTERVAL_MS || mode != MAZE || clockHeld || cancelled) return;
  const uint32_t now = millis();
  // 최대 62바이트(10자리 ms, 4자리 ADC, 4글자 상태, 부호 포함 PWM, CRLF).
  if (now - lastMazeLog < MAZE_LOG_INTERVAL_MS || Serial.availableForWrite() < 62) return;
  lastMazeLog = now;
  const Motion::LineReading line = sample ? *sample : Motion::readLine();
  Serial.print(F("t=")); Serial.print(now);
  Serial.write(' '); Serial.print(phase);
  Serial.print(F(" IR=")); Serial.print(line.value[0]);
  Serial.write('/'); Serial.print(line.value[1]);
  Serial.write('/'); Serial.print(line.value[2]);
  Serial.print(F(" m=")); Serial.print(line.mask);
  Serial.print(F(" A3=")); Serial.print(lastLight);
  Serial.print(F(" P=")); Serial.print(left);
  Serial.write('/'); Serial.println(right);
}

void checkShade() {
  if (mode != MAZE) return;
  bool dark = coverIsDark();
  uint32_t now = millis();
  if (dark != lastDark) {
    lastDark = dark;
    lightChangedAt = now;
  }
  if (dark && shadeArmed && !shadeHold && covers < 2 &&
      now - lightChangedAt >= DARK_STABLE_MS) {
    shadeHold = true;
    shadeArmed = false;
    ++covers;
    syncHold();
  } else if (!dark && shadeHold && now - lightChangedAt >= LIGHT_STABLE_MS) {
    shadeHold = false;
    syncHold();
  }
}

void writeSet(Print &out, uint8_t bits, uint8_t count, char first) {
  bool written = false;
  for (uint8_t i = 0; i < count; ++i) {
    if (!(bits & (1U << i))) continue;
    if (written) out.write(' ');
    out.write(first + i);
    written = true;
  }
  if (!written) out.write('-');
}

void showResultPage() {
  if (!USE_LCD) return;  // results()에서 도로·물체·최단경로를 시리얼로 출력한다.
  lcd.clear();
  if (routePage) {
    if (order[0]) {
      lcd.print(F("BFS"));
      for (uint8_t i = 0; i < 4; ++i) {
        lcd.write(' ');
        lcd.write(order[i]);
      }
    } else {
      lcd.print(F("Check scan"));
    }
    lcd.setCursor(0, 1);
    lcd.print(manualResult ? F("Manual input") : F("Parked"));
  } else {
    writeSet(lcd, wallsFound, 7, '1');
    lcd.setCursor(0, 1);
    writeSet(lcd, objectsFound, 8, 'A');
  }
  pageSince = millis();
}

bool results(uint8_t walls, uint8_t objects, bool manual) {
  char route[5];
  if (!Grid::solve(walls, objects, route) && manual) return false;
  strcpy(order, route);
  wallsFound = walls;
  objectsFound = objects;
  manualResult = manual;
  displayResults = true;
  routePage = manual;
  showResultPage();
  Serial.print(F("Roads: ")); writeSet(Serial, walls, 7, '1');
  Serial.print(F("  Objects: ")); writeSet(Serial, objects, 8, 'A');
  Serial.print(F("  BFS: ")); Serial.println(order[0] ? order : "?");
  return true;
}

// 예: solve 14 BDEH. 각 토큰의 길이, 범위, 중복, 도달 가능성을 검사한다.
bool readSet(const char *token, uint8_t length, char first, char last, uint8_t &mask) {
  mask = 0;
  if (!token || strlen(token) != length) return false;
  for (uint8_t i = 0; i < length; ++i) {
    char c = token[i];
    if (c < first || c > last) return false;
    uint8_t bit = 1U << (c - first);
    if (mask & bit) return false;
    mask |= bit;
  }
  return true;
}

void manualSolve(char *command, Stream &port) {
  char *context = nullptr;
  strtok_r(command, " \t", &context);
  char *roads = strtok_r(nullptr, " \t", &context);
  char *sites = strtok_r(nullptr, " \t", &context);
  uint8_t walls, objects;
  if (!readSet(roads, 2, '1', '7', walls) || !readSet(sites, 4, 'a', 'h', objects) ||
      strtok_r(nullptr, " \t", &context)) {
    port.println(F("Use: solve 14 BDEH"));
  } else if (!results(walls, objects, true)) {
    port.println(F("Unreachable"));
  } else {
    port.print(F("BFS ")); port.println(order);
  }
}

void arm(Mode selected) {
  mode = selected;
  cancelled = false;
  displayResults = false;
  launchPending = true;
  covers = 0;
  shadeArmed = true;
#ifndef USE_LIGHT_SENSOR
  manualCover = false;
#endif
  remoteHold = shadeHold = clockHeld = false;
  lastDark = coverIsDark();
  lightChangedAt = millis();
  lastMazeLog = millis() - MAZE_LOG_INTERVAL_MS;
  pausedMs = 0;
  digitalWrite(STOP_LED, LOW);
  if (selected == MAZE) {
    showMaze();
  } else {
    screen(F("Running"), selected == LINK ? F("2  Bluetooth") :
                         selected == GRID ? F("3  Survey") : F("Parking only"));
  }
}

void printTurnTiming(Print &out, const __FlashStringHelper *label, Motion::TurnKind kind) {
  const Motion::TurnStats stats = Motion::turnStats(kind);
  out.print(label);
  out.print(F(" n=")); out.print(stats.count);
  out.print(F(" avg=")); out.print(stats.averageMs);
  out.print(F(" target=")); out.print(stats.targetMs);
  out.println(F(" ms"));
}

void dispatch(char *command, Stream &port) {
  while (*command == ' ' || *command == '\t') ++command;
  size_t n = strlen(command);
  while (n && (command[n-1] == ' ' || command[n-1] == '\t')) command[--n] = 0;
  if (!n) return;
  if (mode != IDLE) {
    if (strcmp(command, "abort") == 0) {
      trip(F("Aborted"));
    } else if (!cancelled && strcmp(command, "stop") == 0) {
      remoteHold = true;
      syncHold();
      digitalWrite(STOP_LED, HIGH);
    } else if (!cancelled && strcmp(command, "start") == 0) {
      remoteHold = false;
      syncHold();
      digitalWrite(STOP_LED, LOW);
#ifndef USE_LIGHT_SENSOR
    } else if (!cancelled && mode == MAZE && strcmp(command, "cover") == 0) {
      manualCover = true;
    } else if (!cancelled && mode == MAZE && strcmp(command, "clear") == 0) {
      manualCover = false;
#endif
    }
    return;
  }
  if (strcmp(command, "run1") == 0) arm(MAZE);
  else if (strcmp(command, "run2") == 0) arm(LINK);
  else if (strcmp(command, "run3") == 0) arm(GRID);
  else if (strcmp(command, "park") == 0) arm(PARK_ONLY);
  else if (strncmp(command, "solve", 5) == 0 &&
           (command[5] == ' ' || command[5] == '\t')) manualSolve(command, port);
  else if (strcmp(command, "turns") == 0) {
    printTurnTiming(port, F("L90"), Motion::LEFT_90);
    printTurnTiming(port, F("R90"), Motion::RIGHT_90);
    printTurnTiming(port, F("Maze180"), Motion::MAZE_180);
    printTurnTiming(port, F("Grid180"), Motion::GRID_180);
  } else if (strcmp(command, "turns reset") == 0) {
    Motion::resetTurnTimings();
    port.println(F("Turn timings reset"));
  } else if (strcmp(command, "read") == 0) {
    const Motion::LineReading line = Motion::readLine();
    port.print(F("IR L/C/R: "));
    for (int value : line.value) {
      port.print(value); port.write(' ');
    }
    port.print(F("mask=")); port.print(line.mask);
    port.print(F(" steer=")); port.print(line.mazeCorrection());
#ifdef USE_LIGHT_SENSOR
    const int light = analogRead(LIGHT_PIN);
    port.print(F(" light(A")); port.print(LIGHT_PIN - A0);
    port.print(F(")=")); port.print(light);
    port.print(F(" dark=")); port.print(classifyLight(light));
#else
    port.print(F(" dark=off"));
#endif
    int16_t frontCm, rightCm;
    Survey::readRanges(frontCm, rightCm);
    port.print(F(" front(cm)=")); port.print(frontCm);
    port.print(F(" right(cm)=")); port.println(rightCm);
  } else {
    port.println(F("run1 run2 run3 park read turns turns reset solve"));
  }
}

void finishCommand(Stream &port, Receiver &rx) {
  if (!rx.overflow && rx.used) {
    rx.text[rx.used] = 0;
    dispatch(rx.text, port);
  }
  rx.used = 0;
  rx.overflow = false;
}

void pollPort(Stream &port, Receiver &rx) {
  for (uint8_t i = 0; i < 32 && port.available(); ++i) {
    int c = port.read();
    if (c == '\n' || c == '\r') finishCommand(port, rx);
    else if (c >= 0) {
      rx.lastByte = millis();
      if (c == 0 || rx.used == sizeof(rx.text) - 1) rx.overflow = true;
      else if (!rx.overflow) rx.text[rx.used++] = (c >= 'A' && c <= 'Z') ? c + 32 : c;
    }
  }
  if (!port.available() && (rx.used || rx.overflow) &&
      millis() - rx.lastByte >= COMMAND_GAP_MS) finishCommand(port, rx);
}

void pollCommands() {
  pollPort(bluetooth, btInput);
  pollPort(Serial, usbInput);
}

// 모든 주행 루프가 호출한다. 재개 시 호출자가 현재 동작의 PWM을 다시 인가한다.
bool serviceMotion() {
  do {
    pollCommands();
    if (cancelled) return false;
    checkShade();
    if (!clockHeld) return true;
    delay(1);
  } while (true);
}

bool runMaze() {
  if (WHITE_FLOOR_TEST && !Motion::approachLine()) return false;
  bool afterStraight = false;
  while (serviceMotion()) {
    Motion::Arrival arrival = Motion::followToNode(true, false, afterStraight);
    if (arrival == Motion::LEG_TIMEOUT) { trip(F("Maze timeout")); return false; }
    if (arrival == Motion::NO_START_LINE) { trip(F("Start line lost")); return false; }
    if (arrival == Motion::FAILED) return false;
    const bool leavingMaze = arrival == Motion::JUNCTION && covers == 2;
    int8_t turn = 2;
    if (arrival == Motion::JUNCTION) {
      bool preferLeft = covers != 1;
      if (preferLeft && Motion::leftExit) turn = -1;
      else if (!preferLeft && Motion::rightExit) turn = 1;
      else if (Motion::straightExit) turn = 0;
      else if (Motion::leftExit) turn = -1;
      else if (Motion::rightExit) turn = 1;
      // 두 번째 암막 북쪽의 T자에서 왼쪽(서쪽)이 구간 2로 나가는 길이다.
      if (leavingMaze && turn != -1) { trip(F("Maze exit?")); return false; }
      // 첫 암막을 벗어나 교차로 하나를 지난 뒤에 두 번째 암막을 인식한다.
      if (covers == 1 && !shadeHold) shadeArmed = true;
    }
    // 정면 T자에서는 양쪽으로 모두 제동한 자리에서 회전한다. 구간 2로 나가는 T자도 같다.
    const bool tee = Motion::leftExit && Motion::rightExit && !Motion::straightExit;
    if (turn == -1 && !tee && !Motion::advanceBeforeLeft()) return false;
    // 막다른 길 끝을 비스듬히 지나면 한쪽 출구만 있는 ㄱ자로 보일 수 있다.
    const bool mazeEnd = !leavingMaze && (arrival == Motion::DEAD_END ||
        (!Motion::straightExit && Motion::leftExit != Motion::rightExit));
    if (!Motion::turn(turn, mazeEnd)) {
      if (cancelled || turn == 0 || !Motion::TURN_SEARCH_TRIES) return false;
      findingTurnLine = true;
      showMaze();
      const bool recovered = Motion::recoverTurn();
      findingTurnLine = false;
      if (!recovered) return false;
      showMaze();
    }
    if (leavingMaze) return true;
    afterStraight = turn == 0;
  }
  return false;
}

void runCourse() {
  if (cancelled) return;
  if (mode == MAZE) {
    if (!runMaze()) { trip(F("Turn line lost")); return; }
    mode = LINK;
    screen(F("2  Bluetooth"), F("stop / start"));
  }
  // 격자 진입 시에는 Start에서 서쪽으로 주행하여 첫 십자 교차로에 도착한다.
  if (Motion::followToNode(false) != Motion::JUNCTION) {
    trip(F("Grid entry?")); return;
  }
  bool parkingOnly = mode == PARK_ONLY;
  mode = parkingOnly ? PARK_ONLY : GRID;
  screen(F("3  Grid"), parkingOnly ? F("Finding parking") : F("Scanning"));
  uint8_t walls = 0, objects = 0;
  if (!Survey::run(parkingOnly, walls, objects)) {
    trip(F("Survey stopped")); return;
  }
  Motion::stop();
  // 모터 정지 직후의 관성 주행이 끝난 다음에만 평가 결과를 표시한다.
  uint32_t stoppedAt = millis();
  while (millis() - stoppedAt < 400) {
    if (!serviceMotion()) return;
  }
  if (parkingOnly) screen(F("Parked"), F("Parking only"));
  else results(walls, objects, false);
}

void setup() {
  Motion::begin(logMazeDrive);
  Survey::begin();
#ifdef USE_LIGHT_SENSOR
  pinMode(LIGHT_PIN, INPUT);
#endif
  pinMode(STOP_LED, OUTPUT);
  digitalWrite(STOP_LED, LOW);
  Serial.begin(9600);
  bluetooth.begin(9600);
  if (USE_LCD) {
    Wire.begin();
#if defined(ARDUINO_ARCH_AVR) || defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(3000, true);
#endif
    lcd.init();
    lcd.backlight();
  }
  if (AUTO_RUN1_ON_BOOT) arm(MAZE);
  else screen(F("Ready"), F("run1 run2 run3"));
}

void loop() {
  pollCommands();
  if (launchPending) {
    launchPending = false;
    runCourse();
    Motion::stop();
    digitalWrite(STOP_LED, LOW);
    mode = IDLE;
  }
  if (USE_LCD && displayResults && millis() - pageSince >= RESULT_PAGE_MS) {
    routePage = !routePage;
    showResultPage();
  }
}
