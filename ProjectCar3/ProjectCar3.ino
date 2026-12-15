/*
 * ProjectCar3 — 2026 창의공학설계 자율주행차 (Arduino Uno R3)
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

// run1 교차로에서 회전하기 전의 전진 시간을 줄인다. 직진과 막다른 길은 제외한다.
constexpr uint16_t TURN_EARLY_MS = 85;
constexpr uint16_t AFTER_R1_EARLY_MS = 45;  // 첫 암막 뒤 우회전 다음 좌회전에서만 추가로 당긴다.
static_assert(TURN_EARLY_MS + AFTER_R1_EARLY_MS < Motion::AXLE_MIN_MS - Motion::MAZE_T_EARLY_MS,
              "Check intersection braking time");

#ifndef USE_LIGHT_SENSOR
bool manualCover = false;                      // 모듈 미장착 시 cover / clear로 시험
#endif
const uint8_t STOP_LED = 11;                   // 대기 중에는 부팅·BT 수신, 주행 중에는 원격 정지 표시
#ifdef USE_LIGHT_SENSOR
constexpr bool USE_LCD = ENABLE_LCD && LIGHT_PIN != SDA && LIGHT_PIN != SCL;
#else
constexpr bool USE_LCD = ENABLE_LCD;
#endif
const uint8_t BT_RX = 9, BT_TX = 8;            // HC-06 TXD → D9, RXD ← D8
const uint16_t COMMAND_GAP_MS = 50;            // 앱이 줄바꿈 없이 보낼 때
const uint16_t RESULT_PAGE_MS = 3500;

LiquidCrystal_I2C *lcd = nullptr;
uint8_t lcdAddress = 0;
const __FlashStringHelper *lcdError = nullptr;
SoftwareSerial bluetooth(BT_RX, BT_TX);
uint32_t btRxBytes = 0, idleLedAt = 0;
bool idleLedOn = false;

// SoftwareSerial은 한 글자를 보내는 동안 수신할 수 없다. 한 줄을 RAM에 담아 나눠 보낸다.
class MazeLogTx : public Print {
  uint8_t row[72];  // 구간 1·3의 주행 로그 한 줄, CRLF 포함
  uint8_t sent = 0, used = 0;
public:
  size_t write(uint8_t c) override {
    if (used >= sizeof(row)) return 0;
    row[used++] = c;
    return 1;
  }
  bool pending() const { return sent < used; }
  void sendByte() {
    bluetooth.write(row[sent++]);
    if (sent == used) sent = used = 0;
  }
  // 제동 후 남은 측정값을 먼저 보내 모드 전환이나 종료 사유와 섞이지 않게 한다.
  void finish() {
    while (pending()) sendByte();
  }
};
MazeLogTx mazeLog;

enum Mode : uint8_t { IDLE, MAZE, LINK, GRID, PARK_ONLY };
Mode mode = IDLE;
bool launchPending = false, cancelled = false;
bool remoteHold = false, shadeHold = false, clockHeld = false;
bool findingTurnLine = false;
uint32_t heldSince = 0, pausedMs = 0;
bool shadeArmed = false, lastDark = false;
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

// 탐색 도중이나 중단 후에도 마지막 실측값을 유지한다. 수동 solve의 표시값과 분리한다.
uint8_t scanWalls = 0, scanObjects = 0;
bool haveScan = false, bfsPending = false;
enum ResultKind : uint8_t { PARKED_RESULT, MANUAL_RESULT, SCAN_RESULT };
bool results(uint8_t walls, uint8_t objects, ResultKind kind);
ResultKind resultKind = PARKED_RESULT;
bool cycleResultPages = false, routePage = false;
uint32_t pageSince = 0;
uint8_t wallsFound = 0, objectsFound = 0;
char order[5] = {};

// I2C가 응답하지 않아도 UART 명령을 계속 처리한다. 부팅 때만 주소를 찾는다.
bool lcdTimeout() {
#if defined(ARDUINO_ARCH_AVR) || defined(WIRE_HAS_TIMEOUT)
  if (Wire.getWireTimeoutFlag()) {
    lcd = nullptr;
    lcdError = F("I2C_ERR");
    return true;
  }
#endif
  return false;
}

// LCD 라이브러리는 쓰기 실패를 보고하지 않는다. 긴 화면 갱신 전에는 선택한 주소만 확인한다.
bool displayAvailable() {
  if (!lcd) return false;
  Wire.beginTransmission(lcdAddress);
  const uint8_t error = Wire.endTransmission();
  if (lcdTimeout()) return false;
  if (!error) return true;
  lcd = nullptr;
  lcdError = error == 2 ? F("NONE") : F("I2C_ERR");
  return false;
}

void beginDisplay() {
  if (!USE_LCD) { lcdError = F("OFF"); return; }
  Wire.begin();
#if defined(ARDUINO_ARCH_AVR) || defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
  // 주소에만 응답하는지 확인한다. 여러 개가 응답하면 임의로 데이터를 쓰지 않는다.
  for (uint8_t n = 0; n < 16; ++n) {
    const uint8_t addr = (n < 8 ? 0x20 : 0x38) + (n & 7);
    if (LCD_ADDRESS && addr != LCD_ADDRESS) continue;
    Wire.beginTransmission(addr);
    const uint8_t error = Wire.endTransmission();
    if (lcdTimeout()) return;
    if (error == 2) continue;  // 주소에 대한 NACK
    if (error) { lcdError = F("I2C_ERR"); return; }
    if (lcdAddress) { lcdError = F("MULTI"); return; }
    lcdAddress = addr;
  }
  if (!lcdAddress) { lcdError = F("NONE"); return; }
  static LiquidCrystal_I2C display(lcdAddress, 16, 2);
  display.init();
  if (lcdTimeout()) return;
  display.backlight();
  if (!lcdTimeout()) lcd = &display;
}

void screen(const __FlashStringHelper *top, const __FlashStringHelper *bottom) {
  if (displayAvailable()) {
    lcd->clear();
    lcd->print(top);
    lcd->setCursor(0, 1);
    lcd->print(bottom);
    if (!lcdTimeout()) return;
  }
  Serial.print(top);
  Serial.write(' ');
  Serial.println(bottom);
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
    if (hold) screen(F("Paused"), remoteHold ? F("d / start") : F("Shade detected"));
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
  cycleResultPages = false;
  mazeLog.finish();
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

// 교차로에서 정차하거나 장애물로 제동한 다음에만 호출한다.
void gridEvent(const __FlashStringHelper *label, uint8_t node, uint8_t dir, int16_t value) {
  mazeLog.finish();
  bluetooth.print(F("t=")); bluetooth.print(millis());
  bluetooth.write(' '); bluetooth.print(label);
  if (node < 6) {
    bluetooth.print(F(" n=")); bluetooth.write('0' + node);
    bluetooth.print(F(" d=")); bluetooth.write("NESW"[dir]);
    if (value > 0) { bluetooth.print(F(" road=")); bluetooth.print(value); }
    if (value < 0) { bluetooth.print(F(" site=")); bluetooth.write('A' - 1 - value); }
  }
  if (Survey::frontCm != -2) { bluetooth.print(F(" F=")); bluetooth.print(Survey::frontCm); }
  if (Survey::rightCm != -2) { bluetooth.print(F(" R=")); bluetooth.print(Survey::rightCm); }
  bluetooth.println();
  // 다음 방향을 고를 때 이전 방향의 거리값이 함께 찍히지 않게 한다.
  Survey::frontCm = Survey::rightCm = -2;
}

// 구간 3은 직진도 기록한다. 로그가 초음파 측정 주기를 바꾸지 않도록 최근 값을 재사용한다.
void logDrive(const __FlashStringHelper *phase, const Motion::LineReading *sample,
              int left, int right) {
  const bool grid = mode == GRID || mode == PARK_ONLY;
  const uint16_t interval = grid ? GRID_LOG_INTERVAL_MS : MAZE_LOG_INTERVAL_MS;
  if (!interval || (!grid && mode != MAZE) || clockHeld || cancelled) return;
  const uint32_t now = millis();
  // 주차 중 선을 놓쳐 제동한 순간의 측정값은 100 ms 사이에 발생해도 남긴다.
  if (!left && !right) {
    mazeLog.finish();
    lastMazeLog = now - interval;
  }
  if (phase && sample && !mazeLog.pending() && now - lastMazeLog >= interval) {
    lastMazeLog = now;
    const Motion::LineReading &line = *sample;
    mazeLog.print(F("t=")); mazeLog.print(now);
    mazeLog.write(' '); mazeLog.print(phase);
    mazeLog.print(F(" IR=")); mazeLog.print(line.value[0]);
    mazeLog.write('/'); mazeLog.print(line.value[1]);
    mazeLog.write('/'); mazeLog.print(line.value[2]);
    mazeLog.print(F(" m=")); mazeLog.write('0' + line.mask);
    if (grid && Survey::frontCm != -2 && left > 0 && right > 0) {
      mazeLog.print(F(" F=")); mazeLog.print(Survey::frontCm);
    } else if (!grid) {
      mazeLog.print(F(" A3=")); mazeLog.print(lastLight);
    }
    mazeLog.print(F(" P=")); mazeLog.print(left);
    mazeLog.write('/'); mazeLog.println(right);
  }
  if (btInput.used || btInput.overflow || now - btInput.lastByte < 8) return;
  for (uint8_t i = 0; i < 2 && mazeLog.pending() && !bluetooth.available(); ++i)
    mazeLog.sendByte();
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
    // 고정 경로의 모드 경계는 암막 진입이 확정되는 시점이다. 재개할 때는 반복하지 않는다.
    mazeLog.finish();
    bluetooth.println(covers == 1 ? F("MODE LFS -> RFS") : F("MODE RFS -> LFS"));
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
  if (!displayAvailable()) return;  // LCD 없이도 results()에서 시리얼 출력을 계속한다.
  lcd->clear();
  if (routePage) {
    if (order[0]) {
      lcd->print(F("BFS"));
      for (uint8_t i = 0; i < 4; ++i) {
        lcd->write(' ');
        lcd->write(order[i]);
      }
    } else {
      lcd->print(F("Check scan"));
    }
    lcd->setCursor(0, 1);
    lcd->print(resultKind == MANUAL_RESULT ? F("Manual input") : F("Run3 result"));
  } else {
    writeSet(*lcd, wallsFound, 7, '1');
    lcd->setCursor(0, 1);
    writeSet(*lcd, objectsFound, 8, 'A');
  }
  lcdTimeout();
  pageSince = millis();
}

void printResults(Print &out) {
  out.print(F("Roads: ")); writeSet(out, wallsFound, 7, '1');
  out.print(F("  Objects: ")); writeSet(out, objectsFound, 8, 'A');
  if (resultKind == PARKED_RESULT) out.println();
  else {
    out.print(F("  BFS: ")); out.println(order[0] ? order : "?");
  }
}

bool results(uint8_t walls, uint8_t objects, ResultKind kind) {
  // 주차 직후에는 실측값만 고정 표시한다. 방문 순서는 BFS 또는 solve 요청 때만 계산한다.
  char route[5] = {};
  if (kind != PARKED_RESULT && !Grid::solve(walls, objects, route) && kind == MANUAL_RESULT)
    return false;
  strcpy(order, route);
  wallsFound = walls;
  objectsFound = objects;
  resultKind = kind;
  cycleResultPages = routePage = kind != PARKED_RESULT;
  showResultPage();
  printResults(Serial);
  if (kind != MANUAL_RESULT) printResults(bluetooth);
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
  } else if (!results(walls, objects, MANUAL_RESULT)) {
    port.println(F("Unreachable"));
  } else {
    port.print(F("BFS ")); port.println(order);
  }
}

void arm(Mode selected) {
  mode = selected;
  scanWalls = scanObjects = 0;
  haveScan = selected == GRID;
  Survey::frontCm = Survey::rightCm = -2;
  cancelled = false;
  cycleResultPages = false;
  launchPending = true;
  covers = 0;
  shadeArmed = false;  // 유턴과 두 번째 우회전을 마친 뒤에만 암막을 센다.
#ifndef USE_LIGHT_SENSOR
  manualCover = false;
#endif
  remoteHold = shadeHold = clockHeld = false;
  lastDark = coverIsDark();
  lightChangedAt = millis();
  lastMazeLog = millis() - MAZE_LOG_INTERVAL_MS;
  pausedMs = 0;
  idleLedOn = false;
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

// 대기 중에만 짧게 켠다. 명령으로 해석되지 않은 Bluetooth 바이트도 눈으로 확인할 수 있다.
void pulseIdleLed() {
  idleLedAt = millis();
  idleLedOn = true;
  digitalWrite(STOP_LED, HIGH);
}

void reportLink(Stream &port) {
  const bool detected = displayAvailable();
  port.print(&port == &bluetooth ? F("PONG BT LCD=") : F("PONG USB LCD="));
  if (detected) {
    port.print(F("0x"));
    port.print(lcdAddress, HEX);
  } else {
    port.print(lcdError);
  }
  port.print(F(" BT_RX="));
  port.println(btRxBytes);
}

void dispatch(char *command, Stream &port) {
  while (*command == ' ' || *command == '\t') ++command;
  size_t n = strlen(command);
  while (n && (command[n-1] == ' ' || command[n-1] == '\t')) command[--n] = 0;
  if (!n || bfsPending) return;
  if (strcmp(command, "bfs") == 0) {
    if (haveScan) {
      // 중첩된 주행·센서 호출에서 먼저 빠져나온 다음 loop에서 BFS 메모리를 쓴다.
      Motion::stop();
      cancelled = true;
      bfsPending = true;
    } else if (mode == IDLE) port.println(F("No scan"));
    return;
  }
  if (mode != IDLE) {
    if (strcmp(command, "abort") == 0) {
      trip(F("Aborted"));
    } else if (!cancelled && (strcmp(command, "stop") == 0 || (n == 1 && *command == 'p'))) {
      remoteHold = true;
      syncHold();
      digitalWrite(STOP_LED, HIGH);
    } else if (!cancelled && (strcmp(command, "start") == 0 || (n == 1 && *command == 'd'))) {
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
  if (strcmp(command, "?") == 0 || strcmp(command, "ping") == 0) reportLink(port);
  else if (&port == &Serial && strcmp(command, "btcheck") == 0) {
    bluetooth.println(F("BT TEST"));
    Serial.println(F("BT TEST sent"));
  } else if (strcmp(command, "run1") == 0) arm(MAZE);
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
    port.println(F("ping run1 run2 run3 park read turns turns reset solve bfs"));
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
    if (c < 0) break;
    if (&rx == &btInput) {
      ++btRxBytes;
      if (mode == IDLE) pulseIdleLed();
    }
    rx.lastByte = millis();
    if (c == '\n' || c == '\r') finishCommand(port, rx);
    else {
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

// 현재 동작 안에서 복구한다. 선을 다시 찾기 전에는 경로의 다음 단계로 넘어가지 않는다.
bool recoverMazeTurn(int16_t recenterMs, Motion::TurnKind kind) {
  if (cancelled) return false;
  findingTurnLine = true;
  showMaze();
  const bool recovered = Motion::recoverTurn(recenterMs, kind);
  findingTurnLine = false;
  if (recovered) showMaze();
  return recovered;
}

bool runMaze() {
  // 한 칸은 직선 주행 끝에서 실행할 동작이다. SHADE는 다음 직선에서 암막을 한 번 확인한다.
  // 유턴 직후에는 차체가 암막에 닿을 때 앞 센서가 아직 복귀 T자를 처리 중일 수 있다.
  enum Action : int8_t { LEFT90 = -1, RIGHT90 = 1, END180, RETURN_T, THROUGH, SHADE };
  static const Action route[] = {
    LEFT90, END180, SHADE, RETURN_T,     // 출발점 쪽 가지를 지나 직진
    THROUGH, RIGHT90, LEFT90, LEFT90,   // 첫 암막 아래쪽의 첫 갈림길은 직진
    THROUGH, LEFT90, LEFT90, RIGHT90,   // 하단 가운데 갈림길도 직진
    SHADE, LEFT90                       // 두 번째 암막을 지나 구간 2로 진입
  };
  constexpr uint8_t routeLength = sizeof(route) / sizeof(route[0]);
  if (WHITE_FLOOR_TEST && !Motion::approachLine()) return false;
  bool afterStraight = false;
  for (uint8_t step = 0; step < routeLength; ++step) {
    const Action action = route[step];
    if (action == SHADE) {
      shadeArmed = true;
      lightChangedAt = millis();  // 회전 중의 어두운 시간은 포함하지 않는다.
      continue;
    }
    if (!serviceMotion()) return false;
    const bool returning = action == RETURN_T;
    // 첫 암막 뒤 왼쪽 가지를 직진한 다음의 우회전만 짧은 C+R 신호를 따로 확인한다.
    const bool firstRight = action == RIGHT90 && afterStraight && covers == 1;
    const bool turning = action == LEFT90 || action == RIGHT90;
    const bool afterFirstRight = action == LEFT90 && covers == 1 && step && route[step - 1] == RIGHT90;
    const uint16_t turnLead = turning ? TURN_EARLY_MS + (afterFirstRight ? AFTER_R1_EARLY_MS : 0) : 0;
    using Motion::MazeGoal;
    const MazeGoal goal = returning ? MazeGoal::ReturnT :
                          action == THROUGH ? MazeGoal::Through :
                          firstRight ? MazeGoal::FirstRight :
                          action == END180 ? MazeGoal::End : MazeGoal::Normal;
    const Motion::Arrival arrival = Motion::followToNode(
        true, false, afterStraight, goal, turnLead);
    if (arrival == Motion::LEG_TIMEOUT) { trip(F("Maze timeout")); return false; }
    if (arrival == Motion::NO_START_LINE) { trip(F("Start line lost")); return false; }
    if (arrival == Motion::FAILED) return false;
    if (shadeArmed && !returning) {
      trip(covers == 0 ? F("Shade 1 missed") : F("Shade 2 missed"));
      return false;
    }

    // 센서로 예정된 출구를 확인한다. 다른 방향으로 대체하지 않는다.
    afterStraight = returning || action == THROUGH;
    if (afterStraight) {
      if (!Motion::straightExit) {
        trip(returning ? F("T straight lost") : F("Straight lost"));
        return false;
      }
      // 복귀 T자는 오른쪽 가지다. 그 신호를 놓친 채 암막까지 지난 뒤
      // 왼쪽 가지와 직진선만 확인했다면 이미 다음 THROUGH를 통과한 것이다.
      if (returning && covers == 1 && Motion::leftExit && !Motion::rightExit &&
          step + 1 < routeLength && route[step + 1] == THROUGH) {
        ++step;
        mazeLog.finish();
        bluetooth.println(F("SYNC R1"));
      }
      continue;
    }
    int16_t recenterMs = 0;
    if (action == END180) {
      // 막다른 길을 비스듬히 지나면 한쪽 가지로 보이기도 한다.
      if (Motion::straightExit || (Motion::leftExit && Motion::rightExit)) {
        trip(F("Expected end"));
        return false;
      }
      if (!Motion::turnAtFirstEnd(Motion::leftExit, recenterMs) &&
          !recoverMazeTurn(recenterMs, Motion::MAZE_180)) return false;
      continue;
    }
    const bool left = action == LEFT90;
    if (arrival != Motion::JUNCTION || !(left ? Motion::leftExit : Motion::rightExit)) {
      trip(left ? F("Left missing") : F("Right missing"));
      return false;
    }
    const bool tee = Motion::leftExit && Motion::rightExit && !Motion::straightExit;
    // 첫 우회전은 직진로에 난 오른쪽 가지다. 그 다음 정면 T자에서 대신 돌지 않는다.
    if (firstRight && tee) { trip(F("Right 1 missed")); return false; }
    if (!Motion::turn(action, &recenterMs) &&
        !recoverMazeTurn(recenterMs, left ? Motion::LEFT_90 : Motion::RIGHT_90)) return false;
  }
  return covers == 2;
}

void runCourse() {
  if (cancelled) return;
  if (mode == MAZE) {
    bluetooth.println(F("MODE LFS"));
    if (!runMaze()) {
      if (!cancelled) trip(F("Maze incomplete"));
      return;
    }
    mazeLog.finish();
    mode = LINK;
    screen(F("2  Bluetooth"), F("p stop  d start"));
  }
  const bool directGrid = mode == GRID || mode == PARK_ONLY;
  Survey::prepareGuard();
  if (directGrid) bluetooth.println(F("GRID ENTRY"));
  // 격자 진입 시에는 Start에서 서쪽으로 주행하여 첫 십자 교차로에 도착한다.
  const Motion::Arrival entry = Motion::followToNode(false, directGrid, false, Motion::MazeGoal::GridEntry);
  if (entry != Motion::JUNCTION) {
    if (Survey::blockedAhead) trip(F("Road obstacle"));
    else trip(entry == Motion::NO_START_LINE ? F("Grid start lost") : F("Grid entry?"));
    return;
  }
  bool parkingOnly = mode == PARK_ONLY;
  mode = parkingOnly ? PARK_ONLY : GRID;
  mazeLog.finish();
  bluetooth.println(parkingOnly ? F("GRID PARK") : F("GRID SCAN"));
  screen(F("3  Grid"), parkingOnly ? F("Finding parking") : F("Scanning"));
  haveScan = !parkingOnly;
  if (!Survey::run(parkingOnly, scanWalls, scanObjects)) {
    trip(F("Survey stopped")); return;
  }
  Motion::stop();
  mazeLog.finish();
  bluetooth.println(F("PARKED"));
  // 모터 정지 직후의 관성 주행이 끝난 다음에만 평가 결과를 표시한다.
  uint32_t stoppedAt = millis();
  while (millis() - stoppedAt < 400) {
    if (!serviceMotion()) return;
  }
  if (parkingOnly) screen(F("Parked"), F("Parking only"));
  else results(scanWalls, scanObjects, PARKED_RESULT);
}

void setup() {
  Motion::begin(logDrive);
  Survey::begin();
#ifdef USE_LIGHT_SENSOR
  pinMode(LIGHT_PIN, INPUT);
#endif
  pinMode(STOP_LED, OUTPUT);
  digitalWrite(STOP_LED, LOW);
  Serial.begin(9600);
  bluetooth.begin(9600);
  beginDisplay();
  if (AUTO_RUN1_ON_BOOT) arm(MAZE);
  else {
    screen(F("Ready"), F("run1 run2 run3"));
    pulseIdleLed();
  }
}

void loop() {
  pollCommands();
  if (idleLedOn && millis() - idleLedAt >= 300) {
    idleLedOn = false;
    digitalWrite(STOP_LED, LOW);
  }
  if (launchPending) {
    launchPending = false;
    runCourse();
    Motion::stop();
    digitalWrite(STOP_LED, LOW);
    mode = IDLE;
  }
  if (bfsPending) {
    bfsPending = false;
    mazeLog.finish();
    results(scanWalls, scanObjects, SCAN_RESULT);
  }
  if (lcd && cycleResultPages && millis() - pageSince >= RESULT_PAGE_MS) {
    routePage = !routePage;
    showResultPage();
  }
}
