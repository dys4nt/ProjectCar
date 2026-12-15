#include "Motion.h"
#include "Survey.h"

// 메인 스케치의 정지/재개, 일시정지를 제외한 시계, 주행 중 근거리 감시.
bool serviceMotion();
uint32_t motionTime();

namespace Motion {
bool leftExit = false, straightExit = false, rightExit = false;
namespace {
constexpr uint8_t LEFT = 4, CENTER = 2, RIGHT = 1, SIDES = LEFT | RIGHT;
constexpr uint16_t MIXED_CONFIRM_MS = 12;
constexpr uint16_t CORNER_SIDE_MS = 24;
constexpr uint16_t DEPART_MS = 90;
constexpr uint16_t CENTER_STABLE_MS = 20;

// 직교 도로에서 좌·우 90도와 서로 다른 출력의 180도는 별도로 측정한다.
struct TurnHistory {
  uint16_t samples[TURN_AVG_SAMPLES];
  uint8_t count, next;

  TurnStats stats(uint16_t initial) const {
    if (!count) return {0, initial, 0};
    uint32_t sum = 0;
    for (uint8_t i = 0; i < count; ++i) sum += samples[i];
    const uint16_t mean = (sum + count / 2) / count;
    // 첫 한 번의 차체 기울기가 다음 회전을 크게 바꾸지 않도록 절반만 반영한다.
    const uint16_t target = count == 1 ? (uint32_t(initial) + mean + 1) / 2 : mean;
    return {mean, target, count};
  }

  void record(uint32_t ms, uint16_t initial, uint16_t target) {
    // 다른 축의 선, 한 바퀴를 더 돈 경우, 기존 평균에서 급격히 벗어난 측정은 제외한다.
    if (ms * 100 < 70UL * initial || ms * 100 > 140UL * initial) return;
    if (count >= 2 && (ms * 4 < 3UL * target || ms * 4 > 5UL * target)) return;
    samples[next] = ms;
    next = (next + 1) % TURN_AVG_SAMPLES;
    if (count < TURN_AVG_SAMPLES) ++count;
  }
};
TurnHistory history[GRID_180 + 1] = {};
uint16_t lastMazeLeftMs = 0;  // 방금 끝난 좌회전의 실측치. 재탐색으로 끝난 경우는 0.
bool rejectedFirstUBranch = false;  // 첫 유턴 때 걸러낸 가지를 후속 좌우 탐색에서도 구분한다.

uint16_t initialTurnMs(TurnKind kind, uint16_t quarterMs) {
  if (kind == MAZE_180) return 2UL * quarterMs * SPIN_PWM / UTURN_PWM;
  if (kind == GRID_180) return 2UL * quarterMs;
  return quarterMs;
}
}  // namespace

TurnStats turnStats(TurnKind kind) {
  uint16_t quarterMs = TURN_90_MS;
  if ((kind == GRID_180 || kind == MAZE_180) && !history[kind].count) {
    // 두 유턴 모두 시계 방향이다. 직접 측정하기 전까지만 우회전 기록을 참고한다.
    const uint16_t right = history[RIGHT_90].stats(TURN_90_MS).targetMs;
    const uint16_t margin = TURN_90_MS / 10;
    quarterMs = constrain(right, uint16_t(TURN_90_MS - margin), uint16_t(TURN_90_MS + margin));
  }
  return history[kind].stats(initialTurnMs(kind, quarterMs));
}

void resetTurnTimings() {
  for (TurnHistory &h : history) h = TurnHistory{};
  lastMazeLeftMs = 0;
}

int LineReading::contrast(uint8_t i) const {
  const int delta = value[i] - LINE_THRESHOLD[i];
  return BLACK_IS_HIGH ? delta : -delta;
}

LineReading readLine() {
  LineReading line = {{0, 0, 0}, 0};
  for (uint8_t i = 0; i < 3; ++i) {
    line.value[i] = analogRead(LINE_PINS[i]);
    if (line.contrast(i) > 0) line.mask |= LEFT >> i;
  }
  return line;
}

namespace {
DriveLogger driveLogger = nullptr;

int trimmed(int power, int trim, int minimum) {
  if (!power) return 0;
  const int magnitude = constrain(abs(power) + trim, minimum, 255);
  return power > 0 ? magnitude : -magnitude;
}

void wheel(uint8_t enable, uint8_t forward, uint8_t reverse, int power) {
  if (power == 0) {
    digitalWrite(forward, LOW);
    digitalWrite(reverse, LOW);
    analogWrite(enable, 255);  // EN HIGH, 양쪽 입력 LOW로 동적 제동
    return;
  }
  // 방향을 바꾸면 이전 방향 입력부터 끄고, 새 속도를 설정한 후 반대쪽을 켠다.
  digitalWrite(power > 0 ? reverse : forward, LOW);
  analogWrite(enable, abs(power));
  digitalWrite(power > 0 ? forward : reverse, HIGH);
}

void drive(int left, int right, int minimum = 0,
           const __FlashStringHelper *phase = nullptr, const LineReading *line = nullptr) {
  left = trimmed(left, LEFT_TRIM, minimum);
  right = trimmed(right, RIGHT_TRIM, minimum);
  const int leftSignal = REVERSE_LEFT ? -left : left;
  const int rightSignal = REVERSE_RIGHT ? -right : right;
  // 속도 보정과 극성은 차체 좌우 기준으로 적용한 뒤 실제 채널로 보낸다.
  wheel(EN_A, IN_1, IN_2, SWAP_MOTOR_CHANNELS ? rightSignal : leftSignal);
  wheel(EN_B, IN_3, IN_4, SWAP_MOTOR_CHANNELS ? leftSignal : rightSignal);
  if (!left && !right) return;  // 제동은 즉시 완료한다.
  // HC-06 송신 시간을 기존 제어 루프의 2 ms 대기에 포함한다.
  const uint32_t before = motionTime();
  if (driveLogger) driveLogger(phase, line, left, right);
  const uint32_t spent = motionTime() - before;
  if (spent < 2) delay(2 - spent);
}

int lineError(const LineReading &line) {
  // 원시값에 가중치를 주면 같은 바닥에서도 한쪽으로 쏠린다. 차이를 먼저 계산한다.
  const int delta = line.contrast(0) - line.contrast(2);
  if (abs(delta) <= 4) return 0;
  return delta > 0 ? int32_t(delta) * LINE_LEFT_MM / LINE_RIGHT_MM : delta;
}

void track(const LineReading &line) {
  const int delta = lineError(line);
  const int correction = constrain(delta / 4, -65, 65);
  drive(DRIVE_PWM - correction, DRIVE_PWM + correction, 0, F("MOVE"), &line);
}
}  // namespace

int LineReading::mazeCorrection() const {
  if ((mask & SIDES) == SIDES) return 0;
  const int error = lineError(*this);
  const int limit = (mask == LEFT || mask == RIGHT) ? MAZE_STEER_LIMIT : MAZE_CENTER_LIMIT;
  const int correction = error / MAZE_STEER_DIVISOR;
  return constrain(correction, -limit, limit);
}

namespace {
// 한쪽 센서만으로 회전을 결정하지 않는다. 보정 중 중앙으로 복귀하면 후보를 버린다.
struct MazeMark {
  uint8_t sides = 0, initialBranch = 0;
  uint32_t firstAt = 0, mixedAt = 0, firstRightAt = 0;
  int centerPeak = 0, rightPeak = 0;
  bool fromCenter = false, mixed = false, strong = false, sawCenter = false;
  bool firstRightPair = false;

  bool crossingLeftGap() const {
    return LEFT_HAS_GAP && sides == LEFT && !sawCenter;
  }

  void observe(const LineReading &line, uint32_t now, bool firstRight) {
    // 오른쪽과 중앙 모두 선명한 동안만 연속 시간을 잰다. 약한 겹침과 짧은 잡음은 제외한다.
    const bool pair = firstRight && line.mask == (CENTER | RIGHT) &&
                      line.contrast(1) >= FIRST_RIGHT_CONTRAST &&
                      line.contrast(2) >= FIRST_RIGHT_CONTRAST;
    if (pair && !firstRightPair) firstRightAt = now;
    firstRightPair = pair;
    if (line.mask != initialBranch) initialBranch = 0;
    // C는 직진 구간, R은 지금 선을 밟은 구간 안에서만 최대 대비를 갱신한다.
    if (line.mask == CENTER && line.contrast(1) > centerPeak) centerPeak = line.contrast(1);
    if (!(line.mask & RIGHT)) rightPeak = 0;
    else if (line.contrast(2) > rightPeak) rightPeak = line.contrast(2);
  }

  bool rightBranch(const LineReading &line) const {
    // 폭 50 mm인 한 줄에 C와 R이 동시에 걸칠 수 있다. 조향 중 한 신호가 약해지면 보류한다.
    if (!RIGHT_OVERLAPS) return true;
    return 100L * line.contrast(1) >= int32_t(centerPeak) * RIGHT_BRANCH_PERCENT &&
           100L * line.contrast(2) >= int32_t(rightPeak) * RIGHT_BRANCH_PERCENT &&
           2 * line.contrast(2) >= centerPeak;
  }

  bool confirmed(const LineReading &line, uint32_t now, uint32_t lastCenter,
                 bool wasBlank, uint32_t blankAt) {
    const uint8_t mask = line.mask;
    if (!mask) {
      // ㄱ자는 중앙 → 한쪽 → 흰 바닥 순서다. 센서 사이를 지나는 짧은 공백은 기다린다.
      if (!wasBlank && (!fromCenter || now - firstAt < CORNER_SIDE_MS)) sides = 0;
      const uint16_t wait = crossingLeftGap() ? MAZE_LEFT_GAP_MS : MAZE_CORNER_GAP_MS;
      return sides && wasBlank && now - blankAt >= wait;
    }
    const uint8_t arms = mask & SIDES;
    if (!arms) {
      sides = 0;
      return false;
    }
    if (wasBlank || arms != sides) {
      firstAt = now;
      sides = arms;
      fromCenter = now - lastCenter <= MAZE_CORNER_GAP_MS;
      mixed = sawCenter = false;
    }
    if (arms == SIDES) return now - firstAt >= MIXED_CONFIRM_MS;
    if (!(mask & CENTER)) {
      mixed = false;
      return false;
    }
    sawCenter = true;
    if (!mixed) {
      mixedAt = now;
      mixed = true;
      strong = false;
    }
    // 직선 테이프 한 줄의 가장자리에 두 센서가 걸쳐 있으면 두 신호가 모두 약하다.
    // 한쪽 분기는 두 신호의 합이 직선에서 기록한 중앙 신호만큼 강할 때만 인정한다.
    if (line.contrast(1) + line.contrast(arms == LEFT ? 0 : 2) >= centerPeak) strong = true;
    // 한쪽만 오래 읽은 뒤 중앙이 뒤늦게 들어오면 이탈에서 복귀 중이다.
    // 직전 교차로를 직진한 시점에 이미 다음 가지 위였다면 남은 구간만 확인할 수 있다.
    if (mixedAt - firstAt > MAZE_BRANCH_LEAD_MS) return false;
    if (firstRightPair && now - firstRightAt >= FIRST_RIGHT_CONFIRM_MS) return true;
    const uint16_t confirmMs = initialBranch ? CORNER_SIDE_MS :
                               (arms == RIGHT ? MAZE_RIGHT_BRANCH_MS : MAZE_BRANCH_MS);
    if (!strong || now - mixedAt < confirmMs) return false;
    return arms != RIGHT || rightBranch(line);
  }
};

bool permitted(bool guard) {
  if (!serviceMotion() || (guard && !pathClear())) {
    stop();
    return false;
  }
  return true;
}

enum SearchResult : uint8_t { FOUND, NO_LINE, INTERRUPTED };

SearchResult sweepForLine(int firstSpin, uint8_t degrees, bool guard, bool &waitForWhite) {
  // 한쪽 끝 → 반대쪽 끝 → 시작 방향. 선을 찾지 못해도 전진하지 않는다.
  // 한 번의 탐색은 수 초 이내다. 16비트 시계가 넘어가도 차이만 계산한다.
  const uint16_t swing = uint32_t(TURN_90_MS) * degrees / 90;
  uint16_t hitAt = 0;
  bool hit = false;
  for (uint8_t leg = 0; leg < 3; ++leg) {
    const int spin = leg == 1 ? -firstSpin : firstSpin;
    const uint16_t duration = leg == 1 ? swing * 2 : swing;
    const uint16_t start = motionTime();
    for (;;) {
      if (!permitted(guard)) return INTERRUPTED;
      const uint16_t now = motionTime();
      const LineReading line = readLine();
      if (!(line.mask & CENTER)) {
        waitForWhite = false;
        hit = false;
      } else if (!waitForWhite) {
        if (!hit) hitAt = now;
        hit = true;
        if (uint16_t(now - hitAt) >= CENTER_STABLE_MS) { stop(); return FOUND; }
      }
      if (uint16_t(now - start) >= duration) break;
      drive(spin, -spin, 0, F("FIND"), &line);
    }
  }
  stop();
  return NO_LINE;
}

SearchResult findLostLine(int lastCorrection, uint8_t degrees, bool guard) {
  bool waitForWhite = false;
  return sweepForLine(lastCorrection < 0 ? SPIN_PWM : -SPIN_PWM, degrees, guard, waitForWhite);
}

// 회전 중 측정한 테이프 폭의 절반만큼 가장자리에서 중앙으로 이동한다.
SearchResult alignTurn(int spin, uint16_t halfWidthMs, uint16_t dropout, uint16_t limit) {
  const uint32_t start = motionTime();
  bool hit = false;
  uint16_t firstHit = 0, lastHit = 0;
  for (;;) {
    if (!serviceMotion()) { stop(); return INTERRUPTED; }
    const uint16_t elapsed = motionTime() - start;
    if (elapsed > limit) break;
    const LineReading line = readLine();
    if (line.mask & CENTER) {
      if (!hit) firstHit = elapsed;
      hit = true;
      lastHit = elapsed;
      if (elapsed - firstHit >= halfWidthMs) { stop(); return FOUND; }
    } else if (hit && elapsed - lastHit > dropout) {
      break;
    }
    drive(spin, -spin, 0, F("BACK"), &line);
  }
  stop();
  return NO_LINE;
}

// 제동 후 관성으로 다시 벗어났거나 한순간만 검정이었던 경우에는 탐색을 이어간다.
SearchResult checkStoppedCenter() {
  const uint32_t stopped = motionTime();
  uint16_t stableSince = 0;
  bool stable = false;
  for (;;) {
    if (!serviceMotion()) return INTERRUPTED;
    const uint16_t elapsed = motionTime() - stopped;
    if (!(lineMask() & CENTER)) stable = false;
    else if (!stable) { stable = true; stableSince = elapsed; }
    else if (elapsed - stableSince >= CENTER_STABLE_MS) return FOUND;
    if (elapsed >= CENTER_STABLE_MS + UTURN_DROPOUT_MS) return NO_LINE;
    delay(2);
  }
}

// 노면에서 밀리거나 덜 돈 경우에는 반대쪽 경계까지 갔다가 역회전하지 않는다.
// 이미 검출한 쪽에서 C로 선이 넘어올 때까지만 두 바퀴를 반대 방향으로 천천히 돌린다.
bool lockGridTurn(int direction, uint16_t remaining) {
  const uint8_t side = direction > 0 ? RIGHT : LEFT;
  const int spin = direction * GRID_PIVOT_PWM;
  const uint32_t start = motionTime();
  uint16_t lastSide = 0, centeredAt = 0;
  // L-C 간격이 R-C보다 넓어 왼쪽은 센서 사이의 흰 구간도 더 길다.
  const uint16_t gap = direction > 0 ? 150 : 250;
  // 옆 센서가 계속 검정으로 고정돼도 시간 한도는 갱신하지 않는다.
  const uint16_t limit = remaining < 400 + gap ? remaining : 400 + gap;
  while (serviceMotion()) {
    const uint16_t elapsed = motionTime() - start;
    if (elapsed >= limit) break;
    const LineReading line = readLine();
    if (line.mask == CENTER) {
      if (!centeredAt) centeredAt = elapsed;
      if (elapsed - centeredAt >= GRID_LOCK_MS) {
        stop();
        return checkStoppedCenter() == FOUND;
      }
    } else {
      centeredAt = 0;
      if (line.mask & (SIDES ^ side)) break;
      if (line.mask & side) lastSide = elapsed;
      if (elapsed - lastSide > gap) break;
    }
    drive(spin, -spin, 0, F("LOCK"), &line);
  }
  stop();
  return false;
}

// 복귀 T자를 직진하거나 첫 우회전 축을 맞추는 동안 오른쪽 가지에 끌리지 않게 한다.
int mazeSteer(const LineReading &line, bool holdRight) {
  const int correction = line.mazeCorrection();
  if (holdRight && (line.mask & RIGHT) && correction < 0) return 0;
  return correction;
}

enum class JunctionKind : uint8_t { Normal, ReturnT, FirstRight };

Arrival centerJunction(uint32_t firstSideAt, uint8_t seenSides, bool requireCross, bool guard,
                       bool timingTape = true, JunctionKind kind = JunctionKind::Normal,
                       uint16_t turnEarlyMs = 0) {
  // 가지 판정 전까지 MAZE_EDGE_PWM으로 온 거리를 DRIVE_PWM 기준 시간으로 환산한다.
  const uint32_t leadMs = requireCross ? 0 :
      (motionTime() - firstSideAt) * (MAZE_EDGE_PWM - DRIVE_PWM) / DRIVE_PWM;
  uint32_t centerSince = 0, lastCenter = firstSideAt;
  uint32_t lastArmMs = 0, alignMs = AXLE_ALIGN_MS;
  uint32_t lastTapeAt = firstSideAt, lastSideAt = firstSideAt;
  bool centerSeen = false;
  bool throughLine = false;
  for (;;) {
    if (!permitted(guard)) {
      // 십자의 양쪽 가지를 지났고 중앙선 위에서 축 정렬을 거의 마친 경우에만
      // 새 교차로에 도착한 것으로 처리한다. 장애물을 향해 남은 거리를 채우지 않는다.
      if (guard && requireCross && Survey::blockedAhead && throughLine && centerSeen &&
          motionTime() - firstSideAt + Survey::ARRIVAL_MARGIN_MS >= alignMs &&
          lineMask() == CENTER) return JUNCTION;
      return FAILED;
    }
    const uint32_t now = motionTime();
    const LineReading line = readLine();
    // 같은 교차로의 가지는 초반에만 수집한다. 정렬 도중 늦게 읽힌 한쪽은 편차다.
    const bool onArms = requireCross || now - firstSideAt < MAZE_ARM_WINDOW_MS;
    // 왼쪽 가지를 밟고 있을 때 직진선 가장자리에 스친 R은 새 가지로 추가하지 않는다.
    const bool weakRight = !requireCross && RIGHT_OVERLAPS && seenSides == LEFT &&
                           5 * line.contrast(2) <= 2 * line.contrast(0);
    if (onArms && !weakRight) seenSides |= line.mask & SIDES;
    const uint32_t travelMs = now - firstSideAt + leadMs;
    // 양쪽 가지를 지난 후 중앙선이 계속 보인 십자에서는 잠시 흰색이 보여도 일찍 멈추지 않는다.
    if (line.mask) lastTapeAt = now;
    if (line.mask & SIDES) lastSideAt = now;
    if (line.mask == CENTER && now - lastSideAt >= MAZE_T_CLEAR_MS) throughLine = true;
    const bool tee = !requireCross && seenSides == SIDES && !throughLine &&
                     now - lastTapeAt >= MAZE_T_CLEAR_MS;
    if (timingTape) {
      // 격자에서는 두 바깥 센서 중 하나가 직진선을 계속 밟아도 폭 측정을 끝낸다.
      const uint8_t activeArms = line.mask & seenSides;
      if (requireCross ? activeArms == SIDES : activeArms != 0) {
        lastArmMs = travelMs;
      } else if (!lastArmMs || travelMs - lastArmMs >= TURN_DROPOUT_MS) {
        timingTape = false;
        // 50 mm를 통과한 시간으로 약 160 mm 전진 시간을 추정한다.
        // 이미 가지를 벗어났거나 비정상적으로 짧고 긴 펄스면 기본값을 유지한다.
        const uint32_t estimate = lastArmMs * LINE_CENTER_AHEAD_MM / TAPE_WIDTH_MM;
        if (estimate >= AXLE_ALIGN_MS / 2 && estimate <= 3UL * AXLE_ALIGN_MS / 2)
          alignMs = constrain(estimate, uint32_t(AXLE_MIN_MS), uint32_t(AXLE_MAX_MS));
      }
    }
    if (line.mask & CENTER) {
      lastCenter = now;
      if (!centerSeen) centerSince = now;
      centerSeen = true;
    } else {
      centerSeen = false;
    }
    // 측정한 테이프 폭과 속도 보정은 그대로 두고 제동 시점만 앞당긴다.
    const uint32_t brakeAt = alignMs - turnEarlyMs;
    if (travelMs >= brakeAt || (tee && travelMs + MAZE_T_EARLY_MS >= brakeAt)) {
      stop();
      leftExit = seenSides & LEFT;
      rightExit = seenSides & RIGHT;
      straightExit = centerSeen && now - centerSince >= CENTER_STABLE_MS;
      if (!straightExit && (requireCross || lastCenter - firstSideAt >= JUNCTION_RECHECK_MS ||
                           (line.mask & SIDES))) {
        // 옆 가지에 끌려 직진선을 놓쳤을 수 있다. 교차로에서 더 전진하지 않고 확인한다.
        const int first = (line.mask & SIDES) ? line.mazeCorrection() : (seenSides == LEFT ? -1 : 1);
        const uint8_t degrees = requireCross ? LINE_SEARCH_DEG : JUNCTION_SEARCH_DEG;
        const SearchResult result = findLostLine(first, degrees, guard);
        if (result == INTERRUPTED) return FAILED;
        straightExit = result == FOUND;
        if (tee && straightExit && travelMs < brakeAt) {
          // 미리 제동한 뒤 직진선을 되찾으면 탐색한 시간은 빼고 남은 정렬 거리를 채운다.
          const uint32_t resumed = motionTime();
          firstSideAt += resumed - now;
          lastTapeAt = lastCenter = resumed;
          centerSince = resumed - CENTER_STABLE_MS;
          centerSeen = throughLine = true;
          continue;
        }
      }
      if (requireCross && !(leftExit && rightExit && straightExit)) return FAILED;
      return JUNCTION;
    }
    // 가지를 통과한 뒤에도 정렬이 끝날 때까지 직진선의 편차를 계속 보정한다.
    const bool steer = !requireCross && (!onArms || !(line.mask & SIDES));
    const int correction = steer ? mazeSteer(line, kind != JunctionKind::Normal) : 0;
    // 센서 후보는 로그 간격보다 짧을 수 있어, 확정 후 축을 맞추는 동안 R1을 표시한다.
    const __FlashStringHelper *phase = kind == JunctionKind::FirstRight ? F("R1") : F("JCT");
    drive(DRIVE_PWM - correction, DRIVE_PWM + correction, requireCross ? 0 : MAZE_MIN_PWM,
          tee ? F("TEE") : phase, &line);
  }
}
}

void begin(DriveLogger logger) {
  driveLogger = logger;
  digitalWrite(EN_A, LOW);
  digitalWrite(EN_B, LOW);
  const uint8_t outputs[] = {EN_A, EN_B, IN_1, IN_2, IN_3, IN_4};
  for (uint8_t pin : outputs) pinMode(pin, OUTPUT);
  for (uint8_t pin : LINE_PINS) pinMode(pin, INPUT);
  stop();
}

void stop() { drive(0, 0); }

uint8_t lineMask() { return readLine().mask; }

bool approachLine() {
  while (permitted(false)) {
    if (lineMask() != 0) return true;
    drive(MAZE_DRIVE_PWM, MAZE_DRIVE_PWM, MAZE_MIN_PWM);
  }
  return false;
}

Arrival followToNode(bool deadEnds, bool guard, bool afterStraight, bool firstReturn,
                     bool firstRight, uint16_t turnEarlyMs) {
  // 오른쪽에 출발점이 있는 복귀 T자 다음은 왼쪽 갈림길이다.
  // 그 사이 C와 R이 직선에 함께 걸쳐도 같은 오른쪽 가지를 두 번 세지 않는다.
  const bool fromRight = deadEnds && afterStraight && !firstRight && rightExit && straightExit && !leftExit;
  leftExit = straightExit = rightExit = false;
  const uint32_t start = motionTime();
  const uint16_t timeLimit = deadEnds ? MAZE_LEG_TIMEOUT_MS : LEG_TIMEOUT_MS;
  uint32_t firstSideAt = 0, blankAt = 0, lastCenter = 0, mixedAt = 0;
  bool tracked = false, blank = false;
  bool mixedNow = false, credibleArm = false;
  uint8_t seenSides = 0;
  MazeMark maze;
  int lastCorrection = 0;
  for (;;) {
    if (!permitted(guard)) return FAILED;
    const uint32_t now = motionTime();
    if (now - start >= timeLimit) {
      stop();
      return deadEnds ? LEG_TIMEOUT : FAILED;
    }
    const LineReading line = readLine();
    const uint8_t sides = line.mask & SIDES;
    const bool leavingRight = fromRight && line.mask == (CENTER | RIGHT);
    if (!leavingRight && (afterStraight || firstReturn) && !tracked && sides && (line.mask & CENTER)) {
      maze.initialBranch = line.mask;
      maze.centerPeak = line.contrast(1);
    }
    maze.observe(line, now, firstRight);
    if (line.mask & CENTER) {
      tracked = true;
      lastCenter = now;
    }
    bool rollStraight = false;
    // 미로를 직진으로 통과하면 전방 160 mm의 센서가 이미 다음 분기에 걸릴 수 있다.
    // 출발·회전 직후에는 직전 가지를 다시 세지 않도록 대기한다.
    const bool departed = tracked && ((deadEnds && (afterStraight || firstReturn)) ||
                                      now - start >= DEPART_MS);
    if (departed && deadEnds) {
      if (!leavingRight && maze.confirmed(line, now, lastCenter, blank, blankAt)) {
        JunctionKind kind = JunctionKind::Normal;
        if (firstReturn) kind = JunctionKind::ReturnT;
        else if (firstRight && maze.sides == RIGHT) kind = JunctionKind::FirstRight;
        return centerJunction(maze.firstAt, maze.sides, false, guard, !maze.initialBranch,
                              kind, turnEarlyMs);
      }
    } else if (departed) {
      // 격자에서는 양쪽 가지가 모두 검출된 십자 교차로만 허용한다.
      const bool mixed = sides && (line.mask & CENTER) && (sides != RIGHT || maze.rightBranch(line));
      if (mixed && !mixedNow) mixedAt = now;
      mixedNow = mixed;
      if (seenSides && now - firstSideAt > GRID_ARM_WINDOW_MS) {
        // 격자의 모든 지점은 +. 중앙과 한쪽 가지만 지속해서 본 경우 위치 추정을 중단.
        if (credibleArm) { stop(); return FAILED; }
        seenSides = 0;
      }
      if (sides) {
        if (!seenSides) {
          firstSideAt = now;
          credibleArm = false;
        }
        seenSides |= sides;
        const bool possibleOverlap = RIGHT_OVERLAPS && sides == RIGHT;
        const uint16_t confirmMs = possibleOverlap ? GRID_RIGHT_CONFIRM_MS : MIXED_CONFIRM_MS;
        if (mixed && now - mixedAt >= confirmMs) credibleArm = true;
        rollStraight = (mixed && !possibleOverlap) || sides == SIDES;
        if (seenSides == SIDES && now - firstSideAt >= MIXED_CONFIRM_MS)
          return centerJunction(firstSideAt, seenSides, true, guard);
      }
    }
    if (line.mask) {
      blank = false;
      if (deadEnds) {
        lastCorrection = mazeSteer(line, firstReturn || maze.firstRightPair);
        const bool correcting = sides || abs(lastCorrection) > MAZE_STRAIGHT_LIMIT;
        const int speed = correcting ? MAZE_EDGE_PWM : MAZE_DRIVE_PWM;
        drive(speed - lastCorrection, speed + lastCorrection, MAZE_MIN_PWM,
              correcting ? F("FIX") : nullptr, &line);
      } else if (rollStraight) drive(DRIVE_PWM, DRIVE_PWM, 0, F("CROSS"), &line);
      else track(line);
    } else {
      if (!blank) blankAt = now;
      blank = true;
      // 축이 교점에서 밀렸으면 정차 때 C가 맞아도 출발하면서 곧 선을 잃는다.
      // 격자 출발 직후에는 흰 바닥을 길게 달리기 전에 기존 제자리 탐색을 쓴다.
      const bool leavingGrid = guard && !deadEnds && tracked && blankAt - start < GRID_EXIT_MS;
      if (now - blankAt >= (leavingGrid ? GRID_EXIT_GAP_MS : END_CONFIRM_MS) && !maze.crossingLeftGap()) {
        stop();
        // 출발 때 바깥 센서만 선을 스친 경우에도 한 번은 중앙선을 탐색한다.
        if (!tracked && !deadEnds) return FAILED;
        const SearchResult recovery = findLostLine(lastCorrection, LINE_SEARCH_DEG, guard);
        if (recovery == INTERRUPTED) return FAILED;
        if (recovery == FOUND) {
          tracked = true;
          blank = mixedNow = credibleArm = false;
          maze = MazeMark{};
          lastCorrection = 0;
          seenSides = 0;
          lastCenter = motionTime();
          continue;
        }
        if (!tracked) return NO_START_LINE;
        return deadEnds ? DEAD_END : FAILED;
      }
      // 검정 기준을 넘지 않아도 좌우 반사량 차이로 센서 사이에 있는 선을 따라간다.
      int correction = deadEnds ? line.mazeCorrection() : 0;
      if (deadEnds && maze.crossingLeftGap() && lastCorrection > 0 && correction >= 0) {
        // L에서 C까지 선을 못 보는 동안에만 직전 조향을 유지한다.
        const int hold = lastCorrection < MAZE_LEFT_HOLD_PWM ? lastCorrection : MAZE_LEFT_HOLD_PWM;
        if (correction < hold) correction = hold;
      }
      if (correction) lastCorrection = correction;
      const int speed = deadEnds ? (maze.sides ? MAZE_EDGE_PWM : MAZE_GAP_PWM) : CREEP_PWM;
      drive(speed - correction, speed + correction, deadEnds ? MAZE_MIN_PWM : 0, F("GAP"), &line);
    }
  }
}

bool advanceBeforeLeft() {
  // 교차로 판정이 끝난 뒤에는 흰 바닥에서도 직진한다. 정지·암막 대기 시간은 제외한다.
  const uint32_t start = motionTime();
  while (motionTime() - start < MAZE_LEFT_ADVANCE_MS) {
    if (!permitted(false)) return false;
    drive(DRIVE_PWM, DRIVE_PWM, MAZE_MIN_PWM, F("ADV"));
  }
  stop();
  return true;
}

bool findFirstStraight() {
  // 180도를 지나친 경우 직진선이 왼쪽에 있다. 출발점 방향(오른쪽 90도)은 찾지 않는다.
  bool waitForWhite = false;
  return sweepForLine(-SPIN_PWM, FIRST_T_SEARCH_DEG, false, waitForWhite) == FOUND;
}

// 첫 T자의 짧은 막다른 길에서는 돌아갈 선이 출발점 쪽 가지와 이어져 보일 수 있다.
// 일반 유턴처럼 계속 돌거나, 놓친 위치에서 다시 바깥쪽으로 탐색하지 않는다.
bool turnAtFirstEnd(bool left, int16_t &recenterMs) {
  stop();
  if (!serviceMotion()) return false;
  const TurnStats previous = turnStats(MAZE_180);
  const uint16_t nominal = initialTurnMs(MAZE_180, TURN_90_MS);
  // 같은 주행에서 바로 앞의 90도 실측으로 배터리·노면 변화에 따른 속도 차이를 확인한다.
  const uint32_t recent = initialTurnMs(MAZE_180, lastMazeLeftMs);
  uint32_t target = previous.targetMs;
  if (recent) {
    // 과거 기록과 6% 넘게 차이 나면 옛 기록으로 복귀선 탐색이 밀리지 않게 한다.
    const bool shifted = target * 100 < recent * 94 || target * 100 > recent * 106;
    target = shifted ? recent : (target + recent) / 2;
  }
  const bool slow = recent > nominal * 110UL / 100;
  const uint32_t ceiling = nominal * (slow ? 125UL : 110UL) / 100;
  target = constrain(target, uint32_t(nominal * 80UL / 100), ceiling);
  // 유턴 한도 안의 상대 시간만 16비트로 보관한다. 절대 시각과 비율 계산은 32비트다.
  const uint16_t low = target * FIRST_U_MIN_DEG / 180;
  const uint16_t high = target * FIRST_U_MAX_DEG / 180;
  // A1이 반경 160 mm에서 50 mm를 지나려면 약 18도, 즉 유턴 시간의 약 10%가 걸린다.
  const uint16_t tapeMs = target * TAPE_WIDTH_MM * 57 / (180UL * LINE_CENTER_AHEAD_MM);
  const uint32_t slowLimit = target * 103 / FIRST_U_SLOW_PCT;  // 가속·샘플링 여유 3%
  const int spin = left ? -UTURN_PWM : UTURN_PWM;
  // atan(70/160) ≈ 24°, atan(40/160) ≈ 14°. 회전 방향 쪽 센서가 먼저 선에 닿는다.
  const uint8_t leading = left ? LEFT : RIGHT;
  const uint8_t leadDeg = left ? 24 : 14;
  const uint32_t start = motionTime();
  uint32_t position = 0;
  rejectedFirstUBranch = false;
  for (uint8_t pass = 0; pass <= FIRST_U_PASSES; ++pass) {
    const bool reverse = pass & 1;
    const int power = reverse ? -spin : spin;
    const uint32_t origin = position;
    // 시간으로 추정한 현재 위치에서 출발한다. 마지막 탐색은 180도 쪽에서 끝낸다.
    const bool finalSweep = pass && (pass == FIRST_U_PASSES || rejectedFirstUBranch);
    const uint32_t end = finalSweep ? target : (reverse ? low - tapeMs : high);
    const uint32_t span = reverse ? origin - end : end - origin;
    const uint32_t legStart = motionTime();
    bool cleared = false, hit = false, leadingOn = false;
    uint16_t hitAt = 0, lastHit = 0, leadAt = 0;
    uint16_t gapPct = 0;
    for (;;) {
      if (!serviceMotion()) { stop(); return false; }
      const uint32_t now = motionTime();
      const uint16_t elapsed = now - legStart;
      position = reverse ? origin - elapsed : origin + elapsed;
      // 시간 초과나 정렬 실패 시에도 이미 돈 각도를 다시 돌지 않는다. 시계 방향이 양수다.
      recenterMs = (left ? -1 : 1) * (int16_t(target) - int16_t(position));
      if (now - start >= UTURN_TIMEOUT_MS) { stop(); return false; }
      const LineReading line = readLine();
      const bool center = line.mask & CENTER;
      if (!center && (pass || elapsed >= target * 120 / 180)) cleared = true;
      if (!pass) {
        if (!leadingOn && (line.mask & leading)) leadAt = elapsed;
        leadingOn = line.mask & leading;
      }
      if (cleared && center) {
        if (!hit) {
          hitAt = elapsed;
          // 예상 A1 진입각은 180° - 9°. 선행 센서와 A1 간 시간차를 이론값의 %로 환산한다.
          // 같은 선을 지났으면 속도가 바뀌어도 약 100%다. 방향을 바꾼 뒤에는 쓰지 않는다.
          if (leadAt) gapPct = (hitAt - leadAt) * 17100UL / (uint32_t(hitAt) * leadDeg);
        }
        hit = true;
        lastHit = elapsed;
      }

      const bool paired = gapPct >= 93 && gapPct <= 111;
      const bool early = gapPct > 111 && gapPct <= 135;
      const bool late = gapPct >= 72 && gapPct < 93;
      bool atLimit = elapsed >= span;
      if (!pass && atLimit && FIRST_U_SLOW_PCT < 100) {
        // 20% 느리면 예상 196도에 실제로는 약 157도다. R이 막 들어올 때라
        // 반 폭만 더 훑고, 최근 옆 센서 신호가 있으면 A1까지의 시간차를 기다린다.
        if (!hit) {
          const bool recentSide = leadAt && elapsed - leadAt <= slowLimit * (leadDeg + 4) / 180;
          atLimit = elapsed >= (recentSide ? slowLimit : high + tapeMs / 2);
        } else if ((paired && hitAt >= target) || (early && hitAt + tapeMs / 2 >= low)) {
          // 늦게 들어온 선은 반대쪽 경계까지 읽어 폭을 검증한다.
          atLimit = elapsed >= slowLimit + tapeMs || elapsed - hitAt >= 2 * tapeMs;
        }
      }

      const bool complete = hit && elapsed - lastHit > UTURN_DROPOUT_MS;
      if (hit && (complete || atLimit)) {
        const uint32_t width = lastHit - hitAt;
        const bool broad = 2 * width > 3 * tapeMs;
        const bool regular = complete && !broad;
        uint16_t mid = hitAt + (regular ? width : tapeMs) / 2;
        // 150도 부근의 가지와 복귀선이 붙어 있으면 180도에 가장 가까운 검정 구간에 맞춘다.
        if (!pass && broad && hitAt + tapeMs < target) {
          const uint32_t wanted = !complete && center ? target * 175 / 180 : target;
          mid = constrain(wanted, hitAt + tapeMs / 2, lastHit - tapeMs / 2);
        }
        const uint32_t aim = reverse ? origin - mid : origin + mid;
        // 예상 범위 밖에서는 센서 순서와 테이프 폭이 모두 맞아야 한다.
        // 150도에서 같은 폭을 지나면 약 12%, 210도에서는 약 8.5%가 된다.
        const bool thin = width * 1000 < aim * 92;
        const bool thick = width * 1000 > aim * 110;
        const bool nearTarget = aim + tapeMs / 4 >= target && aim <= target + tapeMs / 4;
        const bool wideEdge = nearTarget ? width * 1000 > aim * 114 : thick;
        const bool conflict = !broad && ((early && (!complete || wideEdge)) ||
                                         (late && (!complete || thin)));
        // 역방향 제동과 넓은 교차선에서만 하한에 반 폭의 여유를 둔다.
        const uint32_t lowerBound = reverse || broad ? low - tapeMs / 2 : low;
        const bool inWindow = aim >= lowerBound && aim <= high &&
                              (!broad || pass || hitAt > target * 130 / 180);
        const bool verified = regular && paired && !thin && !thick;
        const bool slowHit = verified && aim > high && aim <= slowLimit;
        const bool fastHit = verified && aim < low && aim >= target * 80 / 100 &&
                             gapPct <= 104 && width * 1000 <= aim * 100;
        // 한 번 거른 가지를 역방향에서 단순히 시간만 보고 채택하지 않는다.
        if (!pass && (conflict || (hitAt > target && (aim > high || atLimit)) ||
                      (regular && width >= tapeMs / 3 && aim < low))) rejectedFirstUBranch = true;
        if (width >= tapeMs / 3 && mid <= lastHit && !conflict && !(pass && rejectedFirstUBranch) &&
            (inWindow || slowHit || fastHit)) {
          stop();
          const uint32_t braking = motionTime();
          while (motionTime() - braking < FIRST_U_BRAKE_MS) {
            if (!serviceMotion()) return false;
            delay(2);
          }
          // 넓은 선에서도 실제로 지나온 거리만큼만 되돌아간다.
          const uint32_t back = center && (lineMask() & CENTER) ? elapsed - mid : lastHit - mid;
          const uint32_t alignStart = motionTime();
          const SearchResult aligned = alignTurn(-power, back, UTURN_DROPOUT_MS, elapsed - mid + tapeMs);
          recenterMs += (power > 0 ? 1 : -1) * int16_t(motionTime() - alignStart);
          if (aligned != FOUND || checkStoppedCenter() != FOUND) return false;
          if (!pass && !left && regular && inWindow && aim * 100 >= target * 95 &&
              aim * 100 <= target * 105)
            history[MAZE_180].record(aim, nominal, target);
          return true;
        }
        hit = false;
      }
      if (atLimit) break;
      drive(power, -power, 0, pass ? F("FIND") : elapsed >= high ? F("SLOW") : F("U180"), &line);
    }
    stop();
    if (finalSweep) break;
  }
  return false;
}

bool turn(int8_t quarters, int16_t *recenterMs) {
  stop();
  if (!serviceMotion()) return false;
  if (quarters == 0) return true;
  if (quarters != 1 && quarters != -1 && quarters != 2) return false;
  const bool uTurn = quarters == 2;
  const bool mazeCorner = recenterMs != nullptr;
  const bool gridCorner = !mazeCorner && !uTurn;
  if (mazeCorner && uTurn) return false;
  if (mazeCorner) lastMazeLeftMs = 0;
  const int direction = quarters < 0 ? -1 : 1;
  const int spin = direction * SPIN_PWM;
  const TurnKind kind = uTurn ? GRID_180 : (direction < 0 ? LEFT_90 : RIGHT_90);
  const TurnStats timing = turnStats(kind);
  // 과거 기록과 현재 속도가 크게 달라도 복귀선(180도)까지 탐색하지 않는다.
  const uint16_t target = mazeCorner
      ? constrain(timing.targetMs, TURN_90_MS * 96UL / 100, TURN_90_MS * 104UL / 100)
      : timing.targetMs;
  // 예상 각도로 출발선과 유턴 도중의 90도 가지를 건너뛴다. 최종 정렬에는 A1이 필요하다.
  const uint16_t degrees = uTurn ? 180 : 90;
  const uint16_t gapAfter = uTurn ? target * 2 / 3 : target / 6;
  const bool learned = timing.count >= 2;
  const uint16_t acceptDeg = uTurn ? (learned ? 155 : 145) : (learned ? 70 : 55);
  const uint16_t acceptAfter = uint32_t(target) * acceptDeg / degrees;
  // 미로의 90도 회전은 돌아온 길(180도)을 후보로 삼지 않는다.
  const uint16_t timeout = uint32_t(target) * (uTurn ? 230 : mazeCorner ? 120 : 135) / degrees;
  // C가 회전 반경 160 mm에서 폭 50 mm를 통과하는 각도는 약 18도(폭 / 반경 × 57.3)다.
  const uint16_t tapeMs = uint32_t(target) * TAPE_WIDTH_MM * 57 / (uint32_t(degrees) * LINE_CENTER_AHEAD_MM);
  const uint16_t initial = initialTurnMs(kind, TURN_90_MS);
  const uint32_t start = motionTime();
  bool cleared = false, onTarget = false;
  // 절대 시각은 32비트, 한 번의 회전 안에서만 쓰는 수 초 이내의 경과 시간은 16비트.
  uint16_t hitAt = 0, lastHitAt = 0, halfWidthMs = 0, sideAt = 0;
  for (;;) {
    if (!serviceMotion()) { stop(); return false; }
    const uint16_t elapsed = motionTime() - start;
    if (elapsed >= timeout) {
      // 일반 회전은 한도 안에 선의 중앙까지 도달한 것으로 보일 때만 뒤쪽 가장자리를 확인한다.
      const bool finishTape = onTarget && hitAt + tapeMs / 2 <= timeout && elapsed - timeout < tapeMs;
      if (!finishTape) {
        stop();
        if (mazeCorner) *recenterMs = direction * (int16_t(target) - int16_t(elapsed));
        return false;
      }
    }
    const LineReading line = readLine();
    const bool center = line.mask & CENTER;
    if (!center && elapsed >= gapAfter) cleared = true;
    // 인정 시점보다 먼저 테이프에 진입해도 실제 앞쪽 가장자리를 기록한다.
    if (cleared && center) {
      if (!onTarget) hitAt = elapsed;
      onTarget = true;
      lastHitAt = elapsed;
    } else if (onTarget && elapsed - lastHitAt > TURN_DROPOUT_MS) {
      // 짧은 흰색 잡음은 넘기고 실제 검정 구간만 폭에 포함한다.
      const uint16_t width = lastHitAt - hitAt;
      if (lastHitAt >= acceptAfter + CENTER_STABLE_MS && width >= CENTER_STABLE_MS &&
          (!mazeCorner || hitAt + width / 2 <= timeout)) {
        halfWidthMs = width / 2;
        break;
      }
      onTarget = false;
    }
    int power = spin;
    if (gridCorner) {
      // 8 ms마다 PWM을 1씩 올린다. 급출발로 한쪽만 먼저 미끄러지는 현상을 줄인다.
      if (elapsed < (SPIN_PWM - GRID_PIVOT_PWM) * 8)
        power = direction * int(GRID_PIVOT_PWM + elapsed / 8);
      // 정상 통과 예상 시각이 지난 뒤에 회전 방향의 센서만 선을 연속으로 본 경우.
      // 반대쪽 센서, 순간 잡음, 흰 바닥만으로는 회전 한도를 늘리지 않는다.
      if (cleared && !onTarget && elapsed >= GRID_LOCK_AFTER_MS && elapsed >= target + tapeMs / 2 &&
          line.mask == (direction > 0 ? RIGHT : LEFT)) {
        if (!sideAt) sideAt = elapsed;
        if (elapsed - sideAt >= CORNER_SIDE_MS)
          return lockGridTurn(direction, timeout - elapsed + GRID_PIVOT_EXTRA_MS);
      } else sideAt = 0;
    }
    const __FlashStringHelper *phase = uTurn ? F("U180") : (direction < 0 ? F("L90") : F("R90"));
    drive(power, -power, 0, phase, &line);
  }
  stop();
  const uint32_t reverseStart = motionTime();
  const uint16_t forwardMs = reverseStart - start;
  // 중앙 정렬 도중 선이 사라져도 출발한 방향(0도)까지 되돌리지 않는다.
  const uint16_t reverseLimit = mazeCorner ? forwardMs - target / 2 : TURN_90_MS;
  const SearchResult result = alignTurn(-spin, halfWidthMs, TURN_DROPOUT_MS, reverseLimit);
  if (result == FOUND) {
    if (gridCorner && checkStoppedCenter() != FOUND) return false;
    history[kind].record(hitAt + halfWidthMs, initial, timing.targetMs);
    if (mazeCorner && kind == LEFT_90) lastMazeLeftMs = hitAt + halfWidthMs;
    return true;
  }
  if (mazeCorner && result != INTERRUPTED) {
    const uint32_t backMs = motionTime() - reverseStart;
    *recenterMs = direction * (int16_t(target) - int16_t(forwardMs) + int16_t(backMs));
  }
  return false;
}

bool recoverTurn(int16_t recenterMs, bool uTurn) {
  // 직전 회전과 같은 출력으로 목표 방향까지 한 번만 복귀한다.
  const uint32_t start = motionTime();
  const int power = uTurn ? UTURN_PWM : SPIN_PWM;
  const int spin = recenterMs > 0 ? power : -power;
  bool waitForWhite = true;
  while (motionTime() - start < uint16_t(abs(recenterMs))) {
    if (!permitted(false)) return false;
    const LineReading line = readLine();
    if (!(line.mask & CENTER)) waitForWhite = false;
    drive(spin, -spin, 0, F("FIND"), &line);
  }
  stop();
  // 목표 방향을 0으로 두고 양쪽을 훑는다. 각 왕복의 오차가 누적되지 않도록
  // 매번 실제 구동 시간을 더하고 빼며, 최대 폭에서는 같은 범위를 계속 반복한다.
  uint8_t degrees = TURN_SEARCH_STEP_DEG;
  int16_t edge = uint32_t(TURN_90_MS) * degrees / 90;
  constexpr int16_t branchMs = uint32_t(TURN_90_MS) * 30 / 90;
  constexpr int16_t halfTapeMs = uint32_t(TURN_90_MS) * TAPE_WIDTH_MM * 57 / (180UL * LINE_CENTER_AHEAD_MM);
  int16_t offset = 0;
  int8_t direction = 1;
  uint32_t previous = motionTime(), hitAt = 0;
  bool hit = false;
  for (;;) {
    if (!permitted(false)) return false;
    const uint32_t now = motionTime();
    offset += direction * int16_t(now - previous);
    previous = now;
    const LineReading line = readLine();
    if (!(line.mask & CENTER)) {
      waitForWhite = false;
      hit = false;
    } else if (!hit && uTurn && rejectedFirstUBranch &&
               abs(abs(offset + direction * halfTapeMs) - branchMs) <= halfTapeMs) {
      // 앞서 잘못된 가지를 감지했다면 150°·210° 부근의 검정은 다시 채택하지 않는다.
      // 검정 진입점에서 회전 방향으로 반 폭을 더해 중심을 추정하고 다음 흰색까지 기다린다.
      waitForWhite = true;
    } else if (!waitForWhite) {
      if (!hit) hitAt = now;
      hit = true;
      if (now - hitAt >= CENTER_STABLE_MS) {
        stop();
        const SearchResult result = checkStoppedCenter();
        if (result == FOUND) return true;
        if (result == INTERRUPTED) return false;
        hit = false;
        previous = motionTime();  // 정지 확인 시간은 회전량에서 제외
        continue;
      }
    }
    if (direction > 0 && offset >= edge) {
      direction = -1;
    } else if (direction < 0 && offset <= -edge) {
      direction = 1;
      const int next = degrees + TURN_SEARCH_STEP_DEG;
      degrees = next < TURN_SEARCH_MAX_DEG ? next : TURN_SEARCH_MAX_DEG;
      edge = uint32_t(TURN_90_MS) * degrees / 90;
    }
    drive(direction * SPIN_PWM, -direction * SPIN_PWM, 0, F("FIND"), &line);
  }
}

bool park() {
  if (!permitted(true)) return false;
  uint32_t start = motionTime();
  uint8_t remaining = PARK_RECOVERIES;
  int lastCorrection = 0;
  do {
    const uint16_t elapsed = motionTime() - start;
    if (elapsed >= PARK_DRIVE_MS) { stop(); return true; }
    const LineReading line = readLine();
    if (line.mask) {
      if (line.mask & SIDES) lastCorrection = lineError(line);
      track(line);
    } else if (PARK_DRIVE_MS - elapsed <= PARK_END_MS) {
      drive(DRIVE_PWM, DRIVE_PWM, 0, F("PARK"), &line);
    } else {
      // 주차선 끝에 도달하기 전의 m=0은 우선 정차해서 재확인한다.
      stop();
      if (driveLogger) driveLogger(F("PARK_GAP"), &line, 0, 0);
      if (!remaining) return false;
      --remaining;
      const SearchResult still = checkStoppedCenter();
      if (still == INTERRUPTED) return false;
      if (still == NO_LINE) {
        if (findLostLine(lastCorrection, PARK_SEARCH_DEG, true) != FOUND ||
            checkStoppedCenter() != FOUND) return false;
      }
      // 방향이 바뀌었을 수 있으므로 전방을 새로 확인하고 남은 전진 시간만 채운다.
      Survey::prepareGuard();
      if (!permitted(true)) return false;
      start = motionTime() - elapsed;
    }
  } while (permitted(true));
  return false;
}
}
