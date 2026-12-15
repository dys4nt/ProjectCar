#include "Motion.h"

// 메인 스케치의 정지/재개, 일시정지를 제외한 시계, 주행 중 근거리 감시.
bool serviceMotion();
uint32_t motionTime();
bool pathClear();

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
  if (phase && driveLogger) driveLogger(phase, line, left, right);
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
  drive(DRIVE_PWM - correction, DRIVE_PWM + correction);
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
  uint32_t firstAt = 0, mixedAt = 0;
  int centerPeak = 0, rightPeak = 0;
  bool fromCenter = false, mixed = false, strong = false, sawCenter = false;

  bool crossingLeftGap() const {
    return LEFT_HAS_GAP && sides == LEFT && !sawCenter;
  }

  void observe(const LineReading &line) {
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
    const uint16_t confirmMs = initialBranch ? CORNER_SIDE_MS :
                               (arms == RIGHT ? MAZE_RIGHT_BRANCH_MS : MAZE_BRANCH_MS);
    if (!strong || mixedAt - firstAt > MAZE_BRANCH_LEAD_MS || now - mixedAt < confirmMs)
      return false;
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
  const uint32_t swing = uint32_t(TURN_90_MS) * degrees / 90;
  uint32_t hitAt = 0;
  bool hit = false;
  for (uint8_t leg = 0; leg < 3; ++leg) {
    const int spin = leg == 1 ? -firstSpin : firstSpin;
    const uint32_t duration = leg == 1 ? swing * 2 : swing;
    const uint32_t start = motionTime();
    for (;;) {
      if (!permitted(guard)) return INTERRUPTED;
      const uint32_t now = motionTime();
      const LineReading line = readLine();
      if (!(line.mask & CENTER)) {
        waitForWhite = false;
        hit = false;
      } else if (!waitForWhite) {
        if (!hit) hitAt = now;
        hit = true;
        if (now - hitAt >= CENTER_STABLE_MS) { stop(); return FOUND; }
      }
      if (now - start >= duration) break;
      drive(spin, -spin, 0, F("FIND"), &line);
      delay(2);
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
SearchResult alignTurn(int spin, uint32_t halfWidthMs, uint16_t dropout, uint32_t limit) {
  const uint32_t start = motionTime();
  bool hit = false;
  uint32_t firstHit = 0, lastHit = 0;
  for (;;) {
    if (!serviceMotion()) { stop(); return INTERRUPTED; }
    const uint32_t elapsed = motionTime() - start;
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
    delay(2);
  }
  stop();
  return NO_LINE;
}

Arrival centerJunction(uint32_t firstSideAt, uint8_t seenSides, bool requireCross, bool guard,
                       bool timingTape = true) {
  // 가지 판정 전까지 MAZE_EDGE_PWM으로 온 거리를 DRIVE_PWM 기준 시간으로 환산한다.
  const uint32_t leadMs = requireCross ? 0 :
      (motionTime() - firstSideAt) * (MAZE_EDGE_PWM - DRIVE_PWM) / DRIVE_PWM;
  uint32_t centerSince = 0, lastCenter = firstSideAt;
  uint32_t lastArmMs = 0, alignMs = AXLE_ALIGN_MS;
  uint32_t lastTapeAt = firstSideAt, lastSideAt = firstSideAt;
  bool centerSeen = false;
  bool throughLine = false;
  for (;;) {
    if (!permitted(guard)) return FAILED;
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
    if (travelMs >= alignMs || (tee && travelMs + MAZE_T_EARLY_MS >= alignMs)) {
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
        if (tee && straightExit && travelMs < alignMs) {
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
    const int correction = steer ? line.mazeCorrection() : 0;
    drive(DRIVE_PWM - correction, DRIVE_PWM + correction, requireCross ? 0 : MAZE_MIN_PWM,
          tee ? F("TEE") : F("JCT"), &line);
    delay(2);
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
    delay(2);
  }
  return false;
}

Arrival followToNode(bool deadEnds, bool guard, bool afterStraight) {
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
    if (afterStraight && !tracked && sides && (line.mask & CENTER)) {
      maze.initialBranch = line.mask;
      maze.centerPeak = line.contrast(1);
    }
    maze.observe(line);
    if (line.mask & CENTER) {
      tracked = true;
      lastCenter = now;
    }
    bool rollStraight = false;
    // 미로를 직진으로 통과하면 전방 160 mm의 센서가 이미 다음 분기에 걸릴 수 있다.
    // 출발·회전 직후에는 직전 가지를 다시 세지 않도록 대기한다.
    const bool departed = tracked && ((deadEnds && afterStraight) || now - start >= DEPART_MS);
    if (departed && deadEnds) {
      if (maze.confirmed(line, now, lastCenter, blank, blankAt))
        return centerJunction(maze.firstAt, maze.sides, false, guard, !maze.initialBranch);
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
        lastCorrection = line.mazeCorrection();
        const bool correcting = sides || abs(lastCorrection) > MAZE_STRAIGHT_LIMIT;
        const int speed = correcting ? MAZE_EDGE_PWM : MAZE_DRIVE_PWM;
        drive(speed - lastCorrection, speed + lastCorrection, MAZE_MIN_PWM,
              correcting ? F("FIX") : nullptr, &line);
      } else if (rollStraight) drive(DRIVE_PWM, DRIVE_PWM);
      else track(line);
    } else {
      if (!blank) blankAt = now;
      blank = true;
      if (now - blankAt >= END_CONFIRM_MS && !maze.crossingLeftGap()) {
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
    delay(2);
  }
}

bool advanceBeforeLeft() {
  // 교차로 판정이 끝난 뒤에는 흰 바닥에서도 직진한다. 정지·암막 대기 시간은 제외한다.
  const uint32_t start = motionTime();
  while (motionTime() - start < MAZE_LEFT_ADVANCE_MS) {
    if (!permitted(false)) return false;
    drive(DRIVE_PWM, DRIVE_PWM, MAZE_MIN_PWM, F("ADV"));
    delay(2);
  }
  stop();
  return true;
}

bool turn(int8_t quarters, bool mazeEnd) {
  stop();
  if (!serviceMotion()) return false;
  if (quarters == 0) return true;
  if (quarters != 1 && quarters != -1 && quarters != 2) return false;
  const bool uTurn = quarters == 2;
  bool seekingBack = mazeEnd && uTurn;
  const int direction = quarters < 0 ? -1 : 1;
  int spin = direction * (seekingBack ? UTURN_PWM : SPIN_PWM);
  const uint8_t leading = spin > 0 ? RIGHT : LEFT;
  const uint8_t trailing = spin > 0 ? LEFT : RIGHT;
  const TurnKind kind = uTurn ? (mazeEnd ? MAZE_180 : GRID_180)
                              : (direction < 0 ? LEFT_90 : RIGHT_90);
  const TurnStats timing = turnStats(kind);
  const uint32_t target = timing.targetMs;
  // 예상 각도로 출발선과 유턴 도중의 90도 가지를 건너뛴다. 최종 정렬에는 A1이 필요하다.
  const uint16_t degrees = uTurn ? 180 : 90;
  const uint32_t gapAfter = target * (uTurn ? 120 : 15) / degrees;
  const bool learned = timing.count >= 2;
  const uint16_t acceptDeg = uTurn ? (learned ? 155 : 145) : (learned ? 70 : 55);
  const uint32_t acceptAfter = target * acceptDeg / degrees;
  const uint32_t timeout = target * (uTurn ? 230 : 135) / degrees;
  // C가 회전 반경 160 mm에서 폭 50 mm를 통과하는 각도는 약 18도(폭 / 반경 × 57.3)다.
  const uint32_t tapeMs = target * TAPE_WIDTH_MM * 57 / (uint32_t(degrees) * LINE_CENTER_AHEAD_MM);
  // ㄱ자에서 유턴으로 전환하면 처음 90도 방향의 기록을 기준으로 삼는다.
  const uint16_t initial = initialTurnMs(kind, TURN_90_MS);
  const uint32_t basis = uTurn ? 2UL * TURN_90_MS : TURN_90_MS;
  const uint32_t backAcceptAfter = target * UTURN_MIN_MS / basis;
  const uint32_t earlyMargin = target > initial ? (target - initial) * UTURN_MIN_MS / (3 * basis) : 0;
  const uint32_t start = motionTime();
  bool cleared = false, onTarget = false;
  uint32_t leadingAt = 0;
  uint32_t hitAt = 0, lastHitAt = 0, halfWidthMs = 0;
  for (;;) {
    if (!serviceMotion()) { stop(); return false; }
    const uint32_t elapsed = motionTime() - start;
    if (!seekingBack && elapsed >= timeout) {
      // 일반 회전은 한도 안에 선의 중앙까지 도달한 것으로 보일 때만 뒤쪽 가장자리를 확인한다.
      const bool finishTape = onTarget && hitAt + tapeMs / 2 <= timeout && elapsed - timeout < tapeMs;
      if ((!mazeEnd && !finishTape) || elapsed - timeout >= UTURN_EDGE_GRACE_MS) {
        stop();
        return false;
      }
      // 막다른 길을 ㄱ자로 오인했다면 같은 방향으로 유턴을 이어간다.
      if (!onTarget) {
        seekingBack = true;
        spin = direction * UTURN_PWM;
        cleared = false;
      }
    }
    // 한도 직전 중앙 또는 회전 방향 쪽 센서가 선에 닿았다면 가장자리까지 확인한다.
    const bool recentSide = leadingAt && elapsed - leadingAt <= UTURN_EDGE_GRACE_MS;
    if (seekingBack && elapsed >= UTURN_TIMEOUT_MS &&
        ((!onTarget && !recentSide) || elapsed - UTURN_TIMEOUT_MS >= UTURN_EDGE_GRACE_MS)) {
      stop();
      return false;
    }
    const LineReading line = readLine();
    const uint8_t mask = line.mask;
    const bool center = mask & CENTER;
    if (!center && elapsed >= gapAfter) cleared = true;
    const uint16_t dropout = seekingBack ? UTURN_DROPOUT_MS : TURN_DROPOUT_MS;
    // 인정 시점보다 먼저 테이프에 진입해도 실제 앞쪽 가장자리를 기록한다.
    if (cleared && center) {
      if (!onTarget) hitAt = elapsed;
      onTarget = true;
      lastHitAt = elapsed;
    } else if (onTarget && elapsed - lastHitAt > dropout) {
      // 짧은 흰색 잡음은 넘기고 실제 검정 구간만 폭에 포함한다.
      const uint32_t width = lastHitAt - hitAt;
      uint32_t earliest = seekingBack ? backAcceptAfter : acceptAfter;
      // 차가 다시 빨라져도 정상 폭에 가까운 선은 놓치지 않도록 지연 보정의 1/3을 허용한다.
      if (seekingBack && 4 * width >= 3 * tapeMs) earliest -= earlyMargin;
      if (lastHitAt >= earliest + CENTER_STABLE_MS && width >= CENTER_STABLE_MS) {
        halfWidthMs = width / 2;
        break;
      }
      onTarget = false;
    }
    if (seekingBack && cleared && !onTarget && !center) {
      // 시계 방향이면 오른쪽 → 중앙 → 왼쪽 순서다. 중앙을 건너뛴 경우에만 되짚는다.
      if (mask == leading) leadingAt = elapsed;
      if (recentSide && mask == trailing && elapsed >= backAcceptAfter) {
        halfWidthMs = 2 * CENTER_STABLE_MS;
        break;
      }
    }
    const __FlashStringHelper *phase = (uTurn || seekingBack) ? F("U180") :
                                         (direction < 0 ? F("L90") : F("R90"));
    drive(spin, -spin, 0, phase, &line);
    delay(2);
  }
  stop();
  const uint32_t reverseStart = motionTime();
  const uint32_t reverseLimit = seekingBack ? 400UL + halfWidthMs : TURN_90_MS;
  const uint16_t dropout = seekingBack ? UTURN_DROPOUT_MS : TURN_DROPOUT_MS;
  const SearchResult result = alignTurn(-spin, halfWidthMs, dropout, reverseLimit);
  if (result == FOUND) {
    // 되돌아온 시간은 제외한다. 측면 신호만 있거나 두 출력이 섞인 유턴은 학습하지 않는다.
    if (onTarget && (!seekingBack || uTurn)) {
      history[kind].record(hitAt + halfWidthMs, initial, timing.targetMs);
    }
    return true;
  }
  if (!seekingBack || result == INTERRUPTED) return false;

  // 유턴 정렬에서만 신호를 놓친 경우, 방금 되돌린 범위를 원래 방향으로 한 번 더 훑는다.
  const uint32_t retryMs = motionTime() - reverseStart;
  return alignTurn(spin, halfWidthMs, dropout, retryMs) == FOUND;
}

bool recoverTurn() {
  // A1이 검정에 고정된 경우를 걸러내기 위해 흰색 이후 다시 잡힌 검정만 인정한다.
  bool waitForWhite = true;
  for (uint8_t attempt = 0; attempt < TURN_SEARCH_TRIES; ++attempt) {
    const uint8_t degrees = (attempt + 1) * TURN_SEARCH_STEP_DEG;
    const SearchResult result = sweepForLine(SPIN_PWM, degrees, false, waitForWhite);
    if (result == FOUND) return true;
    if (result == INTERRUPTED) return false;
  }
  stop();
  return false;
}

bool park() {
  const uint32_t start = motionTime();
  bool foundTape = false;
  for (;;) {
    if (!permitted(true)) return false;
    const uint32_t elapsed = motionTime() - start;
    if (elapsed >= PARK_DRIVE_MS) { stop(); return foundTape; }
    const LineReading line = readLine();
    if (line.mask) {
      foundTape = true;
      track(line);
    } else if (foundTape && PARK_DRIVE_MS - elapsed <= PARK_END_MS) {
      drive(DRIVE_PWM, DRIVE_PWM);
    } else {
      stop();
      return false;
    }
    delay(2);
  }
}
}
