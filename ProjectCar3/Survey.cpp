#include "Survey.h"
#include "Grid.h"
#include "Motion.h"

extern bool serviceMotion();
extern void trip(const __FlashStringHelper *reason);
extern uint32_t motionTime();
extern uint32_t pausedMs;
extern void gridEvent(const __FlashStringHelper *label, uint8_t node, uint8_t dir, int16_t value);

bool Survey::blockedAhead = false;
int16_t Survey::frontCm = -2, Survey::rightCm = -2;

namespace {
// At this range the echo is well beyond both map decision thresholds.
constexpr uint16_t MAX_ECHO_US = 9000;
constexpr uint16_t RISE_TIMEOUT_US = 2500;
constexpr uint32_t PING_GAP_US = 65000;
constexpr int16_t SENSOR_FAULT = -1;
constexpr int16_t OUT_OF_RANGE = 0;
enum Sensor : uint8_t { FRONT, RIGHT };
constexpr Sensor sensors[] = {FRONT, RIGHT};
constexpr uint8_t echoPins[] = {Survey::FRONT_ECHO_PIN, Survey::RIGHT_ECHO_PIN};
constexpr uint8_t FRONT_ONLY = 1U << FRONT, BOTH = FRONT_ONLY | (1U << RIGHT);
uint32_t lastPingUs;
uint8_t badGuardReadings;
bool guardNeedsReading;

bool pingDue() {
  const uint32_t now = micros();
  return now - lastPingUs >= PING_GAP_US;
}

bool waitForPing() {
  do {
    if (!serviceMotion()) return false;
    if (pingDue()) return true;
    delay(1);
  } while (true);
}

struct Ranges {
  int16_t cm[2] = {SENSOR_FAULT, SENSOR_FAULT};
};

Ranges ping(uint8_t pending) {
  const uint8_t requested = pending;
  Ranges ranges;
  uint8_t risingSeen = 0;
  uint32_t riseUs[2];
  for (Sensor sensor : sensors) {
    if (digitalRead(echoPins[sensor]) == HIGH) bitClear(pending, sensor);
  }
  digitalWrite(Survey::TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(Survey::TRIG_PIN, LOW);
  lastPingUs = micros();  // Start the full quiet interval at the trigger's falling edge.

  // Pulses can overlap or finish in either order. Poll each active channel
  // until its own falling edge, missing-rise timeout, or range limit.
  while (pending) {
    const uint32_t now = micros();
    for (Sensor sensor : sensors) {
      if (!bitRead(pending, sensor)) continue;
      const bool high = digitalRead(echoPins[sensor]) == HIGH;
      if (!bitRead(risingSeen, sensor)) {
        if (now - lastPingUs >= RISE_TIMEOUT_US) {
          bitClear(pending, sensor);
        } else if (high) {
          riseUs[sensor] = now;
          bitSet(risingSeen, sensor);
        }
      } else {
        const uint32_t width = now - riseUs[sensor];
        if (width >= MAX_ECHO_US) {
          ranges.cm[sensor] = OUT_OF_RANGE;
        } else if (!high) {
          const uint16_t cm = (width + 29UL) / 58UL;
          ranges.cm[sensor] = cm ? cm : 1;
        } else {
          continue;
        }
        bitClear(pending, sensor);
      }
    }
  }
  Survey::frontCm = bitRead(requested, FRONT) ? ranges.cm[FRONT] : -2;
  Survey::rightCm = bitRead(requested, RIGHT) ? ranges.cm[RIGHT] : -2;
  return ranges;
}

enum Reading : uint8_t { PRESENT, ABSENT, UNCERTAIN, NO_REPLY, CANCELLED };

struct Samples {
  uint8_t sorted[5];
  uint8_t count = 0;

  void add(int16_t cm) {
    if (cm == SENSOR_FAULT || count == 5) return;
    const uint8_t value = cm == OUT_OF_RANGE ? 255 : cm;
    uint8_t i = count;
    while (i && sorted[i - 1] > value) {
      sorted[i] = sorted[i - 1];
      --i;
    }
    sorted[i] = value;
    ++count;
  }

  int16_t median() const {
    if (count < 3) return SENSOR_FAULT;
    const uint8_t cm = sorted[count / 2];
    return cm == 255 ? OUT_OF_RANGE : cm;
  }

  // 센서가 교차로 중심을 지나기 전후에 받은 값 중 가까운 반사음 3개가 일치해야 한다.
  // 먼 거리나 무응답만으로 빈자리 또는 열린 도로를 확정하지 않는다.
  bool nearSide(uint8_t cutoff) const {
    for (uint8_t i = 2; i < count; ++i) {
      if (sorted[i] <= cutoff - Survey::UNCERTAINTY_CM && sorted[i - 2] >= 2 &&
          sorted[i] - sorted[i - 2] <= Survey::RIGHT_SPREAD_CM) return true;
    }
    return false;
  }

  Reading classify(uint8_t cutoff) const {
    if (count < 3) return NO_REPLY;
    // With five valid samples, one outlier is allowed at either end.
    const uint8_t discard = count == 5 ? 1 : 0;
    const uint8_t median = sorted[count / 2];
    if (median < cutoff && sorted[count - 1 - discard] <= cutoff - Survey::UNCERTAINTY_CM)
      return PRESENT;
    if (median > cutoff && sorted[discard] >= cutoff + Survey::UNCERTAINTY_CM)
      return ABSENT;
    return UNCERTAIN;
  }
};

Samples crossing;
bool watchRight;

void sampleRight(const Ranges &ranges) {
  // 공통 트리거에서 양쪽 거리가 거의 같으면 같은 반사음일 수 있다.
  // 옆 표본만 제외하며 전방 제동에는 항상 원래 측정값을 사용한다.
  const int16_t front = ranges.cm[FRONT], side = ranges.cm[RIGHT];
  if (front >= 0 && (!front || abs(front - side) > Survey::ECHO_MATCH_CM))
    crossing.add(side);
}

// 정차 후 정면에서만 쓰는 판정. 애매하거나 응답이 모자라면 한 번 더 측정한다.
Reading measureFront(uint8_t cutoff) {
  Reading result = NO_REPLY;
  for (uint8_t attempt = 0; attempt < 2; ++attempt) {
    Samples samples;
    for (uint8_t i = 0; i < 5; ++i) {
      if (!waitForPing()) return CANCELLED;
      samples.add(ping(FRONT_ONLY).cm[FRONT]);
    }
    Survey::frontCm = samples.median();
    result = samples.classify(cutoff);
    if (result == PRESENT || result == ABSENT) break;
  }
  return result;
}

struct Rover {
  uint8_t node = 2;     // TR
  uint8_t heading = 3;  // west
  uint8_t openRoads = 0;
  uint8_t visited = 0;

  bool face(uint8_t dir) {
    const uint8_t clockwise = (dir + 4 - heading) % 4;
    if (clockwise && !Motion::turn(clockwise == 3 ? -1 : clockwise)) {
      // 회전 실패 시 지도 방향을 유지하고 출발을 막는다. 취소 시에는 최초 사유가 남는다.
      trip(F("Grid no release"));
      return false;
    }
    heading = dir;
    return true;
  }

  // 오른쪽에서 확정 가능한 것은 가까운 벽과 물체뿐이다. 나머지는 정면에서 판정한다.
  bool inspect(uint8_t dir, bool side, uint8_t &blocked, uint8_t &objects) {
    const uint8_t road = Grid::road(node, dir);
    const int8_t site = Grid::target(node, dir);
    const int8_t value = road ? road : -1 - site;
    Reading result = PRESENT;
    if (side) {
      Survey::rightCm = crossing.median();
      if (!crossing.nearSide(road ? Survey::RIGHT_WALL_CM : Survey::RIGHT_OBJECT_CM)) {
        gridEvent(F("R_CHECK"), node, dir, value);
        return true;
      }
    } else {
      if (!face(dir)) return false;
      bool verifyWall = road && Grid::bitCount(blocked) >= 2;
      for (;;) {
        result = measureFront(road ? Survey::FRONT_WALL_CM : Survey::FRONT_OBJECT_CM);
        if (result == CANCELLED) return false;
        if (result == NO_REPLY) break;
        // 회전 직후에는 C가 보였어도 초음파 5회를 읽는 동안 밀릴 수 있다.
        // 방향이 어긋난 거리로 지도나 다음 회전의 기준을 갱신하지 않는다.
        if (!(Motion::lineMask() & 2)) {
          if (!Motion::recenterGrid()) return false;
        } else if (verifyWall && result == PRESENT) {
          // 세 번째 벽은 정면에서 다시 확인한다. 두 번 감지되면 진입하지 않는다.
          gridEvent(F("RECHECK"), node, dir, value);
          verifyWall = false;
        } else break;
      }
      if (result == NO_REPLY || result == UNCERTAIN) {
        gridEvent(F("CHECK"), node, dir, value);
        trip(result == NO_REPLY ? F("Front no reply") : F("Front uncertain"));
        return false;
      }
    }
    if (road) {
      if (result == PRESENT) bitSet(blocked, road - 1);
      else bitSet(openRoads, road - 1);
      gridEvent(result == PRESENT ? F("WALL") : F("OPEN"), node, dir, value);
    } else {
      if (result == PRESENT) bitSet(objects, site);
      gridEvent(result == PRESENT ? F("OBJECT") : F("EMPTY"), node, dir, value);
    }
    return true;
  }

  bool scan(uint8_t &blocked, uint8_t &objects) {
    // 진입 직후의 우측 한 방향에만 이동 중 측정값을 쓴다. 처음 보는 교차로의 뒤는
    // 방금 지나온 길 또는 Start다. 양옆에 물체와 도로가 있으면 출발 가능한 도로를 마지막에 본다.
    const uint8_t right = (heading + 1) & 3;
    const uint8_t first = Grid::road(node, right) ? right ^ 2 : right;
    const uint8_t dirs[] = {right, heading, first, uint8_t(first ^ 2)};
    for (uint8_t i = 0; i < 4; ++i) {
      const uint8_t dir = dirs[i], road = Grid::road(node, dir);
      if (road) {
        if (bitRead(openRoads | blocked, road - 1) || Grid::bitCount(blocked) >= 2) continue;
      } else {
        const int8_t site = Grid::target(node, dir);
        if (site < 0 || bitRead(objects, site) || Grid::bitCount(objects) >= 4) continue;
      }
      if (!inspect(dir, i == 0, blocked, objects)) return false;
    }
    bitSet(visited, node);
    return true;
  }

  // 물체가 다 확인됐으면 미확인 도로에 닿는 교차로만 남긴다.
  uint8_t goals(uint8_t blocked, uint8_t objects) const {
    if (Grid::bitCount(objects) < 4) return ~visited;
    uint8_t targets = 0;
    for (uint8_t n = 0; n < 6; ++n) {
      for (uint8_t dir = 0; dir < 4; ++dir) {
        const uint8_t road = Grid::road(n, dir);
        if (road && !bitRead(openRoads | blocked, road - 1)) bitSet(targets, n);
      }
    }
    return targets & ~visited;
  }

  void blockExit(uint8_t &blocked) {
    const uint8_t road = Grid::road(node, heading);
    if (!road) return;  // 외곽의 물체 위치는 다음 스캔에서 판정
    bitClear(openRoads, road - 1);
    bitSet(blocked, road - 1);
    gridEvent(F("REPLAN"), node, heading, road);
  }

  __attribute__((noinline)) bool arrive(uint8_t &blocked, uint8_t &objects) {
    gridEvent(F("AT"), node, heading, 0);
    if (!Survey::blockedAhead) return true;
    // 탐색 중 비스듬히 본 가까운 물체를 정면 도로의 벽으로 저장하지 않는다.
    // 외곽은 이어지는 scan에서 해당 위치를 검사한다.
    const uint8_t road = Grid::road(node, heading);
    if (!road) return true;
    if (!inspect(heading, false, blocked, objects)) return false;
    if (bitRead(blocked, road - 1)) blockExit(blocked);
    return true;
  }

  bool drive(uint8_t dir, uint8_t &blocked, uint8_t &objects) {
    const uint8_t road = Grid::road(node, dir);
    // 최단 경로에 미확인 도로가 있으면 그 도로만 정면 확인한다. 막혔으면 출발 전 재계획한다.
    if (!bitRead(openRoads, road - 1)) {
      if (!inspect(dir, false, blocked, objects)) return false;
      if (bitRead(blocked, road - 1)) return true;
    }
    gridEvent(F("GO"), node, dir, road);
    if (!face(dir)) return false;
    Survey::prepareGuard();
    const Motion::Arrival result = Motion::followToNode(false, true);
    if (result == Motion::JUNCTION) {
      // 십자를 이미 통과했으면 장애물은 방금 온 도로가 아니라 새 교차로 정면에 있다.
      node = Grid::neighbor(node, dir);
      return arrive(blocked, objects);
    }
    if (!Survey::blockedAhead || !guardNeedsReading) {
      // 교차로 사이에서 멈춘 경우에는 지도 위치를 임의로 바꾸지 않는다.
      if (Survey::blockedAhead) trip(F("Road obstacle"));
      else if (Motion::leftExit && Motion::rightExit && !Motion::straightExit)
        trip(F("Grid line lost"));
      return false;
    }
    // 첫 바퀴 구동 전 차단된 경우에는 기존 교차로에서 다른 길을 선택한다.
    blockExit(blocked);
    return true;
  }
};
}  // namespace

void Survey::begin() {
  digitalWrite(TRIG_PIN, LOW);
  pinMode(TRIG_PIN, OUTPUT);
  for (Sensor sensor : sensors) pinMode(echoPins[sensor], INPUT);
  lastPingUs = micros() - PING_GAP_US;
  prepareGuard();
}

void Survey::watchCrossing(uint16_t travelMs, bool guarded, bool centered) {
  // 교차선이 감지되면 110mm 앞에 달린 옆 센서는 약 50mm 더 전진한 시점에 교점에 닿는다.
  static_assert(RIGHT_FORWARD_MM < Motion::LINE_CENTER_AHEAD_MM, "Check right sensor offset");
  constexpr uint16_t center = uint32_t(Motion::AXLE_ALIGN_MS) *
      (Motion::LINE_CENTER_AHEAD_MM - RIGHT_FORWARD_MM) / Motion::LINE_CENTER_AHEAD_MM;
  watchRight = centered && travelMs + RIGHT_WINDOW_MS >= center && travelMs <= center + RIGHT_WINDOW_MS;
  // 구간 2에서 들어오는 첫 교차로는 전방 주행 감시가 아직 시작되지 않았다.
  if (!guarded && watchRight && pingDue()) sampleRight(ping(BOTH));
}

void Survey::prepareGuard() {
  crossing.count = 0;
  watchRight = false;
  blockedAhead = false;
  guardNeedsReading = true;
  badGuardReadings = 0;
}

void Survey::readRanges(int16_t &frontCm, int16_t &rightCm) {
  // Called from the idle command parser. Do not re-enter that parser while
  // waiting for sound from the previous trigger to dissipate.
  while (!pingDue()) delay(1);
  const Ranges ranges = ping(BOTH);
  frontCm = ranges.cm[FRONT];
  rightCm = ranges.cm[RIGHT];
  guardNeedsReading = true;
}

bool pathClear() {
  Survey::blockedAhead = false;
  if (guardNeedsReading) {
    // A recent side or stationary echo may belong to a different direction.
    // Take a fresh forward reading before the first motor command after a turn.
    if (!waitForPing()) return false;
  } else if (!pingDue()) {
    return true;
  }
  const Ranges ranges = ping(watchRight ? BOTH : FRONT_ONLY);
  if (watchRight) sampleRight(ranges);
  int16_t echo = ranges.cm[FRONT];
  if (guardNeedsReading && echo == SENSOR_FAULT) {
    if (!waitForPing()) return false;
    echo = ping(FRONT_ONLY).cm[FRONT];
  }
  if (echo == SENSOR_FAULT) {
    if (!guardNeedsReading && ++badGuardReadings < 2) return true;
    trip(F("Check front echo"));
    return false;
  }
  badGuardReadings = 0;
  if (echo > 0 && echo <= Survey::BRAKE_CM) {
    Motion::stop();
    const uint32_t stopped = motionTime();
    gridEvent(F("BRAKE"), 255, 0, echo);
    uint8_t nearCount = 0, farCount = 0;
    for (uint8_t i = 0; i < 2 * Survey::CONFIRM_PINGS; ++i) {
      if (!waitForPing()) return false;
      const int16_t cm = ping(FRONT_ONLY).cm[FRONT];
      if (cm < 0) { trip(F("Check front echo")); return false; }
      const bool close = cm > 0 && cm <= Survey::BRAKE_CM + Survey::UNCERTAINTY_CM;
      nearCount = close ? nearCount + 1 : 0;
      farCount = close ? 0 : farCount + 1;
      if (nearCount == Survey::CONFIRM_PINGS || farCount == Survey::CONFIRM_PINGS) break;
    }
    Survey::blockedAhead = nearCount == Survey::CONFIRM_PINGS;
    if (!Survey::blockedAhead && farCount != Survey::CONFIRM_PINGS) {
      trip(F("Front uncertain"));
      return false;
    }
    if (!Survey::blockedAhead) gridEvent(F("CLEAR"), 255, 0, Survey::frontCm);
    // 정지 중 재측정과 로그 전송 시간은 주행 시간 및 축 정렬에 포함하지 않는다.
    pausedMs += motionTime() - stopped;
    if (Survey::blockedAhead) return false;
  }
  guardNeedsReading = false;
  return true;
}

bool Survey::run(bool parkingOnly, uint8_t &blocked, uint8_t &objects) {
  Rover car;
  blocked = 0;
  objects = 0;
  badGuardReadings = 0;
  if (!car.arrive(blocked, objects)) return false;
  constexpr uint8_t parkingJunction = 5;
  bool returning = parkingOnly;
  for (;;) {
    if (!serviceMotion()) return false;
    if (!returning && !bitRead(car.visited, car.node)) {
      if (!car.scan(blocked, objects) || !serviceMotion()) return false;
    }
    const uint8_t wallCount = Grid::bitCount(blocked);
    if (!returning && wallCount == 2 && Grid::bitCount(objects) == 4) {
      returning = true;
      gridEvent(F("RETURN"), car.node, car.heading, 0);
    }
    int8_t dir = -1;
    if (!returning) {
      // 추가 벽을 확인해도 다른 미확인 출구를 포기하지 않는다. drive가 진입 전에 재측정한다.
      const uint8_t roads = wallCount >= 2 ? uint8_t(~blocked) : car.openRoads;
      dir = Grid::toward(car.node, car.goals(blocked, objects), roads, car.heading);
    }
    if (dir < 0) {
      if (!returning) gridEvent(F("PARTIAL"), car.node, car.heading, 0);
      returning = true;
      if (car.node == parkingJunction) break;
      dir = Grid::toward(car.node, 1U << parkingJunction, ~blocked, car.heading);
      if (dir < 0) { trip(F("Parking blocked")); return false; }
    }
    if (!car.drive(dir, blocked, objects)) return false;
  }
  if (!car.face(1)) return false;
  gridEvent(F("PARK"), car.node, car.heading, 0);
  prepareGuard();
  if (Motion::park()) return true;
  trip(blockedAhead ? F("Parking obstacle") : F("Park line lost"));
  return false;
}
