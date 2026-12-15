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

enum Reading : uint8_t { PRESENT, ABSENT, UNCERTAIN, NO_REPLY };

struct Samples {
  uint8_t sorted[5];
  uint8_t count = 0;

  void add(int16_t cm) {
    if (cm == SENSOR_FAULT) return;
    const uint8_t value = cm == OUT_OF_RANGE ? 255 : cm;
    uint8_t i = count;
    while (i && sorted[i - 1] > value) {
      sorted[i] = sorted[i - 1];
      --i;
    }
    sorted[i] = value;
    ++count;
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

bool measure(uint8_t pending, const uint8_t cutoffs[2], Reading results[2]) {
  for (uint8_t attempt = 0; pending && attempt < 2; ++attempt) {
    Samples samples[2];
    for (uint8_t i = 0; i < 5; ++i) {
      if (!waitForPing()) return false;
      const Ranges ranges = ping(pending);
      for (Sensor sensor : sensors) samples[sensor].add(ranges.cm[sensor]);
    }
    for (Sensor sensor : sensors) {
      if (!bitRead(pending, sensor)) continue;
      results[sensor] = samples[sensor].classify(cutoffs[sensor]);
      // 판정 로그에는 마지막 표본 대신 실제 판정에 쓴 중앙값을 남긴다.
      const Samples &s = samples[sensor];
      const uint8_t median = s.count ? s.sorted[s.count / 2] : 255;
      const int16_t cm = s.count < 3 ? SENSOR_FAULT : (median == 255 ? 0 : median);
      (sensor == FRONT ? Survey::frontCm : Survey::rightCm) = cm;
      // 앞쪽에 달린 옆 센서는 탐색 순서만 정하므로 이 채널만 따로 재시도하지 않는다.
      if ((sensor == RIGHT && Survey::RIGHT_AT_FRONT) ||
          results[sensor] == PRESENT || results[sensor] == ABSENT) bitClear(pending, sensor);
    }
  }
  return true;
}

struct Rover {
  uint8_t node = 2;     // TR
  uint8_t heading = 3;  // west
  uint8_t openRoads = 0;
  uint8_t visited = 0;
  bool rightAvailable = true;

  bool face(uint8_t dir) {
    const uint8_t clockwise = (dir + 4 - heading) % 4;
    if (clockwise && !Motion::turn(clockwise == 3 ? -1 : clockwise)) {
      trip(F("Grid turn lost"));
      return false;
    }
    heading = dir;
    return true;
  }

  // 앞쪽 장착 시 매 자세에서 정면 한 방향을 확정한다. 옆에서 본 후보를 먼저 확인하고,
  // 그 밖에는 함께 살필 방향이 많고 회전량이 작은 자세를 고른다.
  uint8_t scanHeading(uint8_t pending, uint8_t forRight, uint8_t candidates) const {
    uint8_t best = heading, bestScore = 0, bestSteps = 3;
    // 동점이면 아직 측면에서도 보지 않은 왼쪽부터 확인한다.
    for (uint8_t offset = 0; offset < 4; ++offset) {
      const uint8_t dir = (heading + 4 - offset) % 4;
      const uint8_t steps = offset == 3 ? 1 : offset;
      const bool front = bitRead(pending, dir);
      if (Survey::RIGHT_AT_FRONT && !front) continue;
      const uint8_t score = front + bitRead(forRight, (dir + 1) % 4) + 2 * bitRead(candidates, dir);
      if (score > bestScore || (score == bestScore && steps < bestSteps)) {
        best = dir;
        bestScore = score;
        bestSteps = steps;
      }
    }
    return best;
  }

  bool scan(bool parkingOnly, uint8_t &blocked, uint8_t &objects) {
    uint8_t pending = 0, frontOnly = 0, candidates = 0;
    for (uint8_t dir = 0; dir < 4; ++dir) {
      const uint8_t road = Grid::road(node, dir);
      if (road ? !bitRead(openRoads | blocked, road - 1)
               : (!parkingOnly && Grid::target(node, dir) >= 0)) bitSet(pending, dir);
    }
    // 오른쪽 빔은 교차로 중심보다 앞을 지난다. 좁은 물체를 놓치거나 옆 물체를
    // 볼 수 있어, 검출 여부와 관계없이 해당 방향을 정면으로 볼 때까지 남겨 둔다.
    while (pending) {
      const uint8_t forRight = rightAvailable ? pending & ~frontOnly : 0;
      if (!face(scanHeading(pending, forRight, candidates))) return false;
      const uint8_t dirs[] = {heading, uint8_t((heading + 1) % 4)};
      const uint8_t roads[] = {Grid::road(node, dirs[FRONT]), Grid::road(node, dirs[RIGHT])};
      const uint8_t cutoffs[] = {
        roads[FRONT] ? Survey::FRONT_WALL_CM : Survey::FRONT_OBJECT_CM,
        roads[RIGHT] ? Survey::RIGHT_WALL_CM : Survey::RIGHT_OBJECT_CM
      };
      const uint8_t channels = (bitRead(pending, dirs[FRONT]) << FRONT)
                             | (bitRead(forRight, dirs[RIGHT]) << RIGHT);
      Reading readings[2];
      if (!measure(channels, cutoffs, readings)) return false;
      for (Sensor sensor : sensors) {
        if (!bitRead(channels, sensor)) continue;
        const uint8_t dir = dirs[sensor], road = roads[sensor];
        const Reading result = readings[sensor];
        if (sensor == RIGHT && (Survey::RIGHT_AT_FRONT || result == UNCERTAIN || result == NO_REPLY)) {
          bitSet(frontOnly, dir);
          if (result == PRESENT) bitSet(candidates, dir);
          if (result == NO_REPLY) rightAvailable = false;
          continue;
        }
        if (result == NO_REPLY || result == UNCERTAIN) {
          gridEvent(F("CHECK"), node, dir, road ? road : -1 - Grid::target(node, dir));
          trip(result == NO_REPLY ? F("Front no reply") : F("Front uncertain"));
          return false;
        }
        bitClear(pending, dir);
        bitClear(candidates, dir);
        if (road) {
          if (result == ABSENT) bitSet(openRoads, road - 1);
          if (result == PRESENT) bitSet(blocked, road - 1);
          gridEvent(result == PRESENT ? F("WALL") : F("OPEN"), node, dir, road);
        } else {
          const int8_t site = Grid::target(node, dir);
          if (result == PRESENT) bitSet(objects, site);
          gridEvent(result == PRESENT ? F("OBJECT") : F("EMPTY"), node, dir, -1 - site);
        }
      }
    }
    visited |= 1U << node;
    return true;
  }

  // Favour adjacent unvisited junctions, then route to the next reachable one.
  int8_t explorationDir() const {
    for (uint8_t dir = 0; dir < 4; ++dir) {
      const int8_t next = Grid::neighbor(node, dir);
      const uint8_t road = Grid::road(node, dir);
      if (next >= 0 && road && (openRoads & (1U << (road - 1))) && !(visited & (1U << next)))
        return dir;
    }
    for (uint8_t dest = 0; dest < 6; ++dest) {
      if (visited & (1U << dest)) continue;
      const int8_t dir = Grid::nextDir(node, dest, openRoads);
      if (dir >= 0) return dir;
    }
    return -1;
  }

  void blockExit(uint8_t &blocked) {
    const uint8_t road = Grid::road(node, heading);
    if (!road) return;  // 외곽의 물체 위치는 다음 스캔에서 판정
    bitClear(openRoads, road - 1);
    bitSet(blocked, road - 1);
    gridEvent(F("REPLAN"), node, heading, road);
  }

  bool drive(uint8_t dir, uint8_t &blocked) {
    gridEvent(F("GO"), node, dir, Grid::road(node, dir));
    if (!face(dir)) return false;
    Survey::prepareGuard();
    const Motion::Arrival result = Motion::followToNode(false, true);
    if (result == Motion::JUNCTION) {
      // 십자를 이미 통과했으면 장애물은 방금 온 도로가 아니라 새 교차로 정면에 있다.
      node = Grid::neighbor(node, dir);
      gridEvent(F("AT"), node, dir, 0);
    } else if (!Survey::blockedAhead || !guardNeedsReading) {
      // 교차로 사이에서 멈춘 경우에는 지도 위치를 임의로 바꾸지 않는다.
      if (Survey::blockedAhead) trip(F("Road obstacle"));
      return false;
    }
    // 첫 바퀴 구동 전 차단된 경우에는 기존 교차로에서 다른 길을 선택한다.
    if (Survey::blockedAhead) blockExit(blocked);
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

void Survey::prepareGuard() {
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
  int16_t echo = ping(FRONT_ONLY).cm[FRONT];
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
  gridEvent(F("AT"), car.node, car.heading, 0);
  if (blockedAhead) car.blockExit(blocked);  // run3 첫 십자 앞에서 이미 정면 벽을 확인한 경우
  constexpr uint8_t parkingJunction = 5;
  for (;;) {
    if (!serviceMotion()) return false;
    if (parkingOnly && car.node == parkingJunction) break;
    if (!(car.visited & (1U << car.node)) && !car.scan(parkingOnly, blocked, objects)) return false;

    int8_t dir = -1;
    if (parkingOnly) dir = Grid::nextDir(car.node, parkingJunction, car.openRoads);
    if (dir < 0) dir = car.explorationDir();
    if (dir < 0) {
      if (car.node == parkingJunction) break;
      dir = Grid::nextDir(car.node, parkingJunction, car.openRoads);
      if (dir < 0) {
        trip(F("Parking blocked"));
        return false;
      }
    }
    if (!car.drive(dir, blocked)) return false;
  }
  if (!car.face(1)) return false;
  gridEvent(F("PARK"), car.node, car.heading, 0);
  prepareGuard();
  if (Motion::park()) return true;
  trip(blockedAhead ? F("Parking obstacle") : F("Park line lost"));
  return false;
}
