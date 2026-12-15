#pragma once

#include <Arduino.h>

namespace Survey {
  // 두 센서의 TRIG는 D12에 함께 연결하고, ECHO는 각자 별도 입력으로 읽는다.
  constexpr uint8_t TRIG_PIN = 12, FRONT_ECHO_PIN = 10, RIGHT_ECHO_PIN = 13;
  // 오른쪽 센서가 교차로를 지나는 동안 정면 감시와 같은 TRIG 펄스로 측정한다.
  constexpr uint8_t RIGHT_FORWARD_MM = 110;  // 회전축에서 오른쪽 초음파 센서 중심까지
  constexpr uint16_t RIGHT_WINDOW_MS = 120;  // 예상 통과 시점의 전후 여유
  constexpr uint8_t RIGHT_SPREAD_CM = 6;     // 서로 일치해야 하는 근거리 표본 3개의 최대 차이
  constexpr uint8_t ECHO_MATCH_CM = 2;       // 양쪽 거리가 비슷하면 반사음 간섭 가능성
  // 각 센서 표면에서 잰 거리다. 센서가 앞으로 나온 길이는 옆 방향 거리에 더하지 않는다.
  // 이전 실측 물체는 정면 18~24cm. 빈 B 방향에서 들어온 39cm 반사는 제외한다.
  constexpr uint8_t FRONT_WALL_CM = 45, FRONT_OBJECT_CM = 35;
  constexpr uint8_t RIGHT_WALL_CM = 50, RIGHT_OBJECT_CM = 53;
  constexpr uint8_t UNCERTAINTY_CM = 3;
  constexpr uint8_t BRAKE_CM = 14;
  constexpr uint8_t CONFIRM_PINGS = 3;  // 제동 후 연속 측정 횟수
  constexpr uint16_t ARRIVAL_MARGIN_MS = 100;  // 교차로 제동 시 마지막 중앙선 감지부터의 전진 시간 한도
  extern bool blockedAhead;  // 제동 후 근거리 장애물을 재확인한 경우에만 true
  extern int16_t frontCm, rightCm;

  void begin();
  void watchCrossing(uint16_t travelMs, bool guarded, bool centered);
  void prepareGuard();  // 출발 전에 이전 제동 상태를 지우고 새 측정을 요청한다.
  // 정차 중 진단. 양수=거리(cm), 0=측정 범위 밖, -1=Echo 응답 오류.
  void readRanges(int16_t &frontCm, int16_t &rightCm);
  // Start centred on TR, facing west. True means parked, including a partial survey.
  bool run(bool parkingOnly, uint8_t &blocked, uint8_t &objects);
}

// Used by Motion on forward transits. A false return requests an immediate stop.
bool pathClear();
