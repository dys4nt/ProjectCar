#pragma once
#include <Arduino.h>

namespace Motion {
// L298N 신호 핀은 그대로 두고, 채널별로 연결된 바퀴를 지정한다.
constexpr uint8_t EN_A = 5, IN_1 = 3, IN_2 = 4;
constexpr uint8_t EN_B = 6, IN_3 = 2, IN_4 = 7;
constexpr bool SWAP_MOTOR_CHANNELS = true;  // true: A=오른쪽, B=왼쪽. false: A=왼쪽, B=오른쪽
constexpr bool REVERSE_LEFT = true, REVERSE_RIGHT = true;
constexpr uint8_t LINE_PINS[] = {A2, A1, A0};  // 진행 방향 기준 좌·중·우
constexpr int LINE_THRESHOLD[] = {200, 200, 200};  // 바닥과 테이프의 측정값 중간
constexpr bool BLACK_IS_HIGH = true;
// 차체를 위에서 본 실측값. 좌우는 C 기준, 전후는 제자리 회전 중심 기준이다.
constexpr uint8_t LINE_LEFT_MM = 70, LINE_RIGHT_MM = 40;  // L–C, C–R
constexpr uint8_t LINE_CENTER_AHEAD_MM = 160, TAPE_WIDTH_MM = 50;
constexpr bool LEFT_HAS_GAP = LINE_LEFT_MM > TAPE_WIDTH_MM;
constexpr bool RIGHT_OVERLAPS = LINE_RIGHT_MM < TAPE_WIDTH_MM;
static_assert(LINE_RIGHT_MM > 0 && LINE_LEFT_MM >= LINE_RIGHT_MM &&
              LINE_LEFT_MM <= 3 * LINE_RIGHT_MM, "Check L-C and C-R spacing");
static_assert(TAPE_WIDTH_MM > 0 && LINE_CENTER_AHEAD_MM > TAPE_WIDTH_MM, "Check tape and axle");

constexpr int DRIVE_PWM = 145, SPIN_PWM = 150, CREEP_PWM = 115;
constexpr int LEFT_TRIM = 0, RIGHT_TRIM = 0;  // 한쪽이 느리면 해당 값 증가

// run1 미로 구간에서만 사용한다.
constexpr int MAZE_DRIVE_PWM = 160;          // 흰 바닥 출발 및 직선
constexpr int MAZE_EDGE_PWM = 160;           // 바깥 센서가 검정이거나 보정량이 클 때
constexpr int MAZE_GAP_PWM = 130;            // 선이 잠깐 끊겼을 때
constexpr int MAZE_MIN_PWM = 120;            // 전진 중 바퀴별 하한. 제동과 제자리 회전에는 적용하지 않음
constexpr uint16_t MAZE_LEG_TIMEOUT_MS = 30000;  // 교차로 사이 최대 주행 시간
static_assert(0 < MAZE_MIN_PWM && MAZE_MIN_PWM <= MAZE_GAP_PWM &&
              MAZE_GAP_PWM <= DRIVE_PWM && DRIVE_PWM <= MAZE_EDGE_PWM &&
              MAZE_EDGE_PWM <= MAZE_DRIVE_PWM && MAZE_DRIVE_PWM <= 255,
              "Check maze forward speeds");
constexpr int MAZE_STEER_DIVISOR = 2;         // 좌우 센서 차이를 나누는 값. 작을수록 민감
constexpr int MAZE_STRAIGHT_LIMIT = 12;      // 중앙만 검정일 때 직진으로 보는 최대 보정량
constexpr int MAZE_STEER_LIMIT = 85;          // 한쪽만 검정일 때 바퀴별 최대 PWM 보정량
constexpr int MAZE_CENTER_LIMIT = 35;         // 중앙도 검정이거나 모두 흰색일 때의 보정 한도
constexpr uint16_t MAZE_BRANCH_MS = 48;       // 중앙과 같은 쪽 센서가 함께 검정인 최소 시간
constexpr uint16_t MAZE_RIGHT_BRANCH_MS = MAZE_BRANCH_MS + (RIGHT_OVERLAPS ? 10 : 0);
// 복귀 T자·첫 우회전의 C+R, 직진하는 왼쪽 갈림길의 L+C만 빠르게 확정한다.
constexpr int MAZE_PAIR_CONTRAST = 220;  // 각 센서의 검정 기준 대비 최소 여유 (기본 ADC 420 이상)
constexpr uint16_t MAZE_PAIR_CONFIRM_MS = 18;
static_assert(MAZE_PAIR_CONTRAST > 0 && MAZE_PAIR_CONFIRM_MS > 0 &&
              MAZE_PAIR_CONFIRM_MS <= MAZE_BRANCH_MS, "Check maze branch detection");
constexpr uint16_t MAZE_BRANCH_LEAD_MS = 75;  // 한쪽 단독 감지 후 분기로 볼 수 있는 중앙 합류 시한
constexpr uint16_t MAZE_CORNER_GAP_MS = 90;   // 한쪽 검정 이후 ㄱ자 확정 전 중앙 복귀 대기
constexpr int MAZE_LEFT_HOLD_PWM = 70;        // 왼쪽만 본 뒤 센서 사이에서 유지할 보정량의 상한
constexpr uint16_t MAZE_ARM_WINDOW_MS = 85;   // 같은 교차로의 반대쪽 가지를 확인하는 시간
constexpr uint16_t MAZE_MIN_BRAKE_MS = 420; // 짧은 교차선도 최소한 이만큼 정렬한 뒤 회전 (정면 T자 보정 전)
constexpr uint16_t MAZE_LEFT_EXTRA_MS = 360; // 좌회전 막바지 L 감지 시에만 허용하는 추가 회전 시간
constexpr uint16_t MAZE_LEFT_LOCK_GAP_MS = 350; // L에서 C로 넘어가는 동안의 흰 구간
constexpr uint16_t MAZE_LEFT_ARC_MS = 180;  // 좌회전 재탐색에서 오른쪽 바퀴만 돌리는 한도. 0이면 끔
constexpr uint16_t MAZE_T_EARLY_MS = 50;     // 정면 T자에서만 회전축 정렬을 이만큼 앞당긴다.
constexpr uint16_t MAZE_T_CLEAR_MS = 60;     // 양쪽 가지 뒤 세 센서가 모두 흰색인지 확인
static_assert(MAZE_STEER_DIVISOR > 0 && MAZE_CENTER_LIMIT > 0 &&
              MAZE_CENTER_LIMIT <= MAZE_STEER_LIMIT && MAZE_STEER_LIMIT < DRIVE_PWM,
              "Check maze steering settings");

// 미로와 격자에서 공통 사용. 시간은 모터가 움직인 시간만 센다.
constexpr uint8_t RIGHT_BRANCH_PERCENT = 95;  // C와 R에 각각 기록한 최대 대비의 최소 비율(%)
constexpr uint16_t AXLE_ALIGN_MS = 660;    // PWM 145에서 교차선 첫 감지부터 회전축 정렬까지의 초기 추정
constexpr uint16_t AXLE_MIN_MS = 480, AXLE_MAX_MS = 850;  // 테이프 통과 시간으로 추정한 값의 범위
static_assert(AXLE_MIN_MS <= AXLE_ALIGN_MS && AXLE_ALIGN_MS <= AXLE_MAX_MS, "Check axle timing");
static_assert(MAZE_T_EARLY_MS < MAZE_MIN_BRAKE_MS && MAZE_MIN_BRAKE_MS <= AXLE_MIN_MS &&
              MAZE_T_CLEAR_MS > 0, "Check T-junction timing");
constexpr uint16_t JUNCTION_RECHECK_MS = 100; // 가지 시작 후에도 중앙이 보였으면 직진선 재확인
constexpr uint8_t JUNCTION_SEARCH_DEG = 12;  // C가 160 mm 앞에서 좌우 약 33 mm를 확인
constexpr uint16_t TURN_90_MS = 900;      // PWM 150에서 실측한 초기 90도 회전 시간
constexpr uint8_t TURN_AVG_SAMPLES = 5;   // 방향·출력별로 보관할 최근 정상 회전 수
static_assert(TURN_AVG_SAMPLES >= 2 && TURN_AVG_SAMPLES <= 10, "Check turn history size");
constexpr uint16_t TURN_DROPOUT_MS = 8;  // 회전 중 중앙 센서의 짧은 신호 누락 허용
// 목표 방향 기준 편측 각도. 직진은 최대 폭까지 한 번, 회전 후에는 최대 폭에서 반복한다.
constexpr uint8_t TURN_SEARCH_STEP_DEG = 8;
constexpr uint8_t STRAIGHT_SEARCH_STEP_DEG = 12;
constexpr uint8_t TURN_SEARCH_MAX_DEG = 60;  // run1 직진, 90도 회전, 첫 유턴 공통
static_assert(TURN_SEARCH_STEP_DEG > 0 && TURN_SEARCH_STEP_DEG <= TURN_SEARCH_MAX_DEG &&
              STRAIGHT_SEARCH_STEP_DEG > 0 && STRAIGHT_SEARCH_STEP_DEG <= TURN_SEARCH_MAX_DEG &&
              TURN_SEARCH_MAX_DEG <= 60, "Check run1 search angles");
// run1 막다른 길 전용. 아래 시간은 정지 시간을 제외한 회전 시작 시점 기준이다.
constexpr int UTURN_PWM = 170;              // 유턴 및 복귀선 중앙 정렬 전용
constexpr uint16_t UTURN_TIMEOUT_MS = 3600;  // 첫 유턴 판정 한도. 이후에는 계속 좌우 탐색
constexpr uint8_t FIRST_U_PASSES = 3;        // 첫 유턴 판정 중 방향 전환 횟수
constexpr uint16_t UTURN_DROPOUT_MS = 20;   // 유턴 중 센서 신호가 잠깐 끊기는 경우
// 첫 T자 위 막다른 길 전용. 각도는 회전 시간으로 추정하며 정렬은 A1으로 확인한다.
constexpr uint8_t FIRST_U_MIN_DEG = 172;    // 첫 회전에서 일반적인 복귀선 중심의 예상 하한
constexpr uint8_t FIRST_U_MAX_DEG = 196;    // 일반 탐색 상한
constexpr uint8_t FIRST_U_SLOW_PCT = 80;    // 선행 센서와 테이프 폭으로 확인할 수 있는 최저 상대 속도(%)
constexpr uint16_t FIRST_U_BRAKE_MS = 50;  // 역방향 정렬 전에 관성이 가라앉도록 제동
static_assert(FIRST_U_MIN_DEG > 150 && FIRST_U_MIN_DEG < 180 &&
              FIRST_U_MAX_DEG > 180 && FIRST_U_MAX_DEG < 210 &&
              FIRST_U_SLOW_PCT >= 75 && FIRST_U_SLOW_PCT <= 100, "Check first T turn limits");
static_assert(UTURN_PWM > 0 && UTURN_PWM <= 255, "Check U-turn PWM");
static_assert(TURN_90_MS > 0 && 2UL * TURN_90_MS * SPIN_PWM / UTURN_PWM < UTURN_TIMEOUT_MS &&
              UTURN_DROPOUT_MS < UTURN_TIMEOUT_MS,
              "Check dead-end turn timing");
constexpr uint16_t PARK_DRIVE_MS = 1250;  // 주차장 입구 교차로 중심부터 뒷바퀴가 들어갈 때까지
constexpr uint16_t PARK_END_MS = 200;     // 주차 테이프 끝에서 허용할 마지막 직진 시간
constexpr uint8_t PARK_SEARCH_DEG = 18;   // 주차 진입 방향을 기준으로 좌우 탐색 범위
constexpr uint8_t PARK_RECOVERIES = 3;    // 주차 한 번에 허용하는 선 끊김 복구 횟수
static_assert(PARK_END_MS < PARK_DRIVE_MS && PARK_SEARCH_DEG > 0 && PARK_SEARCH_DEG < 45,
              "Check parking limits");
constexpr uint16_t END_CONFIRM_MS = 140;  // 일반 직선에서 세 센서가 모두 흰색이면 제자리 탐색
constexpr uint16_t MAZE_LINE_GAP_MS = 80; // run1 직선 또는 격자 십자에서 선을 잃었을 때의 대기 시간
static_assert(MAZE_LINE_GAP_MS > TURN_DROPOUT_MS && MAZE_LINE_GAP_MS < END_CONFIRM_MS,
              "Check maze line recovery");
// 유효한 왼쪽 코너 후보만 이 시간만큼 기다린다. 일반 막다른 길은 END_CONFIRM_MS를 쓴다.
constexpr uint16_t MAZE_LEFT_GAP_MS = uint32_t(MAZE_CORNER_GAP_MS) * LINE_LEFT_MM / LINE_RIGHT_MM;
constexpr uint8_t LINE_SEARCH_DEG = 28;  // 회전축 앞 160 mm의 C가 좌우 약 75 mm를 훑는다.
constexpr uint16_t GRID_ENTRY_MS = 300;  // Start에서 중앙선이 안 보일 때만 허용할 저속 전진
constexpr uint16_t GRID_EARLY_MS = 20;  // 십자 도착 시 제동만 앞당긴다. 우측 거리 측정 구간은 유지
constexpr uint16_t GRID_BRAKE_ARRIVAL_MS = 320;  // 양쪽 가지 감지 후 제자리 복구를 허용할 최소 전진 시간
constexpr uint8_t GRID_SEARCH_DEG = 36;  // 격자 직진·진입 한도, 회전 후의 기본 한도
constexpr uint8_t GRID_BASE_PAIRS = 2;   // 이 폭으로 양쪽 끝을 두 번 확인한 뒤에만 확대
constexpr uint8_t GRID_WIDE_DEG = 90;    // 구간 3 확대 탐색의 한쪽 최대 각도. 마지막 단계는 84° → 90°
constexpr uint8_t GRID_RETRY_PWM = 168;  // 회전 복구 시작·방향 반전 직후의 출력
constexpr uint8_t GRID_RETRY_MS = 60;    // 0이면 반전 시에도 일반 회전 출력 유지
constexpr uint8_t GRID_STEP_DEG = 8;  // 미로의 탐색 간격과 별개
constexpr uint8_t GRID_LOCAL_DEG = 3 * GRID_STEP_DEG;  // 회전 실패 지점에서 먼저 ±8, 16, 24도
static_assert(GRID_ENTRY_MS + GRID_EARLY_MS < AXLE_MIN_MS && GRID_SEARCH_DEG >= STRAIGHT_SEARCH_STEP_DEG &&
              GRID_STEP_DEG > 0 && GRID_LOCAL_DEG < GRID_SEARCH_DEG && GRID_LOCAL_DEG <= 24 &&
              GRID_SEARCH_DEG < 45 && GRID_BASE_PAIRS > 0 &&
              GRID_SEARCH_DEG <= GRID_WIDE_DEG && GRID_WIDE_DEG <= 90, "Check grid search angles");
constexpr uint16_t GRID_ARM_WINDOW_MS = 100;  // 십자에서 좌·우 센서가 검출되는 최대 시간차
constexpr uint16_t GRID_RIGHT_CONFIRM_MS = 48;  // C와 R이 같은 직선을 읽을 수 있을 때의 확인 시간
// 구간 3 직각 회전은 양쪽 바퀴가 반대 방향으로 같은 크기로 가속한다. 저속 정렬은 유턴도 공유한다.
constexpr int GRID_PIVOT_PWM = 134;            // 출발 및 늦게 잡힌 선 정렬 시 PWM
// 격자 회전 초기에 C가 기존 선 위에 머물 때만 쓰는 설정
constexpr uint16_t GRID_RELEASE_MS = 120;       // C 연속 흰색 확인
constexpr uint16_t GRID_STUCK_MS = 550;        // 이 시점 이후에도 C가 검정이면 제동
constexpr uint8_t GRID_BRAKE_MS = 140, GRID_RESTARTS = 2;
constexpr int GRID_RESTART_PWM = 120;          // 재시도 때만 8ms마다 1씩 올림
static_assert(GRID_RELEASE_MS > 0 && GRID_STUCK_MS > TURN_90_MS / 2 &&
              GRID_RESTART_PWM > 0 && GRID_RESTART_PWM <= GRID_PIVOT_PWM, "Check grid restart");
constexpr uint16_t GRID_MAX_QUARTER_MS = 1100; // 정상 90도 실측을 반영할 상한
constexpr uint16_t GRID_PIVOT_EXTRA_MS = 300;  // 직각 회전에서 선행 센서 확인 후에만 허용
constexpr uint16_t GRID_BACK_MS = TURN_90_MS / 3;  // 정렬 역회전으로 직전 축까지 돌아가지 않게 제한
constexpr uint16_t GRID_LOCK_AFTER_MS = TURN_90_MS * 5 / 4;  // 정상 우회전의 C 복귀(약 1100 ms) 이후
constexpr uint16_t GRID_LOCK_MS = 55;          // 저속 회전 중 C 단독 검정 유지 시간
constexpr uint16_t GRID_U_GAP_MS = 210;       // 격자 유턴 중 R이 선을 벗어나고 C가 잡기까지의 여유
// 유턴 도중 늦게 나타난 직각 가지의 중앙 시각으로 이 회전만 보정한다.
constexpr uint16_t GRID_MID_MIN_MS = 1100, GRID_MID_MAX_MS = 1600;
constexpr uint16_t GRID_MID_VERIFY_MS = 1400;  // 이후에는 R에서 C로 옮겨온 시간도 확인
constexpr uint16_t GRID_MID_WIDTH_MS = 330;  // 중간선으로 인정할 최대 연속 검정 시간
constexpr uint16_t GRID_U_MARGIN_MS = 150;  // 중간선으로 예상한 180도 도달 시각 이후 여유
static_assert(GRID_MID_MIN_MS < GRID_MID_VERIFY_MS && GRID_MID_VERIFY_MS <= GRID_MID_MAX_MS,
              "Check grid U-turn reference timing");
constexpr uint16_t GRID_EXIT_MS = 600;         // 격자 출발 직후 빠른 라인 복구를 적용할 구간
constexpr uint16_t GRID_EXIT_GAP_MS = 40;      // 출발 직후 선이 끊겼을 때 전진 한도
static_assert(GRID_PIVOT_PWM > 0 && GRID_PIVOT_PWM <= SPIN_PWM &&
              GRID_LOCK_MS > TURN_DROPOUT_MS && GRID_LOCK_MS < GRID_BACK_MS &&
              GRID_EXIT_GAP_MS <= END_CONFIRM_MS, "Check grid pivot settings");
constexpr uint16_t LEG_TIMEOUT_MS = 13000;
static_assert(MAZE_CORNER_GAP_MS < END_CONFIRM_MS && MAZE_RIGHT_BRANCH_MS < AXLE_MIN_MS &&
              MAZE_LEFT_GAP_MS < AXLE_MIN_MS && RIGHT_BRANCH_PERCENT <= 100,
              "Check maze junction timing");

enum Arrival : uint8_t { JUNCTION, DEAD_END, FAILED, LEG_TIMEOUT, NO_START_LINE };
extern bool leftExit, straightExit, rightExit;
void stop();  // 양쪽 H-bridge 동적 제동
struct LineReading {
  int value[3];
  uint8_t mask;
  int contrast(uint8_t i) const;
  int mazeCorrection() const;  // 기본 조향 PWM. 양수는 왼쪽, 음수는 오른쪽
};
// 모터 극성을 반영하기 전의 좌우 바퀴 PWM. 센서 측정이 없는 추가 전진에서만 line이 비어 있다.
using DriveLogger = void (*)(const __FlashStringHelper *phase, const LineReading *line, int left, int right);
void begin(DriveLogger logger = nullptr);
LineReading readLine();  // 원시값과 검정 판정은 같은 세 번의 ADC 측정에서 얻는다.
uint8_t lineMask();  // 좌=4, 중=2, 우=1
bool approachLine();  // 첫 검은 선까지 양쪽 바퀴를 같은 기본 PWM으로 구동
// 직전 교차로를 통과했는지(afterStraight)와 이번 교차로의 목표를 구분한다.
enum class MazeGoal : uint8_t { Normal, ReturnT, Through, FirstRight, End, GridEntry };
Arrival followToNode(bool deadEnds, bool guard = false, bool afterStraight = false,
                     MazeGoal goal = MazeGoal::Normal, uint16_t turnEarlyMs = 0);
bool turnAtFirstEnd(bool left, int16_t &recenterMs);
enum TurnKind : uint8_t { LEFT_90, RIGHT_90, MAZE_180, GRID_180 };
struct TurnStats {
  uint16_t averageMs, targetMs;  // 최근 측정 평균(기록이 없으면 0), 다음 회전의 예상 시간
  uint8_t count;
};
TurnStats turnStats(TurnKind kind);
void resetTurnTimings();
// +1 우회전, -1 좌회전, 2 격자 유턴, 0 직진. run1의 유턴은 turnAtFirstEnd만 담당한다.
// run1에서 90도 정렬 실패 시 목표 방향까지 남은 시간(시계 방향이 양수)을 돌려준다.
bool turn(int8_t quarters, int16_t *recenterMs = nullptr);
bool recenterGrid();  // 정지 측정 도중 격자 진행선을 벗어난 경우 제자리에서 복구
// 실패한 회전의 PWM으로 목표 방향에 복귀한 뒤, 선을 찾거나 취소될 때까지 탐색한다.
bool recoverTurn(int16_t recenterMs, TurnKind kind);
bool park();  // 주차장 입구 교차로 중심에서 주차장 쪽으로 정렬한 후 호출
}
