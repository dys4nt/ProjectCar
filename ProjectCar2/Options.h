#pragma once
#include <Arduino.h>

// 기본값은 부팅·리셋 후 명령 대기. true로 바꾸면 run1으로 한 번 자동 출발한다.
constexpr bool AUTO_RUN1_ON_BOOT = false;

// 16×2 LCD. 주소 0은 PCF8574/PCF8574A 후보가 한 개일 때 자동 선택한다.
// 주소를 알면 0x27, 0x3F 등으로 고정할 수 있다. false면 I2C를 전혀 쓰지 않는다.
constexpr bool ENABLE_LCD = true;
constexpr uint8_t LCD_ADDRESS = 0;
static_assert(LCD_ADDRESS == 0 || (LCD_ADDRESS >= 0x20 && LCD_ADDRESS <= 0x27) ||
              (LCD_ADDRESS >= 0x38 && LCD_ADDRESS <= 0x3F), "Check LCD address");

// run1 출발 시 세 센서가 모두 흰색이면 첫 검은 선까지 직진한다.
// 평소처럼 출발점에서 바로 라인을 추종하려면 false로 바꾼다.
constexpr bool WHITE_FLOOR_TEST = true;

// run1에서 직진을 벗어난 동안 HC-06으로 측정값을 보낸다. 0이면 끔.
constexpr uint16_t MAZE_LOG_INTERVAL_MS = 100;
// 구간 3의 이동·회전 로그 간격. 0이어도 거리 판정, 경로 변경, 정지 사유는 출력한다.
constexpr uint16_t GRID_LOG_INTERVAL_MS = 100;

// 실험 3의 광저항 분압 회로. 광센서 신호선을 분리하고 수동 cover/clear로 운행할 때 주석 처리한다.
#define USE_LIGHT_SENSOR
// 5V → 10 kΩ → A3 → 광저항 → GND. LCD는 Uno의 SDA(A4), SCL(A5)에 연결한다.
constexpr uint8_t LIGHT_PIN = A3;
#ifdef USE_LIGHT_SENSOR
static_assert(LIGHT_PIN == A3 || LIGHT_PIN == A4, "Use A3 or A4 for the light sensor");
#endif
// A3 실측값은 밝을 때 96~100, 암막 안에서 약 270. 두 기준 사이에서는 직전 판정을 유지한다.
constexpr int LIGHT_DARK_ADC = 210;
constexpr int LIGHT_BRIGHT_ADC = 160;
constexpr uint16_t DARK_STABLE_MS = 80;    // 암막 진입 전에는 210 이상이 연속으로 유지돼야 한다.
constexpr uint16_t LIGHT_STABLE_MS = 150;  // 정차 후에는 160 이하가 연속으로 유지되면 재출발한다.
static_assert(0 <= LIGHT_BRIGHT_ADC && LIGHT_BRIGHT_ADC < LIGHT_DARK_ADC &&
              LIGHT_DARK_ADC <= 1023, "Check light ADC thresholds");
