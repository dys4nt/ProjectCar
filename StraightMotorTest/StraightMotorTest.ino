// Uno R3 + L298N 모터 단독 점검. 전원 또는 RESET으로 시작한다.
// ENA/ENB는 각각 PWM 점퍼선으로 연결한다.
#include <Arduino.h>

constexpr uint8_t ENA = 5, IN1 = 3, IN2 = 4;
constexpr uint8_t ENB = 6, IN3 = 2, IN4 = 7;
constexpr uint8_t TEST_PWM = 255;          // 양쪽에 같은 값 (0~255)
constexpr unsigned long RUN_MS = 0;    // 0이면 전원을 끌 때까지 전진
constexpr bool SWAP_MOTOR_CHANNELS = true;  // Motion.h와 동일하게 설정. true: A=오른쪽, B=왼쪽
constexpr bool REVERSE_LEFT = true;
constexpr bool REVERSE_RIGHT = true;

void setup() {
  // 방향을 설정하는 동안 두 채널을 비활성화한다.
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);
  const uint8_t motorPins[] = {ENA, ENB, IN1, IN2, IN3, IN4};
  for (uint8_t pin : motorPins) pinMode(pin, OUTPUT);

  const bool reverseA = SWAP_MOTOR_CHANNELS ? REVERSE_RIGHT : REVERSE_LEFT;
  const bool reverseB = SWAP_MOTOR_CHANNELS ? REVERSE_LEFT : REVERSE_RIGHT;
  digitalWrite(IN1, reverseA ? LOW : HIGH);
  digitalWrite(IN2, reverseA ? HIGH : LOW);
  digitalWrite(IN3, reverseB ? LOW : HIGH);
  digitalWrite(IN4, reverseB ? HIGH : LOW);
  analogWrite(ENA, TEST_PWM);
  analogWrite(ENB, TEST_PWM);

  if (RUN_MS > 0) {
    delay(RUN_MS);
    // 두 입력을 LOW로 맞추고 EN을 HIGH로 유지해 양쪽을 제동한다.
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    digitalWrite(ENA, HIGH);
    digitalWrite(ENB, HIGH);
  }
}

void loop() {
  // 같은 시험을 다시 하려면 RESET을 누른다.
}
