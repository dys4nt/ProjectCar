// Uno USB ↔ 차량에 연결한 HC-06. 모터 드라이버 ENA/ENB는 설정 중 LOW로 유지한다.
#include <SoftwareSerial.h>

constexpr uint8_t BT_RX = 9, BT_TX = 8;  // HC-06 TXD → D9, RXD ← D8
constexpr uint8_t EN_A = 5, EN_B = 6;
SoftwareSerial hc06(BT_RX, BT_TX);

void setup() {
  digitalWrite(EN_A, LOW);
  digitalWrite(EN_B, LOW);
  pinMode(EN_A, OUTPUT);
  pinMode(EN_B, OUTPUT);
  Serial.begin(9600);
  hc06.begin(9600);
  Serial.println(F("HC-06 setup: disconnect Bluetooth, select No line ending, send AT."));
}

void loop() {
  if (hc06.available()) Serial.write(hc06.read());
  if (Serial.available()) hc06.write(Serial.read());
}
