/*
 * Uno R3 LCD 배선 점검 전용. USB 또는 HC-06(9600 baud)에 ? 를 보내 재검사한다.
 * 모터를 비활성화하고 LCD 명령 없이 I2C 주소 응답만 확인한다.
 * 검사 후 주행하려면 ProjectCar/ProjectCar.ino를 다시 업로드한다.
 */
#include <Wire.h>
#include <SoftwareSerial.h>

SoftwareSerial bluetooth(9, 8);  // HC-06 TXD → D9, RXD ← D8
const uint8_t FIRST_ADDR = 0x08, LAST_ADDR = 0x77;
const uint8_t LED_PIN = 11;

void scanBus(Print &out) {
  digitalWrite(LED_PIN, HIGH);
  Wire.clearWireTimeoutFlag();
  const int dataLevel = digitalRead(SDA);
  const int clockLevel = digitalRead(SCL);
  uint8_t found[LAST_ADDR - FIRST_ADDR + 1];
  uint8_t count = 0, error = 0;
  if (dataLevel && clockLevel) {
    for (uint8_t addr = FIRST_ADDR; addr <= LAST_ADDR; ++addr) {
      Wire.beginTransmission(addr);
      const uint8_t result = Wire.endTransmission();
      if (Wire.getWireTimeoutFlag()) { error = 5; break; }
      if (result == 0) found[count++] = addr;
      else if (result != 2) { error = result; break; }
    }
  }
  out.print(F("SDA=")); out.print(dataLevel);
  out.print(F(" SCL=")); out.print(clockLevel);
  out.print(F(" I2C="));
  if (!dataLevel || !clockLevel) out.println(F("BUS_LOW"));
  else if (error == 5) out.println(F("TIMEOUT"));
  else if (error) { out.print(F("ERR ")); out.println(error); }
  else if (!count) out.println(F("NONE"));
  else {
    for (uint8_t i = 0; i < count; ++i) {
      if (i) out.write(',');
      out.print(found[i] < 16 ? F("0x0") : F("0x"));
      out.print(found[i], HEX);
    }
    out.println();
  }
  digitalWrite(LED_PIN, LOW);
}

void setup() {
  // ENA와 ENB를 먼저 끄고 네 방향 핀도 LOW로 유지한다.
  const uint8_t pins[] = {5, 6, 3, 4, 2, 7, LED_PIN};
  for (uint8_t pin : pins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  Serial.begin(9600);
  bluetooth.begin(9600);
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  delay(1000);
  scanBus(Serial);
}

void loop() {
  if (bluetooth.available() && bluetooth.read() == '?') scanBus(bluetooth);
  if (Serial.available() && Serial.read() == '?') scanBus(Serial);
}
