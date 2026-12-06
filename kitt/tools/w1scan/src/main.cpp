// One-wire scanner for a bench Uno: data on D2 with a 4.7k pull-up to 5V.
// Prints every ROM found and each DS18B20's temperature, once a second.
#include <Arduino.h>
#include <OneWire.h>
OneWire bus(2);
void setup() { Serial.begin(57600); delay(1000); Serial.println("one-wire scanner on D2"); }
void loop() {
  byte rom[8]; int n = 0;
  bus.reset_search();
  while (bus.search(rom)) {
    n++;
    Serial.print("  found ");
    for (int i = 0; i < 8; i++) { if (rom[i] < 16) Serial.print("0"); Serial.print(rom[i], HEX); if (i == 0) Serial.print("-"); }
    if (OneWire::crc8(rom, 7) != rom[7]) { Serial.println("  ROM CRC BAD"); continue; }
    if (rom[0] != 0x28) { Serial.println("  not a DS18B20"); continue; }
    bus.reset(); bus.select(rom); bus.write(0x44, 1); delay(800);
    bus.reset(); bus.select(rom); bus.write(0xBE);
    byte d[9]; for (int i = 0; i < 9; i++) d[i] = bus.read();
    int16_t raw = (d[1] << 8) | d[0];
    Serial.print("  scratchpad crc "); Serial.print(OneWire::crc8(d, 8) == d[8] ? "ok" : "BAD");
    Serial.print("  t="); Serial.print(raw / 16.0); Serial.print(" C = "); Serial.print(raw / 16.0 * 9 / 5 + 32); Serial.println(" F");
  }
  if (n == 0) {
    pinMode(2, INPUT); int idle = digitalRead(2);
    bool presence = bus.reset();
    Serial.print("nothing answered; D2 idles "); Serial.print(idle ? "HIGH (pull-up ok)" : "LOW (no pull-up, or data shorted to ground)");
    Serial.print(", presence pulse "); Serial.println(presence ? "YES (something is on the line)" : "none");
  }
  delay(1000);
}
