// Counts button presses in an interrupt and keeps the total in EEPROM.
#include <EEPROM.h>
volatile unsigned int presses = 0;
int history[8];
byte at = 0;

void pressed() { presses++; }

void setup() {
  Serial.begin(115200);
  pinMode(2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2), pressed, FALLING);
}

void loop() {
  static unsigned int shown = 0;
  if (presses != shown) {
    shown = presses;
    history[at] = shown * 3;
    at = (at + 1) % 8;
    long sum = 0;
    for (int i = 0; i < 8; i++) sum += history[i];
    Serial.print(shown);
    Serial.print(' ');
    Serial.println(sum);
    EEPROM.update(0, shown & 255);
  }
}
