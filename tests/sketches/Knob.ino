// A dimmer: the knob sets the LED, the button turns it off, and the serial port says what is happening.
const int led = 9, button = 2;
int level = 0;
unsigned long last = 0;

void setup() {
  Serial.begin(9600);
  pinMode(led, OUTPUT);
  pinMode(button, INPUT_PULLUP);
  Serial.println("Knob ready");
}

void loop() {
  level = map(analogRead(A0), 0, 1023, 0, 255);
  if (digitalRead(button) == LOW) level = 0;
  analogWrite(led, level);
  if (millis() - last >= 250) {
    last = millis();
    Serial.print("level = ");
    Serial.println(level);
  }
  delay(10);
}
