// Temperature in degrees from an analog sensor, with a fan that switches on above a limit.
float smooth = 20.0;

float celsius(int raw) { return (raw * 5.0 / 1024.0 - 0.5) * 100.0; }

void setup() {
  Serial.begin(9600);
  pinMode(7, OUTPUT);
}

void loop() {
  smooth = smooth * 0.8 + celsius(analogRead(A1)) * 0.2;
  digitalWrite(7, smooth > 28.5);
  Serial.println(smooth, 1);
  delay(100);
}
