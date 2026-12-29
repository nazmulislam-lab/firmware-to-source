// Blinks SOS on the built-in LED.
const char *message = "sos";
const char *codes[] = {"...", "---"};

void flash(int ms) {
  digitalWrite(LED_BUILTIN, HIGH);
  delay(ms);
  digitalWrite(LED_BUILTIN, LOW);
  delay(60);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  for (int i = 0; message[i]; i++) {
    const char *c = codes[message[i] == 'o'];
    for (int k = 0; c[k]; k++) flash(c[k] == '.' ? 50 : 150);
    delay(120);
  }
  delay(500);
}
