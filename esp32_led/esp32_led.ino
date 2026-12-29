// Flag detector LED: the laptop sends L/C/R/G (flag seen) or '0' (no flag) over USB.
// 'T' blinks the LED 5 times as a test.
// Wiring: D13 -> 220/330 ohm resistor -> LED long leg, LED short leg -> GND
const int LED_PIN = 13;
const unsigned long TIMEOUT_MS = 1000;  // LED off if the laptop goes quiet

unsigned long lastCommand = 0;
bool ledOn = false;

void setLed(bool on) {
  digitalWrite(LED_PIN, on ? HIGH : LOW);
  if (on != ledOn) Serial.println(on ? "LED ON" : "LED OFF");
  ledOn = on;
}

void selfTest() {
  for (int i = 0; i < 5; i++) {
    digitalWrite(LED_PIN, HIGH); delay(300);
    digitalWrite(LED_PIN, LOW);  delay(300);
  }
  ledOn = false;
  Serial.println("READY");
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  selfTest();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c && strchr("01LCRG", c)) { lastCommand = millis(); setLed(c != '0'); }
    else if (c == 'T') selfTest();
  }
  if (ledOn && millis() - lastCommand > TIMEOUT_MS) setLed(false);
}
