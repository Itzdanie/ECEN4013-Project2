// Battery voltage test (divider on A3 reads half of BAT).
// With USB plugged in you are reading the charger voltage, about 4.2 V.
// Serial Monitor: 115200. No libraries needed.

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  for (int i = 0; i < 8; i++) {   // first reads after boot are low
    analogRead(A3);
    delay(5);
  }
}

void loop() {
  float volts = analogRead(A3) * 3.3 / 4095.0 * 2.0;
  Serial.print("Battery (V): ");
  Serial.println(volts);
  delay(1000);
}
