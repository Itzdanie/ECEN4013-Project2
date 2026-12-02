// Bluetooth test (HC-06 on Serial1). Do NOT connect over Bluetooth while this runs:
// the HC-06 only answers "AT" when nothing is paired to it (LED blinking).
// Serial Monitor: 115200. No libraries needed.

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200);
}

void loop() {
  while (Serial1.available()) Serial1.read();
  Serial1.print("AT");                          // no line ending
  delay(1500);

  String reply;
  while (Serial1.available()) reply += (char)Serial1.read();

  if (reply.indexOf("OK") >= 0) Serial.println("HC-06 OK at 115200");
  else Serial.println("No reply (check wiring, baud rate, and that nothing is connected)");
  delay(1500);
}
