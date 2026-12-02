// GPS test (PA1010D on I2C). Take it outside or near a window.
// Serial Monitor: 115200. Library: Adafruit GPS
#include <Wire.h>
#include <Adafruit_GPS.h>

const int PIN_GPS_RST = 10;   // must be HIGH or the GPS stays in reset
Adafruit_GPS GPS(&Wire);
uint32_t lastPrint = 0;

void setup() {
  Serial.begin(115200);
  pinMode(PIN_GPS_RST, OUTPUT);
  digitalWrite(PIN_GPS_RST, HIGH);
  delay(1000);

  Wire.begin();
  Wire.setClock(100000);
  if (!GPS.begin(0x10)) Serial.println("GPS not found");
  GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
  GPS.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ);
}

void loop() {
  GPS.read();
  if (GPS.newNMEAreceived()) GPS.parse(GPS.lastNMEA());

  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.print("Fix: ");
    Serial.print(GPS.fix ? "YES" : "no");
    Serial.print("  Satellites: ");
    Serial.print((int)GPS.satellites);
    if (GPS.fix) {
      Serial.print("  Lat: ");
      Serial.print(GPS.latitudeDegrees, 6);
      Serial.print("  Lon: ");
      Serial.print(GPS.longitudeDegrees, 6);
      Serial.print("  Elevation (m): ");
      Serial.print(GPS.altitude, 1);
    }
    Serial.println();
  }
}
