// microSD test: writes a line, then lists the files on the card.
// Serial Monitor: 115200. Library: SdFat - Adafruit Fork
#include <SPI.h>
#include <SdFat.h>

SdFat32 sd;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 8000) delay(10);

  if (!sd.begin(SdSpiConfig(23, DEDICATED_SPI, SD_SCK_MHZ(16), &SPI1))) {
    Serial.println("SD failed. Reseat the card and press Reset.");
    return;
  }

  File32 f = sd.open("TEST.TXT", O_WRONLY | O_CREAT | O_APPEND);
  if (!f) {
    Serial.println("Could not write to the card");
    return;
  }
  f.println("SD test OK");
  f.close();
  Serial.println("Wrote TEST.TXT. Files on card:");
  sd.ls(&Serial, LS_SIZE);
}

void loop() {}
