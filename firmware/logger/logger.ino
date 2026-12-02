// ECEN 4013 Project 2 - main logger firmware
// Board: Adafruit Feather RP2040 Adalogger (Earle Philhower core)
// Core 1 reads the GPS and IMU. Core 0 writes CSV rows to USB, Bluetooth and SD at 5 Hz.
// Serial commands: m = mag calibration, r = reset mag cal, c = battery raw, s = status, h = help
// LED: green = GPS fix, amber blink = searching, magenta flash = fault,
//      red flash = low battery, solid red = battery critical (SD closed)

#include <Wire.h>
#include <SPI.h>
#include <SdFat.h>
#include <Adafruit_GPS.h>
#include <Adafruit_LSM6DSOX.h>
#include <Adafruit_LIS3MDL.h>
#include <Adafruit_NeoPixel.h>
#include <pico/mutex.h>

// Pins
const int PIN_GPS_RST = 10;   // must be driven HIGH
const int PIN_GPS_PPS = 9;
const int PIN_VBAT    = A3;   // BAT / 2
const int PIN_SD_CS   = 23;
const int PIN_SD_DET  = 16;   // HIGH = card inserted
const int PIN_PIXEL   = 17;

// Settings
const uint32_t ROW_MS       = 200;
const uint32_t I2C_HZ       = 100000;
const float    BAT_CAL      = 1.000f;   // meter reading / logged reading
const float    BAT_WARN     = 3.50f;
const float    BAT_CRIT     = 3.40f;
const uint32_t GPS_STALE_MS = 2000;
const uint32_t BT_HEADER_MS = 30000;
const uint32_t MAGCAL_MS    = 60000;
const uint32_t SD_RETRY_MS  = 30000;
const float MAG_SIGN_X = 1.0f, MAG_SIGN_Y = 1.0f, MAG_SIGN_Z = 1.0f;

const char *CSV_HEADER =
  "Date,Time,Satellites,Latitude,Longitude,Elevation MSL (m),"
  "X Accel (m/s^2),Y Accel (m/s^2),Z Accel (m/s^2),"
  "X Mag (uT),Y Mag (uT),Z Mag (uT),"
  "X Gyro (rad/s),Y Gyro (rad/s),Z Gyro (rad/s),"
  "Fix Quality,HDOP,Battery (V),Uptime (s)";

// Data shared between the cores
struct Sample {
  bool gpsOK, soxOK, magOK;
  uint32_t gpsLastMs;
  bool fix;
  uint8_t fixq, sats;
  int32_t latFixed, lonFixed;   // degrees * 1e7
  float alt, geoid, hdop;
  uint8_t yr, mo, dy, hh, mi, ss;
  uint16_t ms;
  bool imuValid, magValid;
  float ax, ay, az, gx, gy, gz;
  float mx, my, mz;
  uint32_t tMs;
};

mutex_t dataLock;
struct LockInit { LockInit() { mutex_init(&dataLock); } } lockInit;  // before either core starts
Sample shared = {};
volatile bool core1Ready = false;

// Ring buffer: core 1 pushes samples, core 0 writes every one
const int RING_N = 16;
Sample ring[RING_N];
int ringHead = 0, ringTail = 0;

void pushSample(const Sample &x) {
  mutex_enter_blocking(&dataLock);
  ring[ringHead] = x;
  ringHead = (ringHead + 1) % RING_N;
  if (ringHead == ringTail) ringTail = (ringTail + 1) % RING_N;
  shared = x;
  mutex_exit(&dataLock);
}

bool popSample(Sample &x) {
  bool got = false;
  mutex_enter_blocking(&dataLock);
  if (ringTail != ringHead) { x = ring[ringTail]; ringTail = (ringTail + 1) % RING_N; got = true; }
  mutex_exit(&dataLock);
  return got;
}

Adafruit_GPS GPS(&Wire);
Adafruit_LSM6DSOX sox;
Adafruit_LIS3MDL mag;
Adafruit_NeoPixel pixel(1, PIN_PIXEL, NEO_GRB + NEO_KHZ800);
SdFat32 sd;
File32 logFile, evtFile;
bool sdOK = false, sdHalted = false;
uint32_t lastSdTry = 0;
int lastDet = -1;
char logName[16] = "";
int rowsSinceFlush = 0;
float magOff[3] = {0, 0, 0};

// ===================== Core 1: sensors =====================

// Send a GPS command and wait for it to be accepted (3 tries)
bool pmtkAck(const char *cmd, const char *ackTag) {
  for (int attempt = 0; attempt < 3; attempt++) {
    GPS.sendCommand(cmd);
    uint32_t t0 = millis();
    while (millis() - t0 < 700) {
      GPS.read();
      if (GPS.newNMEAreceived() && strstr(GPS.lastNMEA(), ackTag)) return true;
    }
  }
  return false;
}

volatile uint8_t gpsCfg = 0;   // 1 = RMC+GGA, 2 = 5 Hz output, 4 = 5 Hz fix

bool initGPS() {
  if (!GPS.begin(0x10)) return false;
  delay(1000);
  // Needed even over I2C: at 9600 baud the GPS drops 1 in 5 updates once it has a fix
  GPS.sendCommand(PMTK_SET_BAUD_115200);
  delay(300);
  uint8_t c = 0;
  if (pmtkAck(PMTK_SET_NMEA_OUTPUT_RMCGGA, "PMTK001,314,3")) c |= 1;
  if (pmtkAck(PMTK_SET_NMEA_UPDATE_5HZ,    "PMTK001,220,3")) c |= 2;
  if (pmtkAck(PMTK_API_SET_FIX_CTL_5HZ,    "PMTK001,300,3")) c |= 4;
  gpsCfg = c;
  return true;
}

bool initSOX() {
  if (!sox.begin_I2C(0x6A, &Wire)) return false;
  sox.setAccelRange(LSM6DS_ACCEL_RANGE_4_G);
  sox.setGyroRange(LSM6DS_GYRO_RANGE_500_DPS);
  sox.setAccelDataRate(LSM6DS_RATE_104_HZ);
  sox.setGyroDataRate(LSM6DS_RATE_104_HZ);
  return true;
}

bool initMAG() {
  if (!mag.begin_I2C(0x1C, &Wire)) return false;
  mag.setPerformanceMode(LIS3MDL_ULTRAHIGHMODE);
  mag.setOperationMode(LIS3MDL_CONTINUOUSMODE);
  mag.setDataRate(LIS3MDL_DATARATE_80_HZ);
  mag.setRange(LIS3MDL_RANGE_4_GAUSS);
  return true;
}

bool retryInit(bool (*fn)()) {
  for (int i = 0; i < 20; i++) {
    if (fn()) return true;
    delay(100);
  }
  return false;
}

void setup1() {
  pinMode(PIN_GPS_RST, OUTPUT);
  digitalWrite(PIN_GPS_RST, HIGH);
  pinMode(PIN_GPS_PPS, INPUT);
  delay(500);

  Wire.begin();
  Wire.setClock(I2C_HZ);

  bool g = retryInit(initGPS);
  bool s = retryInit(initSOX);
  bool m = retryInit(initMAG);

  mutex_enter_blocking(&dataLock);
  shared.gpsOK = g; shared.soxOK = s; shared.magOK = m;
  mutex_exit(&dataLock);
  core1Ready = true;
}

Sample cur = {};
// GPS sentence counts for the last second (shown by the 's' command)
volatile uint16_t cntRMC = 0, cntGGA = 0, cntOther = 0, cntBad = 0, cntEmit = 0;
uint16_t accRMC = 0, accGGA = 0, accOther = 0, accBad = 0, accEmit = 0;
uint32_t cntStart = 0;
uint32_t lastPush = 0, lastGpsEpochPush = 0;
uint32_t epochKey = 0xFFFFFFFF;
bool gotRMC = false, gotGGA = false;

void readIMU(Sample &x) {
  sensors_event_t a, g, t, m;
  x.imuValid = x.soxOK && sox.getEvent(&a, &g, &t);
  if (x.imuValid) {
    x.ax = a.acceleration.x; x.ay = a.acceleration.y; x.az = a.acceleration.z;
    x.gx = g.gyro.x;         x.gy = g.gyro.y;         x.gz = g.gyro.z;
  }
  x.magValid = x.magOK && mag.getEvent(&m);
  if (x.magValid) { x.mx = m.magnetic.x; x.my = m.magnetic.y; x.mz = m.magnetic.z; }
}

void emit() {
  readIMU(cur);
  cur.tMs = millis();
  pushSample(cur);
  lastPush = cur.tMs;
}

void loop1() {
  static bool first = true;
  if (first) {                   // copy the init flags from setup1()
    first = false;
    mutex_enter_blocking(&dataLock); cur = shared; mutex_exit(&dataLock);
  }

  if (cur.gpsOK) {
    for (int i = 0; i < 96; i++) {
      GPS.read();
      if (!GPS.newNMEAreceived()) continue;
      char *nmea = GPS.lastNMEA();
      bool isRMC = strstr(nmea, "RMC") != nullptr;
      bool isGGA = strstr(nmea, "GGA") != nullptr;
      if (isRMC) accRMC++; else if (isGGA) accGGA++; else accOther++;
      bool parsed = GPS.parse(nmea);
      if (!parsed && (isRMC || isGGA)) accBad++;
      if (parsed) {
        int32_t la = labs(GPS.latitude_fixed), lo = labs(GPS.longitude_fixed);
        if (GPS.latitudeDegrees  < 0) la = -la;
        if (GPS.longitudeDegrees < 0) lo = -lo;
        cur.gpsLastMs = millis();
        cur.fix = GPS.fix;
        cur.fixq = GPS.fixquality;
        cur.sats = GPS.satellites;
        cur.latFixed = la; cur.lonFixed = lo;
        cur.alt = GPS.altitude; cur.geoid = GPS.geoidheight; cur.hdop = GPS.HDOP;
        cur.yr = GPS.year; cur.mo = GPS.month; cur.dy = GPS.day;
        cur.hh = GPS.hour; cur.mi = GPS.minute; cur.ss = GPS.seconds;
        cur.ms = GPS.milliseconds;

        // One row per GPS update: wait for both RMC and GGA with the same time
        uint32_t key = ((uint32_t)cur.hh * 3600UL + cur.mi * 60UL + cur.ss) * 1000UL + cur.ms;
        if (key != epochKey) { epochKey = key; gotRMC = gotGGA = false; }
        gotRMC |= isRMC; gotGGA |= isGGA;
        if (gotRMC && gotGGA) {
          gotRMC = gotGGA = false;
          epochKey = 0xFFFFFFFE;   // not a real time: this update is done
          emit();
          accEmit++;
          lastGpsEpochPush = lastPush;
        }
      }
      break;                   // one sentence per pass so the timers below still run
    }
  }

  if (millis() - cntStart >= 1000) {
    cntStart = millis();
    cntRMC = accRMC; cntGGA = accGGA; cntOther = accOther; cntBad = accBad; cntEmit = accEmit;
    accRMC = accGGA = accOther = accBad = accEmit = 0;
  }

  // Backup timer if the GPS goes quiet
  // While GPS drives the rows, wait 1 s so a slightly late update isn't doubled
  bool gpsDriving = (millis() - lastGpsEpochPush) < 1000 && lastGpsEpochPush != 0;
  uint32_t timeout = gpsDriving ? 1000 : ROW_MS;
  if (millis() - lastPush >= timeout) emit();
}

// ===================== Core 0: outputs =====================

void setPixel(uint8_t r, uint8_t g, uint8_t b) {
  pixel.setPixelColor(0, pixel.Color(r, g, b));
  pixel.show();
}

// Never block if nothing is reading USB
void usbWrite(const char *s) {
  size_t n = strlen(s);
  if (Serial && (size_t)Serial.availableForWrite() >= n + 2) Serial.println(s);
}

void sendAll(const char *s) {
  usbWrite(s);
  Serial1.println(s);
}

// Log a '#' message to USB, Bluetooth and EVENTS.TXT
void event(const char *fmt, ...) {
  char body[160], line[190];
  va_list ap; va_start(ap, fmt); vsnprintf(body, sizeof(body), fmt, ap); va_end(ap);
  snprintf(line, sizeof(line), "# %.1f s: %s", millis() / 1000.0f, body);
  sendAll(line);
  if (sdOK && !sdHalted && evtFile) { evtFile.println(line); evtFile.flush(); }
}

void fmtCoord(char *out, size_t len, int32_t fixed) {
  int32_t v = fixed / 10;
  const char *sign = v < 0 ? "-" : "";
  if (v < 0) v = -v;
  snprintf(out, len, "%s%ld.%06ld", sign, (long)(v / 1000000), (long)(v % 1000000));
}

bool loadMagCal() {
  File32 f = sd.open("MAGCAL.TXT", O_RDONLY);
  if (!f) return false;
  char buf[64] = {0};
  f.read(buf, sizeof(buf) - 1);
  f.close();
  char *p = buf, *e;
  float v[3];
  for (int i = 0; i < 3; i++) {
    v[i] = strtof(p, &e);
    if (e == p) return false;
    p = e;
  }
  for (int i = 0; i < 3; i++) magOff[i] = v[i];
  return true;
}

void saveMagCal() {
  if (!sdOK || sdHalted) return;
  File32 f = sd.open("MAGCAL.TXT", O_WRONLY | O_CREAT | O_TRUNC);
  if (!f) return;
  f.printf("%.3f %.3f %.3f\n", magOff[0], magOff[1], magOff[2]);
  f.close();
}

bool magCalActive = false;
uint32_t magCalStart = 0;
float mMin[3], mMax[3];

void startMagCal() {
  magCalActive = true;
  magCalStart = millis();
  for (int i = 0; i < 3; i++) { mMin[i] = 1e9f; mMax[i] = -1e9f; }
  event("MAG CAL started: rotate the board slowly through every orientation for 60 s, away from metal");
}

void updateMagCal(const Sample &s) {
  if (!magCalActive) return;
  if (s.magValid) {
    float r[3] = { s.mx, s.my, s.mz };
    for (int i = 0; i < 3; i++) { mMin[i] = fminf(mMin[i], r[i]); mMax[i] = fmaxf(mMax[i], r[i]); }
  }
  if (millis() - magCalStart < MAGCAL_MS) return;
  magCalActive = false;
  float span[3];
  for (int i = 0; i < 3; i++) span[i] = mMax[i] - mMin[i];
  if (span[0] < 40 || span[1] < 40 || span[2] < 40) {
    event("MAG CAL rejected: spans X %.1f Y %.1f Z %.1f uT (need > 40 each). Rotate more and retry 'm'",
          span[0], span[1], span[2]);
    return;
  }
  for (int i = 0; i < 3; i++) magOff[i] = (mMax[i] + mMin[i]) / 2.0f;
  saveMagCal();
  event("MAG CAL done: offsets X %.2f Y %.2f Z %.2f uT (spans %.1f %.1f %.1f). Saved to MAGCAL.TXT",
        magOff[0], magOff[1], magOff[2], span[0], span[1], span[2]);
}

bool openLog() {
  for (int i = 0; i < 1000; i++) {
    snprintf(logName, sizeof(logName), "LOG%03d.CSV", i);
    if (!sd.exists(logName)) {
      logFile = sd.open(logName, O_WRONLY | O_CREAT | O_EXCL);
      if (!logFile) return false;
      logFile.println(CSV_HEADER);
      logFile.flush();
      return true;
    }
  }
  return false;
}

void trySD() {
  lastSdTry = millis();
  if (logFile) logFile.close();
  if (evtFile) evtFile.close();
  if (digitalRead(PIN_SD_DET) == LOW) { sdOK = false; return; }
  if (!sd.begin(SdSpiConfig(PIN_SD_CS, DEDICATED_SPI, SD_SCK_MHZ(16), &SPI1))) {
    sd.end();
    sdOK = false;
    return;
  }
  evtFile = sd.open("EVENTS.TXT", O_WRONLY | O_CREAT | O_APPEND);
  sdOK = openLog();
  if (sdOK) {
    evtFile.println("---------------- power-up / card inserted ----------------");
    evtFile.flush();
    if (loadMagCal()) event("Loaded MAGCAL.TXT offsets X %.2f Y %.2f Z %.2f", magOff[0], magOff[1], magOff[2]);
    event("SD ok, logging to %s", logName);
  }
}

float vbat = 4.0f;
int critCount = 0, warnCount = 0;
bool batWarn = false, batCrit = false;

float readBattery() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(PIN_VBAT);
  return (sum / 16.0f) * 3.3f / 4095.0f * 2.0f * BAT_CAL;
}

void checkBattery() {
  vbat = readBattery();
  if (millis() < 4000) return;   // ignore start-up readings
  if (vbat <= BAT_CRIT) critCount++; else critCount = 0;
  if (vbat <  BAT_WARN) warnCount++; else warnCount = 0;
  if (!batWarn && warnCount >= 3) { batWarn = true; event("LOW BATTERY %.2f V", vbat); }
  if (batWarn && vbat > BAT_WARN + 0.10f) batWarn = false;
  if (!batCrit && critCount >= 3) {
    batCrit = true;
    event("BATTERY CRITICAL %.2f V: closing SD files", vbat);
    if (sdOK) { logFile.close(); evtFile.close(); }
    sdHalted = true;
  }
}

void statusSummary(const Sample &s) {
  bool gpsAlive = s.gpsOK && (millis() - s.gpsLastMs < GPS_STALE_MS);
  event("STATUS cardDetect:%s GPS:%s(%s) IMU:%s MAG:%s SD:%s file:%s VBAT %.2f V sats %d fixq %d HDOP %.2f magOff %.1f %.1f %.1f",
        digitalRead(PIN_SD_DET) ? "HIGH" : "LOW",
        s.gpsOK ? "ok" : "FAIL", gpsAlive ? "alive" : "silent",
        s.soxOK ? "ok" : "FAIL", s.magOK ? "ok" : "FAIL",
        sdHalted ? "halted" : (sdOK ? "ok" : "none"), sdOK ? logName : "-",
        vbat, s.sats, s.fixq, s.hdop, magOff[0], magOff[1], magOff[2]);
  event("GPS last second: RMC %u, GGA %u, other %u, bad checksum %u, rows %u (want 5/5/0/0/5)",
        cntRMC, cntGGA, cntOther, cntBad, cntEmit);
}

void handleCmd(char c, const Sample &s) {
  switch (c) {
    case 'm': startMagCal(); break;
    case 'r':
      magOff[0] = magOff[1] = magOff[2] = 0;
      if (sdOK && !sdHalted) sd.remove("MAGCAL.TXT");
      event("Mag offsets reset to 0");
      break;
    case 'c': {
      float raw = readBattery() / BAT_CAL;
      event("CAL: uncalibrated VBAT = %.3f V. BAT_CAL = (meter reading) / %.3f", raw, raw);
      break;
    }
    case 's': statusSummary(s); break;
    case 'h': event("Commands: m = mag cal (60 s), r = reset mag cal, c = battery raw, s = status"); break;
    default: break;
  }
}

void setup() {
  Serial.begin(115200);    // no while(!Serial): must run without a computer
  Serial1.begin(115200);   // HC-06
  pinMode(PIN_SD_DET, INPUT_PULLUP);
  analogReadResolution(12);
  for (int i = 0; i < 8; i++) { readBattery(); delay(5); }
  vbat = readBattery();

  pixel.begin();
  pixel.setBrightness(25);
  setPixel(0, 0, 40);

  delay(250);
  for (int i = 0; i < 6 && !sdOK; i++) {   // card may not be ready right away
    trySD();
    if (!sdOK) delay(300);
  }
  uint32_t t0 = millis();
  while (!core1Ready && millis() - t0 < 12000) delay(10);

  Sample s;
  mutex_enter_blocking(&dataLock); s = shared; mutex_exit(&dataLock);
  event("Power-up. GPS:%s IMU:%s MAG:%s SD:%s", s.gpsOK ? "ok" : "FAIL", s.soxOK ? "ok" : "FAIL",
        s.magOK ? "ok" : "FAIL", sdOK ? "ok" : "none");
  if (s.gpsOK)
    event("GPS config acks: RMC+GGA only %s, 5 Hz output %s, 5 Hz fix %s",
          (gpsCfg & 1) ? "ok" : "NO ACK", (gpsCfg & 2) ? "ok" : "NO ACK", (gpsCfg & 4) ? "ok" : "NO ACK");
  sendAll(CSV_HEADER);
}

uint32_t lastBat = 0, lastBtHeader = 0;
bool hadFix = false, everFixed = false;
uint32_t fixLostAt = 0;

void writeRow(const Sample &s);

void loop() {
  Sample s;
  mutex_enter_blocking(&dataLock); s = shared; mutex_exit(&dataLock);

  while (Serial.available())  handleCmd((char)Serial.read(), s);
  while (Serial1.available()) handleCmd((char)Serial1.read(), s);

  uint32_t now = millis();

  if (now - lastBat >= 1000) { lastBat = now; checkBattery(); }

  // SD card removed or inserted
  if (!sdHalted) {
    if (sdOK && digitalRead(PIN_SD_DET) == LOW) {
      sdOK = false;
      event("SD card removed");
    } else if (!sdOK) {
      int det = digitalRead(PIN_SD_DET);
      bool inserted = (lastDet == 0 && det == 1);
      if (det == 1 && (inserted || now - lastSdTry > SD_RETRY_MS)) {
        if (inserted) delay(300);
        trySD();
        if (!sdOK) event("SD init failed (card-detect HIGH). Next retry in 30 s or on re-insert");
      }
      lastDet = det;
    }
  }

  // GPS fix gained or lost
  bool gpsAlive = s.gpsOK && (now - s.gpsLastMs < GPS_STALE_MS);
  bool fixNow = gpsAlive && s.fix;
  if (fixNow && !hadFix) {
    if (!everFixed) event("FIRST FIX after %.1f s: sats %d, fixq %d, HDOP %.2f", now / 1000.0f, s.sats, s.fixq, s.hdop);
    else            event("Fix regained after %.1f s without fix: sats %d", (now - fixLostAt) / 1000.0f, s.sats);
    everFixed = true;
  } else if (!fixNow && hadFix) {
    fixLostAt = now;
    event(gpsAlive ? "Fix lost (sats %d)" : "GPS stopped responding (sats %d)", s.sats);
  }
  hadFix = fixNow;

  updateMagCal(s);

  Sample x;
  while (popSample(x)) writeRow(x);

  // Status LED
  uint32_t ph2 = now % 2000, ph5 = now % 5000;
  bool fault = (core1Ready && (!s.gpsOK || !s.soxOK || !s.magOK)) || (!sdOK && !sdHalted);
  if (batCrit)                                    setPixel(255, 0, 0);
  else if (fault && ph2 < 250)                    setPixel(255, 0, 255);
  else if (batWarn && ph5 >= 2500 && ph5 < 2750)  setPixel(255, 0, 0);
  else if (fixNow)                                setPixel(0, 255, 0);
  else if ((now % 1000) < 500)                    setPixel(255, 100, 0);
  else                                            setPixel(0, 0, 0);
}

void writeRow(const Sample &s) {
  bool gpsAlive = s.gpsOK && (s.tMs - s.gpsLastMs < GPS_STALE_MS);
  bool fixNow = gpsAlive && s.fix;
  char row[300];
  int n = 0;

  if (gpsAlive && s.yr >= 24 && s.mo >= 1)
    n += snprintf(row + n, sizeof(row) - n, "20%02d-%02d-%02d,%02d:%02d:%02d.%03d,",
                  s.yr, s.mo, s.dy, s.hh, s.mi, s.ss, s.ms);
  else
    n += snprintf(row + n, sizeof(row) - n, ",,");

  n += snprintf(row + n, sizeof(row) - n, "%d,", gpsAlive ? s.sats : 0);
  if (fixNow) {
    char la[20], lo[20];
    fmtCoord(la, sizeof(la), s.latFixed);
    fmtCoord(lo, sizeof(lo), s.lonFixed);
    n += snprintf(row + n, sizeof(row) - n, "%s,%s,%.1f,", la, lo, s.alt);
  } else {
    n += snprintf(row + n, sizeof(row) - n, ",,,");
  }

  if (s.imuValid) n += snprintf(row + n, sizeof(row) - n, "%.3f,%.3f,%.3f,", s.ax, s.ay, s.az);
  else            n += snprintf(row + n, sizeof(row) - n, ",,,");
  if (s.magValid)
    n += snprintf(row + n, sizeof(row) - n, "%.3f,%.3f,%.3f,",
                  MAG_SIGN_X * (s.mx - magOff[0]), MAG_SIGN_Y * (s.my - magOff[1]), MAG_SIGN_Z * (s.mz - magOff[2]));
  else
    n += snprintf(row + n, sizeof(row) - n, ",,,");
  if (s.imuValid) n += snprintf(row + n, sizeof(row) - n, "%.3f,%.3f,%.3f,", s.gx, s.gy, s.gz);
  else            n += snprintf(row + n, sizeof(row) - n, ",,,");

  if (gpsAlive) n += snprintf(row + n, sizeof(row) - n, "%d,%.2f,", s.fixq, s.hdop);
  else          n += snprintf(row + n, sizeof(row) - n, ",,");
  n += snprintf(row + n, sizeof(row) - n, "%.2f,%.1f", vbat, s.tMs / 1000.0f);

  usbWrite(row);
  if (millis() - lastBtHeader >= BT_HEADER_MS) { lastBtHeader = millis(); Serial1.println(CSV_HEADER); }
  Serial1.println(row);
  if (sdOK && !sdHalted) {
    logFile.println(row);
    if (++rowsSinceFlush >= 5) { logFile.flush(); rowsSinceFlush = 0; }
  }
}
