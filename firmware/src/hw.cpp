#include <Arduino.h>
#include <Wire.h>
#include "board.h"
#include "convoy.h"
#include "hw.h"

#if HAS_PMU
#include <XPowersLib.h>
static XPowersLibInterface* pmu = nullptr;
#endif

#if HAS_GPS
#include <TinyGPS++.h>
static TinyGPSPlus gps;
static int64_t s_lastGpsCfg = -58000000LL;   // first setup ~2 s after boot, then every minute
static int64_t s_lastGpsLog = 0;
static uint32_t s_fixCount = 0;

static void ubxSend(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
  uint8_t hdr[6] = {0xB5, 0x62, cls, id, (uint8_t)len, (uint8_t)(len >> 8)};
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 6; i++) { a += hdr[i]; b += a; }
  for (uint16_t i = 0; i < len; i++) { a += payload[i]; b += a; }
  Serial1.write(hdr, sizeof(hdr));
  Serial1.write(payload, len);
  Serial1.write(a);
  Serial1.write(b);
}

// u-blox setup (NEO-6M/M8N, BN-220/880): 5 fixes per second, automotive
// motion model, and only the RMC + GGA sentences so 5 Hz fits in 9600 baud.
// Other makes of module ignore these. Settings live in the module's RAM, so
// they are re-sent every minute in case the module was power-cycled.
static void gpsConfigure() {
  static const uint8_t unused[] = {0x01, 0x02, 0x03, 0x05};  // GLL, GSA, GSV, VTG
  for (uint8_t id : unused) {
    const uint8_t msg[3] = {0xF0, id, 0};                   // CFG-MSG: rate 0
    ubxSend(0x06, 0x01, msg, sizeof(msg));
  }
  const uint8_t rate[6] = {200, 0, 1, 0, 1, 0};             // CFG-RATE: 200 ms, GPS time
  ubxSend(0x06, 0x08, rate, sizeof(rate));
  uint8_t nav5[36] = {0};                                   // CFG-NAV5
  nav5[0] = 0x01;                                           // apply dynamic model only
  nav5[2] = 4;                                              // automotive
  ubxSend(0x06, 0x24, nav5, sizeof(nav5));
}
#endif

#if HAS_PMU
static void initPmu() {
  Wire.begin(I2C_SDA, I2C_SCL);
  pmu = new XPowersAXP2101(Wire, I2C_SDA, I2C_SCL);
  if (pmu->init()) {
    // T-Beam v1.2: ALDO2 = LoRa, ALDO3 = GPS
    pmu->setPowerChannelVoltage(XPOWERS_ALDO2, 3300);
    pmu->enablePowerOutput(XPOWERS_ALDO2);
    pmu->setPowerChannelVoltage(XPOWERS_ALDO3, 3300);
    pmu->enablePowerOutput(XPOWERS_ALDO3);
  } else {
    delete pmu;
    pmu = new XPowersAXP192(Wire, I2C_SDA, I2C_SCL);
    if (!pmu->init()) {
      Serial.println("no PMU found");
      delete pmu;
      pmu = nullptr;
      return;
    }
    // T-Beam v1.0/1.1: LDO2 = LoRa, LDO3 = GPS, DCDC1 = OLED/header
    pmu->setPowerChannelVoltage(XPOWERS_LDO2, 3300);
    pmu->enablePowerOutput(XPOWERS_LDO2);
    pmu->setPowerChannelVoltage(XPOWERS_LDO3, 3300);
    pmu->enablePowerOutput(XPOWERS_LDO3);
    pmu->setPowerChannelVoltage(XPOWERS_DCDC1, 3300);
    pmu->enablePowerOutput(XPOWERS_DCDC1);
  }
  pmu->enableBattDetection();
  pmu->enableBattVoltageMeasure();
  delay(50);  // let the LoRa rail settle
}
#endif

void hw_init() {
#ifdef VEXT_PIN
  pinMode(VEXT_PIN, OUTPUT);
  digitalWrite(VEXT_PIN, LOW);
  delay(50);
#endif
#if HAS_PMU
  initPmu();
#endif
#if HAS_GPS
  Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
#endif
}

void hw_poll(int64_t now) {
#if HAS_GPS
  if (now - s_lastGpsCfg > 60000000LL) {
    gpsConfigure();
    s_lastGpsCfg = now;
  }
  while (Serial1.available()) gps.encode(Serial1.read());
  if (now - s_lastGpsLog > 10000000LL) {
    // e.g. "gps: 9 sats, 5.0 fixes/s" (0 chars = no module wired, or wrong TX/RX)
    Serial.printf("gps: %lu chars, %d sats, %.1f fixes/s\n", (unsigned long)gps.charsProcessed(),
                  gps.satellites.isValid() ? (int)gps.satellites.value() : 0,
                  s_fixCount / ((now - s_lastGpsLog) / 1e6));
    s_lastGpsLog = now;
    s_fixCount = 0;
  }
  if (gps.location.isUpdated() && gps.location.isValid()) {
    OwnFix f;
    f.valid     = true;
    f.lat       = (int32_t)(gps.location.lat() * 1e7);
    f.lon       = (int32_t)(gps.location.lng() * 1e7);
    f.speedCms  = gps.speed.isValid() ? (uint16_t)min(gps.speed.mps() * 100.0, 65535.0) : 0;
    f.heading   = gps.course.isValid() ? (uint8_t)(gps.course.deg() * 256.0 / 360.0) : 0;
    f.accuracy  = gps.hdop.isValid() ? (uint8_t)min(gps.hdop.hdop() * 5.0, 254.0) : ACC_UNKNOWN;
    f.phoneBatt = BATT_UNKNOWN;
    f.alert     = false;
    f.fixTimeUs = now - (int64_t)gps.location.age() * 1000;
    s_fixCount++;
    lock();
    g_gpsFix = f;
    unlock();
  }
#else
  (void)now;
#endif
}

// Rough single-cell LiPo discharge curve.
static uint8_t lipoPercent(float mv) {
  static const float v[] = {3300, 3500, 3600, 3700, 3800, 3900, 4000, 4100, 4200};
  static const float p[] = {0,    3,    10,   25,   45,   62,   78,   90,   100};
  if (mv <= v[0]) return 0;
  for (int i = 1; i < 9; i++) {
    if (mv <= v[i]) return (uint8_t)(p[i - 1] + (p[i] - p[i - 1]) * (mv - v[i - 1]) / (v[i] - v[i - 1]));
  }
  return 100;
}

#ifdef BATT_ADC_PIN
static float readBattMv() {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(BATT_ADC_PIN);
  return sum / 8.0f * BATT_ADC_MULT;
}
#endif

uint8_t hw_batteryPercent() {
#if HAS_PMU
  if (!pmu || !pmu->isBatteryConnect()) return BATT_UNKNOWN;
  int pct = pmu->getBatteryPercent();
  return pct < 0 ? BATT_UNKNOWN : (uint8_t)min(pct, 100);
#elif defined(BATT_ADC_PIN)
  float mv;
  #ifdef BATT_ADC_CTRL
    // The enable polarity differs between Heltec V3 revisions: try both.
    pinMode(BATT_ADC_CTRL, OUTPUT);
    digitalWrite(BATT_ADC_CTRL, LOW);
    delay(10);
    mv = readBattMv();
    if (mv < 3000) {
      digitalWrite(BATT_ADC_CTRL, HIGH);
      delay(10);
      mv = max(mv, readBattMv());
    }
    pinMode(BATT_ADC_CTRL, INPUT);
  #else
    mv = readBattMv();
  #endif
  return mv < 3000 ? BATT_UNKNOWN : lipoPercent(mv);
#else
  return BATT_UNKNOWN;
#endif
}
