#include <Arduino.h>
#include <math.h>
#include "board.h"
#include "convoy.h"
#include "hw.h"
#include "ui.h"

#if HAS_OLED
#include <U8g2lib.h>
#ifdef OLED_RST
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, OLED_RST, OLED_SCL, OLED_SDA);
#else
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, OLED_SCL, OLED_SDA);
#endif
#endif

#define USE_MILES 1
#define LOST_US   15000000LL
#define MSG_SHOW_US 20000000LL

static uint8_t s_page = 0;
static int64_t s_msgDismissed = 0;   // receivedUs of the message the user dismissed

static void distBearing(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2, float* metres, float* bearingDeg) {
  const float k = 1e-7f * (float)M_PI / 180.0f;
  float mLat = (lat1 + lat2) * 0.5f * k;
  float x = (lon2 - lon1) * k * cosf(mLat);
  float y = (lat2 - lat1) * k;
  *metres = 6371000.0f * sqrtf(x * x + y * y);
  float b = atan2f(x, y) * 180.0f / (float)M_PI;
  *bearingDeg = b < 0 ? b + 360.0f : b;
}

static void fmtDist(char* out, size_t n, float m) {
#if USE_MILES
  float mi = m / 1609.34f;
  if (mi < 0.1f) snprintf(out, n, "%dy", (int)(m * 1.0936f));
  else if (mi < 10) snprintf(out, n, "%.1fmi", mi);
  else snprintf(out, n, "%dmi", (int)mi);
#else
  if (m < 1000) snprintf(out, n, "%dm", (int)m);
  else snprintf(out, n, "%.1fkm", m / 1000);
#endif
}

// Direction as a clock position relative to our heading when moving,
// otherwise as a compass point.
static void fmtDir(char* out, size_t n, float bearing, bool moving, float heading) {
  if (moving) {
    int h = (int)lroundf(fmodf(bearing - heading + 360.0f, 360.0f) / 30.0f) % 12;
    snprintf(out, n, "%d", h == 0 ? 12 : h);
    strlcat(out, "h", n);
  } else {
    static const char* pts[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
    snprintf(out, n, "%s", pts[(int)lroundf(bearing / 45.0f) % 8]);
  }
}

#if HAS_OLED
static bool messageShowing(const Message& m, int64_t now) {
  return m.receivedUs != 0 && m.receivedUs != s_msgDismissed && now - m.receivedUs < MSG_SHOW_US;
}

// Full-screen message: sender on top, text word-wrapped in a large font.
static void drawMessage(const Message& m, const char* from) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_5x8_tf);
  char head[32];
  snprintf(head, sizeof(head), "MESSAGE from %s", from);
  u8g2.drawStr(0, 7, head);
  u8g2.drawHLine(0, 9, 128);

  u8g2.setFont(u8g2_font_9x15_tf);
  const int cols = 14, rows = 3;
  const char* p = m.text;
  for (int row = 0; row < rows && *p; row++) {
    while (*p == ' ') p++;
    int n = strnlen(p, cols);
    if (p[n] != 0 && n == cols) {
      int sp = n;
      while (sp > 0 && p[sp] != ' ') sp--;
      if (sp > 0) n = sp;   // break at the last space that fits
    }
    char line[cols + 1];
    memcpy(line, p, n);
    line[n] = 0;
    u8g2.drawStr(0, 24 + row * 16, line);
    p += n;
  }
  u8g2.sendBuffer();
}

static void draw(int64_t now) {
  NodeInfo nodes[NUM_SLOTS];
  OwnFix p, g;
  lock();
  memcpy(nodes, g_nodes, sizeof(nodes));
  p = g_phoneFix;
  g = g_gpsFix;
  Message msg = g_lastMsg;
  Waypoint wpt = g_wpt;
  unlock();
  if (messageShowing(msg, now)) {
    const char* from = nodes[msg.origin].name[0] ? nodes[msg.origin].name : "?";
    drawMessage(msg, from);
    return;
  }
  OwnFix me = (g.valid && (!p.valid || g.fixTimeUs > p.fixTimeUs)) ? g : p;
  bool haveFix = me.valid && now - me.fixTimeUs < 30000000LL;
  bool moving = haveFix && me.speedCms > 300;
  float myHeading = me.heading * 360.0f / 256.0f;

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_5x8_tf);
  char line[40], batt[6];
  if (g_status.batt == BATT_UNKNOWN) strcpy(batt, "--");
  else snprintf(batt, sizeof(batt), "%u%%", g_status.batt);
  const char* state = !g_status.radioOk ? "RADIO!" : g_status.slotConflict ? "CLASH!" : g_status.synced ? "sync" : "lead";
  snprintf(line, sizeof(line), "%u %-8.8s %4s %s%s%s", g_cfg.slot + 1, g_cfg.name, batt, state,
           g_status.bleConnected ? " B" : "", haveFix ? "" : " NOFIX");
  u8g2.drawStr(0, 7, line);
  u8g2.drawHLine(0, 9, 128);

  int listed[NUM_SLOTS], count = 0;
  for (int s = 0; s < NUM_SLOTS; s++)
    if (s != g_cfg.slot && nodes[s].known) listed[count++] = s;
  bool showWpt = wpt.known && wpt.active;
  const int perPage = showWpt ? 5 : 6;   // the waypoint takes the bottom line
  int pages = max(1, (count + perPage - 1) / perPage);
  int first = (s_page % pages) * perPage;

  if (count == 0) u8g2.drawStr(0, 24, "No other units heard");
  for (int i = first, row = 0; i < count && row < perPage; i++, row++) {
    const NodeInfo& n = nodes[listed[i]];
    int64_t age = now - n.lastHeardUs;
    char name[10], dist[8] = "", dir[4] = "", ago[5] = "";
    snprintf(name, sizeof(name), "%s%s", (n.pos.flags & PF_ALERT) ? "!" : "", n.name[0] ? n.name : "?");
    if (age > LOST_US) {
      strcpy(dist, "LOST");
    } else if (haveFix && (n.pos.flags & PF_HAS_FIX)) {
      float m, b;
      distBearing(me.lat, me.lon, n.pos.lat, n.pos.lon, &m, &b);
      fmtDist(dist, sizeof(dist), m);
      fmtDir(dir, sizeof(dir), b, moving, myHeading);
    } else if (!(n.pos.flags & PF_HAS_FIX)) {
      strcpy(dist, "nofix");
    }
    if (age >= 2000000LL) snprintf(ago, sizeof(ago), "%ds", (int)min<int64_t>(age / 1000000, 99));
    snprintf(line, sizeof(line), "%d %-8.8s %5s %3s %3s%s", listed[i] + 1, name, dist, dir, ago,
             n.via != VIA_DIRECT ? "r" : "");
    u8g2.drawStr(0, 18 + row * 9, line);
  }
  if (showWpt) {
    char dist[8] = "", dir[4] = "";
    if (haveFix) {
      float m, b;
      distBearing(me.lat, me.lon, wpt.lat, wpt.lon, &m, &b);
      fmtDist(dist, sizeof(dist), m);
      fmtDir(dir, sizeof(dir), b, moving, myHeading);
    }
    u8g2.drawHLine(0, 56, 128);
    snprintf(line, sizeof(line), "WP %-10.10s %5s %3s", wpt.label[0] ? wpt.label : "pin", dist, dir);
    u8g2.drawStr(0, 64, line);
  }
  u8g2.sendBuffer();
}
#endif

static void uiTask(void*) {
#if HAS_OLED
  u8g2.begin();
#endif
#ifdef BUTTON_PIN
  pinMode(BUTTON_PIN, (BUTTON_PIN >= 34 && BUTTON_PIN <= 39) ? INPUT : INPUT_PULLUP);
  int64_t pressedAt = 0;
  bool longFired = false;
#endif
  int64_t lastDraw = 0, lastBatt = -60000000LL;

  for (;;) {
    int64_t now = esp_timer_get_time();

#ifdef BUTTON_PIN
    bool down = digitalRead(BUTTON_PIN) == LOW;
    if (down && pressedAt == 0) { pressedAt = now; longFired = false; }
    if (down && !longFired && now - pressedAt > 1500000LL) {
      g_alertToggle = true;   // long press: toggle the "need to stop" alert
      longFired = true;
    }
    if (!down && pressedAt != 0) {
      if (!longFired) {
        // Short press: dismiss a message, otherwise next page.
        lock();
        Message m = g_lastMsg;
        unlock();
        if (messageShowing(m, now)) s_msgDismissed = m.receivedUs;
        else s_page++;
        lastDraw = 0;
      }
      pressedAt = 0;
    }
#endif

    if (now - lastBatt > 10000000LL) {
      g_status.batt = hw_batteryPercent();
      lastBatt = now;
    }
#if HAS_OLED
    if (now - lastDraw > 500000LL) {
      draw(now);
      lastDraw = now;
    }
#endif
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void ui_start() {
  // Core 0, low priority: keeps slow I2C display updates away from radio timing.
  xTaskCreatePinnedToCore(uiTask, "ui", 6144, nullptr, 1, nullptr, 0);
}
