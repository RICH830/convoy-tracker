// Convoy Tracker firmware: fast position sharing between up to 8 cars over LoRa.
#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <Preferences.h>
#include <esp_timer.h>
#include <esp_system.h>
#include "board.h"
#include "protocol.h"
#include "convoy.h"
#include "hw.h"
#include "ble_link.h"
#include "ui.h"

#if RADIO_SX1262
SX1262 radio = new Module(LORA_CS, LORA_IRQ, LORA_RST, LORA_BUSY, SPI);
#else
SX1276 radio = new Module(LORA_CS, LORA_IRQ, LORA_RST, LORA_DIO1, SPI);
#endif

Config            g_cfg;
NodeInfo          g_nodes[NUM_SLOTS];
OwnFix            g_phoneFix;
OwnFix            g_gpsFix;
Status            g_status;
SemaphoreHandle_t g_lock;
volatile bool     g_cfgPending = false;
Config            g_cfgNew;
volatile bool     g_alertToggle = false;
Message           g_inbox[MSG_INBOX];
volatile uint8_t  g_inboxHead = 0;
Message           g_lastMsg;
volatile bool     g_outPending = false;
Message           g_outMsg;
Waypoint          g_wpt;
volatile bool     g_wptBleDirty = false;
volatile bool     g_wptPending = false;
Waypoint          g_wptNew;
DataItem          g_dataInbox[DATA_INBOX];
volatile uint8_t  g_dataInHead = 0;
DataItem          g_dataOut[DATA_OUTQ];
volatile uint8_t  g_dataOutHead = 0;

static Preferences prefs;

enum RadioState { ST_RX, ST_TX };
static RadioState s_state = ST_RX;
static volatile bool    s_irq = false;
static volatile int64_t s_irqTimeUs = 0;
static int64_t s_txStartUs = 0;
static int64_t s_lastTxUs = -FRAME_US;
static int64_t s_epochUs = 0;        // local time of a frame boundary
static int64_t s_txAllowedAt = 0;
static int64_t s_conflictUntil = 0;
static uint8_t s_relayCursor = 0;

// Extensions waiting to go out (messages and waypoints, ours and ones we pass on), oldest first.
struct OutExt { uint8_t ext; uint8_t len; uint8_t repeats; uint8_t data[EXT_MAX]; };
#define OUT_QUEUE 14
static OutExt  s_outQ[OUT_QUEUE];
static uint8_t s_outCount = 0;
static int64_t s_nextWptRefresh = 0;
static uint8_t s_msgId = 0;
static DataAssembler s_dataAsm;
static uint8_t s_dataOutTail = 0;
static uint8_t s_dataId = 0;
// Recently seen message ids per origin slot, to drop repeats. 0xFFFF = empty.
static uint16_t s_seen[NUM_SLOTS][4];
static uint8_t  s_seenPos[NUM_SLOTS];

static void IRAM_ATTR onRadioIrq() {
  s_irqTimeUs = esp_timer_get_time();
  s_irq = true;
}

// ---------------------------------------------------------------- config

static void loadConfig() {
  prefs.begin("convoy", true);
  uint64_t mac = ESP.getEfuseMac();
  uint8_t defSlot = (uint8_t)((mac >> 40) % NUM_SLOTS);
  g_cfg.netId   = prefs.getUChar("net", 42);
  g_cfg.slot    = prefs.getUChar("slot", defSlot) % NUM_SLOTS;
  g_cfg.txPower = prefs.getChar("pwr", TX_POWER_MAX);
  String name   = prefs.getString("name", "");
  prefs.end();
  if (name.length() == 0) name = String("Car ") + (g_cfg.slot + 1);
  strlcpy(g_cfg.name, name.c_str(), sizeof(g_cfg.name));
  if (g_cfg.txPower > TX_POWER_MAX) g_cfg.txPower = TX_POWER_MAX;
}

static void saveConfig() {
  prefs.begin("convoy", false);
  prefs.putUChar("net", g_cfg.netId);
  prefs.putUChar("slot", g_cfg.slot);
  prefs.putChar("pwr", g_cfg.txPower);
  prefs.putString("name", g_cfg.name);
  prefs.end();
}

static void applyPendingConfig() {
  if (!g_cfgPending) return;
  lock();
  Config c = g_cfgNew;
  g_cfgPending = false;
  bool netChanged = c.netId != g_cfg.netId;
  c.slot %= NUM_SLOTS;
  if (c.txPower > TX_POWER_MAX) c.txPower = TX_POWER_MAX;
  if (c.txPower < 0) c.txPower = 0;
  g_cfg = c;
  if (netChanged) {
    memset(g_nodes, 0, sizeof(g_nodes));
    memset(&g_wpt, 0, sizeof(g_wpt));
    g_wptBleDirty = true;
    s_dataAsm.reset();
  }
  unlock();
  radio.setOutputPower(g_cfg.txPower);
  saveConfig();
  ble_configChanged();
  Serial.printf("config: net %u slot %u name '%s' pwr %d\n", g_cfg.netId, g_cfg.slot + 1, g_cfg.name, g_cfg.txPower);
}

// ---------------------------------------------------------------- frame timing

static int64_t framePhase(int64_t t) {
  int64_t p = (t - s_epochUs) % FRAME_US;
  return p < 0 ? p + FRAME_US : p;
}

static uint8_t frameSeq(int64_t t) {
  int64_t d = t - s_epochUs;
  int64_t n = d >= 0 ? d / FRAME_US : (d - FRAME_US + 1) / FRAME_US;
  return (uint8_t)n;
}

// Lowest slot heard directly in the last few seconds, or -1.
static int lowestHeardSlot(int64_t now) {
  for (int s = 0; s < NUM_SLOTS; s++) {
    if (s == g_cfg.slot) continue;
    if (g_nodes[s].known && now - g_nodes[s].lastDirectUs < SYNC_HOLD_US) return s;
  }
  return -1;
}

// Follow the lowest-numbered unit we can hear. The lowest unit free-runs.
static void syncFrom(uint8_t slot, int64_t txStartUs, int64_t now) {
  int ref = lowestHeardSlot(now);
  if (ref < 0 || ref > g_cfg.slot) {
    g_status.synced = false;
    g_status.refSlot = -1;
    return;
  }
  g_status.refSlot = ref;
  if (ref != slot) return;

  int64_t estEpoch = txStartUs - TX_GUARD_US - (int64_t)slot * SLOT_US;
  int64_t err = (estEpoch - s_epochUs) % FRAME_US;
  if (err >= FRAME_US / 2) err -= FRAME_US;
  if (err < -FRAME_US / 2) err += FRAME_US;
  // Jump on big errors, otherwise smooth out jitter.
  s_epochUs += (err > 20000 || err < -20000) ? err : err / 2;
  g_status.synced = true;
}

// ---------------------------------------------------------------- messages

static void popOut() {
  memmove(&s_outQ[0], &s_outQ[1], sizeof(OutExt) * (OUT_QUEUE - 1));
  s_outCount--;
}

static void queueOut(uint8_t ext, const uint8_t* data, uint8_t len, uint8_t repeats) {
  if (s_outCount == OUT_QUEUE) popOut();
  OutExt& o = s_outQ[s_outCount++];
  o.ext = ext;
  o.len = len;
  o.repeats = repeats;
  memcpy(o.data, data, len);
}

static void queueMessage(const Message& m, bool relayed, uint8_t repeats) {
  uint8_t d[EXT_MAX];
  d[0] = (m.origin & 0x07) | (relayed ? 0x80 : 0);
  d[1] = m.id;
  d[2] = m.len;
  memcpy(d + MSG_HDR_LEN, m.text, m.len);
  queueOut(EXT_MSG, d, MSG_HDR_LEN + m.len, repeats);
}

static bool seenBefore(uint8_t origin, uint8_t id) {
  for (int i = 0; i < 4; i++)
    if (s_seen[origin][i] == id) return true;
  s_seen[origin][s_seenPos[origin]] = id;
  s_seenPos[origin] = (s_seenPos[origin] + 1) % 4;
  return false;
}

static void receiveMessage(const uint8_t* e, size_t extLen, int64_t rxUs) {
  if (extLen < MSG_HDR_LEN) return;
  uint8_t origin  = e[0] & 0x07;
  bool    relayed = e[0] & 0x80;
  uint8_t id      = e[1];
  size_t  len     = min((size_t)e[2], min((size_t)MSG_MAX, extLen - MSG_HDR_LEN));
  if (origin == g_cfg.slot || len == 0 || seenBefore(origin, id)) return;

  Message m;
  m.origin = origin;
  m.id = id;
  m.len = len;
  for (size_t i = 0; i < len; i++) {
    char c = (char)e[MSG_HDR_LEN + i];
    m.text[i] = (c >= 0x20 && c < 0x7F) ? c : '?';
  }
  m.text[len] = 0;
  m.receivedUs = rxUs;

  lock();
  g_inbox[g_inboxHead % MSG_INBOX] = m;
  g_inboxHead++;
  g_lastMsg = m;
  unlock();
  Serial.printf("msg from slot %u: %s\n", origin + 1, m.text);

  // Pass it on once for cars that can't hear the sender.
  if (!relayed) queueMessage(m, true, MSG_RELAY_REPEATS);
}

static void sendPendingMessage() {
  if (!g_outPending) return;
  lock();
  Message m = g_outMsg;
  g_outPending = false;
  unlock();
  m.origin = g_cfg.slot;
  m.id = ++s_msgId;
  queueMessage(m, false, MSG_REPEATS);
  Serial.printf("msg queued: %s\n", m.text);
}

// ---------------------------------------------------------------- waypoint

static void queueWaypoint(const Waypoint& w, bool relayed, uint8_t repeats) {
  uint8_t d[EXT_MAX];
  uint8_t n = strnlen(w.label, WPT_LABEL);
  d[0] = (w.origin & 0x07) | (relayed ? 0x80 : 0);
  d[1] = w.active ? 0 : 1;
  put16(d + 2, w.version);
  put32(d + 4, w.lat);
  put32(d + 8, w.lon);
  d[12] = n;
  memcpy(d + WPT_HDR_LEN, w.label, n);
  queueOut(EXT_WPT, d, WPT_HDR_LEN + n, repeats);
}

static void scheduleWptRefresh(int64_t now) {
  // Spread units out so they don't all re-send in the same second.
  s_nextWptRefresh = now + WPT_REFRESH_US + (int64_t)g_cfg.slot * 1000000LL;
}

static void receiveWaypoint(const uint8_t* e, size_t extLen, int64_t now) {
  if (extLen < WPT_HDR_LEN) return;
  Waypoint w;
  w.known   = true;
  w.origin  = e[0] & 0x07;
  bool relayed = e[0] & 0x80;
  w.active  = e[1] == 0;
  w.version = get16(e + 2);
  w.lat     = get32(e + 4);
  w.lon     = get32(e + 8);
  size_t n  = min((size_t)e[12], min((size_t)WPT_LABEL, extLen - WPT_HDR_LEN));
  for (size_t i = 0; i < n; i++) {
    char c = (char)e[WPT_HDR_LEN + i];
    w.label[i] = (c >= 0x20 && c < 0x7F) ? c : '?';
  }
  w.label[n] = 0;

  lock();
  Waypoint cur = g_wpt;
  unlock();
  int16_t d = (int16_t)(w.version - cur.version);
  bool newer = !cur.known || d > 0 || (d == 0 && w.origin > cur.origin);
  if (!newer) {
    // They're behind us: share ours soon so everyone converges.
    if (d < 0 || (d == 0 && w.origin < cur.origin))
      s_nextWptRefresh = min<int64_t>(s_nextWptRefresh, now + 2000000LL + (int64_t)g_cfg.slot * 250000LL);
    return;
  }
  lock();
  g_wpt = w;
  g_wptBleDirty = true;
  unlock();
  Serial.printf("waypoint v%u from slot %u: %s\n", w.version, w.origin + 1, w.active ? w.label : "(cleared)");
  if (!relayed) queueWaypoint(w, true, MSG_RELAY_REPEATS);
  scheduleWptRefresh(now);
}

static bool waypointQueued() {
  for (int i = 0; i < s_outCount; i++)
    if (s_outQ[i].ext == EXT_WPT) return true;
  return false;
}

static void waypointTasks(int64_t now) {
  if (g_wptPending) {
    lock();
    Waypoint w = g_wptNew;
    g_wptPending = false;
    w.known   = true;
    w.origin  = g_cfg.slot;
    w.version = g_wpt.known ? g_wpt.version + 1 : 1;
    g_wpt = w;
    g_wptBleDirty = true;
    unlock();
    queueWaypoint(w, false, MSG_REPEATS);
    scheduleWptRefresh(now);
    Serial.printf("waypoint v%u set: %s\n", w.version, w.active ? w.label : "(cleared)");
  } else if (g_wpt.known && now >= s_nextWptRefresh && !waypointQueued()) {
    // Periodic re-send for late joiners. Marked relayed so nobody passes it on.
    queueWaypoint(g_wpt, true, 1);
    scheduleWptRefresh(now);
  }
}

// ---------------------------------------------------------------- data channel

static void receiveData(const uint8_t* e, size_t extLen, int64_t rxUs) {
  DataItem item;
  bool relayThis = false;
  bool complete = s_dataAsm.add(e, extLen, g_cfg.slot, rxUs, &item, &relayThis);
  if (relayThis) {
    // Pass the part on once for cars that can't hear the sender.
    uint8_t d[EXT_MAX];
    size_t n = extLen < (size_t)EXT_MAX ? extLen : (size_t)EXT_MAX;
    memcpy(d, e, n);
    d[0] |= 0x80;
    queueOut(EXT_DATA, d, (uint8_t)n, MSG_RELAY_REPEATS);
  }
  if (!complete) return;
  lock();
  g_dataInbox[g_dataInHead % DATA_INBOX] = item;
  g_dataInHead++;
  unlock();
  Serial.printf("data from slot %u: %u bytes, type %u\n", item.origin + 1, item.len, item.data[0]);
}

static void dataTasks() {
  while (s_dataOutTail != g_dataOutHead) {
    lock();
    if ((uint8_t)(g_dataOutHead - s_dataOutTail) > DATA_OUTQ) s_dataOutTail = g_dataOutHead - DATA_OUTQ;
    DataItem item = g_dataOut[s_dataOutTail % DATA_OUTQ];
    s_dataOutTail++;
    unlock();
    uint8_t parts[DATA_PARTS_MAX][EXT_MAX], lens[DATA_PARTS_MAX];
    uint8_t count = dataSplit(g_cfg.slot, ++s_dataId, item.data, item.len, parts, lens);
    for (uint8_t p = 0; p < count; p++) queueOut(EXT_DATA, parts[p], lens[p], DATA_REPEATS);
    Serial.printf("data queued: %u bytes in %u parts, type %u\n", item.len, count, item.data[0]);
  }
}

// ---------------------------------------------------------------- receive

static void processPacket(const uint8_t* buf, size_t len, int64_t rxUs, float rssi, float snr) {
  if (len < HDR_LEN + POS_LEN) return;
  if (buf[0] != g_cfg.netId) return;
  if ((buf[1] >> 6) != PROTO_VER) return;
  uint8_t slot = buf[1] & 0x07;
  uint8_t ext  = (buf[1] >> 3) & 0x07;
  uint8_t seq  = buf[2];
  int64_t txStartUs = rxUs - (int64_t)radio.getTimeOnAir(len);
  int64_t now = esp_timer_get_time();

  g_status.rxCount++;
  if (slot == g_cfg.slot) {
    // Someone else is configured with our slot.
    s_conflictUntil = now + 10000000LL;
    return;
  }

  PosBlock pb;
  unpackPos(buf + HDR_LEN, pb);
  const uint8_t* e = buf + HDR_LEN + POS_LEN;
  size_t extLen = len - HDR_LEN - POS_LEN;

  lock();
  NodeInfo& n = g_nodes[slot];
  n.known        = true;
  n.lastHeardUs  = rxUs;
  n.lastDirectUs = rxUs;
  n.pos          = pb;
  n.seq          = seq;
  n.rssi         = (int8_t)constrain((int)rssi, -128, 127);
  n.snr          = (int8_t)constrain((int)snr, -128, 127);
  n.via          = VIA_DIRECT;
  n.fixTimeUs    = pb.fixAgeDs == FIX_AGE_NONE ? 0 : txStartUs - (int64_t)pb.fixAgeDs * 100000;
  n.bleDirty     = true;

  if (ext == EXT_NAME && extLen >= NAME_LEN) {
    char nm[NAME_LEN + 1];
    memcpy(nm, e, NAME_LEN);
    nm[NAME_LEN] = 0;
    if (strcmp(nm, n.name) != 0) {
      strcpy(n.name, nm);
      n.nameDirty = true;
    }
  } else if (ext == EXT_RELAY && extLen >= RELAY_LEN) {
    uint8_t origin = e[0] & 0x07;
    PosBlock rb;
    unpackPos(e + 2, rb);
    if (origin != g_cfg.slot && origin != slot && rb.fixAgeDs != FIX_AGE_NONE) {
      NodeInfo& o = g_nodes[origin];
      int64_t fixTime = txStartUs - (int64_t)rb.fixAgeDs * 100000;
      bool directFresh = o.known && now - o.lastDirectUs < 2500000LL;
      // Only use relayed data when we can't hear the unit ourselves.
      if (!directFresh && (!o.known || fixTime > o.fixTimeUs + 50000)) {
        o.known       = true;
        o.lastHeardUs = rxUs;
        o.pos         = rb;
        o.seq         = e[1];
        o.fixTimeUs   = fixTime;
        o.via         = slot;
        o.bleDirty    = true;
      }
    }
  }
  unlock();

  if (ext == EXT_MSG) receiveMessage(e, extLen, rxUs);
  else if (ext == EXT_WPT) receiveWaypoint(e, extLen, now);
  else if (ext == EXT_DATA) receiveData(e, extLen, rxUs);
  syncFrom(slot, txStartUs, now);
}

// ---------------------------------------------------------------- transmit

static OwnFix currentFix(int64_t now, bool* fromGps) {
  lock();
  OwnFix p = g_phoneFix, g = g_gpsFix;
  unlock();
  // Prefer a fresh phone fix, otherwise whichever source is newest.
  bool useGps = !(p.valid && now - p.fixTimeUs < 3000000LL) &&
                g.valid && (!p.valid || g.fixTimeUs > p.fixTimeUs);
  *fromGps = useGps;
  if (!useGps) return p;
  g.phoneBatt = p.phoneBatt;
  return g;
}

static int pickRelay(int64_t now) {
  for (int i = 0; i < NUM_SLOTS; i++) {
    uint8_t s = (s_relayCursor + i) % NUM_SLOTS;
    if (s == g_cfg.slot) continue;
    const NodeInfo& n = g_nodes[s];
    if (n.known && n.via == VIA_DIRECT && n.fixTimeUs != 0 && now - n.lastDirectUs < RELAY_MAX_US) {
      s_relayCursor = s + 1;
      return s;
    }
  }
  return -1;
}

static void transmit(int64_t now) {
  uint8_t buf[MAX_PKT];
  uint8_t seq = frameSeq(now);
  bool fromGps = false;
  OwnFix f = currentFix(now, &fromGps);

  PosBlock own;
  own.lat       = f.valid ? f.lat : 0;
  own.lon       = f.valid ? f.lon : 0;
  own.speedCms  = f.valid ? f.speedCms : 0;
  own.heading   = f.valid ? f.heading : 0;
  own.batt      = g_status.batt;
  own.phoneBatt = f.phoneBatt;
  own.fixAgeDs  = f.valid ? ageToDs(now - f.fixTimeUs) : FIX_AGE_NONE;
  own.accuracy  = f.valid ? f.accuracy : ACC_UNKNOWN;
  own.flags     = (f.valid ? PF_HAS_FIX : 0) | (g_status.alert ? PF_ALERT : 0) | (fromGps ? PF_GPS_ONBOARD : 0);
  g_status.gpsOnboard = fromGps;

  // Messages/waypoints first, then our name every 8th frame, otherwise relay someone we can hear.
  uint8_t ext = EXT_NONE;
  int relay = -1;
  if (s_outCount > 0) {
    ext = s_outQ[0].ext;
  } else if ((seq & 7) == (g_cfg.slot & 7)) {
    ext = EXT_NAME;
  } else {
    lock();
    relay = pickRelay(now);
    unlock();
    if (relay >= 0) ext = EXT_RELAY;
  }

  size_t len = 0;
  buf[len++] = g_cfg.netId;
  buf[len++] = (PROTO_VER << 6) | (ext << 3) | (g_cfg.slot & 0x07);
  buf[len++] = seq;
  packPos(own, buf + len);
  len += POS_LEN;
  if (ext == EXT_NAME) {
    memset(buf + len, 0, NAME_LEN);
    memcpy(buf + len, g_cfg.name, strnlen(g_cfg.name, NAME_LEN));
    len += NAME_LEN;
  } else if (ext == EXT_RELAY) {
    lock();
    const NodeInfo& n = g_nodes[relay];
    PosBlock rb = n.pos;
    rb.fixAgeDs = ageToDs(now - n.fixTimeUs);
    buf[len++] = relay;
    buf[len++] = n.seq;
    unlock();
    packPos(rb, buf + len);
    len += POS_LEN;
  } else if (ext == EXT_MSG || ext == EXT_WPT || ext == EXT_DATA) {
    OutExt& o = s_outQ[0];
    memcpy(buf + len, o.data, o.len);
    len += o.len;
    if (--o.repeats == 0) popOut();
  }

  int st = radio.startTransmit(buf, len);
  if (st == RADIOLIB_ERR_NONE) {
    s_state = ST_TX;
    s_txStartUs = now;
    s_lastTxUs = now;
  } else {
    Serial.printf("tx failed: %d\n", st);
    radio.startReceive();
  }
}

static void maybeTransmit(int64_t now) {
  if (s_state != ST_RX || now < s_txAllowedAt) return;
  if (now - s_lastTxUs < FRAME_US / 2) return;
  int64_t target = (int64_t)g_cfg.slot * SLOT_US + TX_GUARD_US;
  int64_t p = framePhase(now);
  if (p >= target && p < target + TX_WINDOW_US) transmit(now);
}

static void handleRadioIrq() {
  if (s_state == ST_TX) {
    radio.finishTransmit();
    s_state = ST_RX;
    g_status.txCount++;
    radio.startReceive();
    return;
  }
  int64_t rxUs = s_irqTimeUs;
  uint8_t buf[MAX_PKT + 8];
  size_t len = radio.getPacketLength();
  float rssi = radio.getRSSI();
  float snr  = radio.getSNR();
  int st = len > 0 && len <= sizeof(buf) ? radio.readData(buf, len) : RADIOLIB_ERR_PACKET_TOO_LONG;
  radio.startReceive();
  if (st == RADIOLIB_ERR_NONE) processPacket(buf, len, rxUs, rssi, snr);
}

// ---------------------------------------------------------------- setup / loop

static bool initRadio() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
#if RADIO_SX1262
  int st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC, g_cfg.txPower, LORA_PREAMBLE, LORA_TCXO_V);
  if (st == RADIOLIB_ERR_NONE) st = radio.setDio2AsRfSwitch(true);
  if (st == RADIOLIB_ERR_NONE) st = radio.setCurrentLimit(140);
#else
  int st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC, g_cfg.txPower, LORA_PREAMBLE);
#endif
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("radio init failed: %d\n", st);
    return false;
  }
  radio.setPacketReceivedAction(onRadioIrq);
  radio.startReceive();
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(200);
  g_lock = xSemaphoreCreateMutex();
  memset(g_nodes, 0, sizeof(g_nodes));
  memset(&g_phoneFix, 0, sizeof(g_phoneFix));
  memset(&g_gpsFix, 0, sizeof(g_gpsFix));
  memset(&g_status, 0, sizeof(g_status));
  g_status.refSlot = -1;
  g_status.batt = BATT_UNKNOWN;
  g_phoneFix.phoneBatt = BATT_UNKNOWN;
  memset(&g_lastMsg, 0, sizeof(g_lastMsg));
  memset(&g_wpt, 0, sizeof(g_wpt));
  memset(s_seen, 0xFF, sizeof(s_seen));
  s_msgId = (uint8_t)esp_random();  // so ids don't repeat across reboots
  s_dataId = (uint8_t)esp_random();
  s_dataAsm.reset();

  hw_init();
  loadConfig();
  Serial.printf("Convoy Tracker on %s: net %u slot %u '%s'\n", BOARD_NAME, g_cfg.netId, g_cfg.slot + 1, g_cfg.name);

  g_status.radioOk = initRadio();
  ble_init();
  ui_start();

  int64_t now = esp_timer_get_time();
  s_epochUs = now;
  s_txAllowedAt = now + BOOT_LISTEN_US;
}

void loop() {
  int64_t now = esp_timer_get_time();

  if (s_irq) {
    s_irq = false;
    handleRadioIrq();
  }
  if (s_state == ST_TX && now - s_txStartUs > 300000) {
    // Missed the TX-done interrupt; recover.
    s_state = ST_RX;
    radio.startReceive();
  }

  if (g_status.radioOk) maybeTransmit(now);

  if (g_alertToggle) {
    g_alertToggle = false;
    g_status.alert = !g_status.alert;
  }
  g_status.slotConflict = now < s_conflictUntil;
  if (g_status.refSlot >= 0 && lowestHeardSlot(now) < 0) {
    g_status.synced = false;
    g_status.refSlot = -1;
  }

  applyPendingConfig();
  sendPendingMessage();
  waypointTasks(now);
  dataTasks();
  hw_poll(now);
  ble_poll(now);
  delay(1);
}
