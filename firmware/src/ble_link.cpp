#include <Arduino.h>
#include <NimBLEDevice.h>
#include "board.h"
#include "convoy.h"
#include "ble_link.h"

#define SVC_UUID    "7e0c0000-2b6a-4d31-9c8e-5a7b3c1d0000"
#define POS_UUID    "7e0c0001-2b6a-4d31-9c8e-5a7b3c1d0000"
#define NODES_UUID  "7e0c0002-2b6a-4d31-9c8e-5a7b3c1d0000"
#define CONFIG_UUID "7e0c0003-2b6a-4d31-9c8e-5a7b3c1d0000"
#define MSG_UUID    "7e0c0004-2b6a-4d31-9c8e-5a7b3c1d0000"
#define WPT_UUID    "7e0c0005-2b6a-4d31-9c8e-5a7b3c1d0000"
#define DATA_UUID   "7e0c0006-2b6a-4d31-9c8e-5a7b3c1d0000"
#define MSG_FRESH_US 60000000LL   // don't hand the phone messages older than this

static NimBLEServer*         s_server;
static NimBLECharacteristic* s_nodesChr;
static NimBLECharacteristic* s_cfgChr;
static volatile bool s_sendAll = false;
static bool s_lastPhoneAlert = false;
static int64_t s_lastFull = 0, s_lastNames = 0;
static uint8_t s_inboxSent = 0;
static uint8_t s_dataSent = 0;

static void setConfigValue() {
  uint8_t v[3 + NAME_LEN];
  v[0] = g_cfg.netId;
  v[1] = g_cfg.slot;
  v[2] = (uint8_t)g_cfg.txPower;
  memset(v + 3, 0, NAME_LEN);
  memcpy(v + 3, g_cfg.name, strnlen(g_cfg.name, NAME_LEN));
  s_cfgChr->setValue(v, sizeof(v));
}

class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer*, NimBLEConnInfo&) override {
    g_status.bleConnected = true;
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override {
    g_status.bleConnected = false;
  }
};

class PosCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    if (v.size() < 15) return;
    const uint8_t* d = v.data();
    uint16_t hdg = get16(d + 10);
    bool alert = d[14] & 0x02;
    lock();
    g_phoneFix.valid     = d[14] & 0x01;
    g_phoneFix.lat       = get32(d);
    g_phoneFix.lon       = get32(d + 4);
    g_phoneFix.speedCms  = get16(d + 8);
    g_phoneFix.heading   = hdg == 0xFFFF ? 0 : (uint8_t)((uint32_t)hdg * 256 / 36000);
    g_phoneFix.accuracy  = d[12];
    g_phoneFix.phoneBatt = d[13];
    g_phoneFix.alert     = alert;
    if (g_phoneFix.valid) g_phoneFix.fixTimeUs = esp_timer_get_time();
    unlock();
    // The phone's alert button sets the state; the board button toggles it.
    if (alert != s_lastPhoneAlert) {
      s_lastPhoneAlert = alert;
      g_status.alert = alert;
    }
  }
};

class ConfigCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    if (v.size() < 3) return;
    const uint8_t* d = v.data();
    lock();
    g_cfgNew = g_cfg;
    g_cfgNew.netId   = d[0];
    g_cfgNew.slot    = d[1] % NUM_SLOTS;
    g_cfgNew.txPower = (int8_t)d[2];
    if (v.size() > 3) {
      size_t n = min((size_t)NAME_LEN, (size_t)(v.size() - 3));
      memset(g_cfgNew.name, 0, sizeof(g_cfgNew.name));
      memcpy(g_cfgNew.name, d + 3, n);
    }
    g_cfgPending = true;
    unlock();
  }
};

class MsgCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    size_t n = min((size_t)MSG_MAX, (size_t)v.size());
    if (n == 0) return;
    lock();
    for (size_t i = 0; i < n; i++) {
      char ch = (char)v.data()[i];
      g_outMsg.text[i] = (ch >= 0x20 && ch < 0x7F) ? ch : '?';
    }
    g_outMsg.text[n] = 0;
    g_outMsg.len = n;
    g_outPending = true;
    unlock();
  }
};

class WptCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    if (v.size() < 9) return;
    const uint8_t* d = v.data();
    size_t n = min((size_t)WPT_LABEL, (size_t)(v.size() - 9));
    lock();
    g_wptNew.active = d[0] == 0;
    g_wptNew.lat = get32(d + 1);
    g_wptNew.lon = get32(d + 5);
    for (size_t i = 0; i < n; i++) {
      char ch = (char)d[9 + i];
      g_wptNew.label[i] = (ch >= 0x20 && ch < 0x7F) ? ch : '?';
    }
    g_wptNew.label[n] = 0;
    g_wptPending = true;
    unlock();
  }
};

class DataCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    if (v.size() == 0 || v.size() > DATA_MAX) return;
    lock();
    DataItem& d = g_dataOut[g_dataOutHead % DATA_OUTQ];
    d.origin = g_cfg.slot;
    d.len = (uint8_t)v.size();
    memcpy(d.data, v.data(), v.size());
    g_dataOutHead++;
    unlock();
  }
};

class NodesCb : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic*, NimBLEConnInfo&, uint16_t subValue) override {
    if (subValue) s_sendAll = true;
  }
};

void ble_init() {
  String devName = String("Convoy ") + g_cfg.name;
  NimBLEDevice::init(devName.c_str());
  NimBLEDevice::setPower(9);

  s_server = NimBLEDevice::createServer();
  s_server->setCallbacks(new ServerCb());
  s_server->advertiseOnDisconnect(true);

  NimBLEService* svc = s_server->createService(SVC_UUID);
  NimBLECharacteristic* pos = svc->createCharacteristic(POS_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  pos->setCallbacks(new PosCb());
  s_nodesChr = svc->createCharacteristic(NODES_UUID, NIMBLE_PROPERTY::NOTIFY);
  s_nodesChr->setCallbacks(new NodesCb());
  s_cfgChr = svc->createCharacteristic(CONFIG_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE);
  s_cfgChr->setCallbacks(new ConfigCb());
  setConfigValue();
  NimBLECharacteristic* msg = svc->createCharacteristic(MSG_UUID, NIMBLE_PROPERTY::WRITE);
  msg->setCallbacks(new MsgCb());
  NimBLECharacteristic* wpt = svc->createCharacteristic(WPT_UUID, NIMBLE_PROPERTY::WRITE);
  wpt->setCallbacks(new WptCb());
  NimBLECharacteristic* data = svc->createCharacteristic(DATA_UUID, NIMBLE_PROPERTY::WRITE);
  data->setCallbacks(new DataCb());

  s_server->start();
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  // Name goes in the scan response (enable it first); the 128-bit UUID fills most of the advert.
  adv->enableScanResponse(true);
  adv->setName(devName.c_str());
  adv->addServiceUUID(SVC_UUID);
  adv->start();
}

void ble_configChanged() {
  setConfigValue();
  s_sendAll = true;
}

static void sendNode(uint8_t slot, const NodeInfo& n, int64_t now) {
  uint8_t r[20];
  uint8_t flags = 0;
  if (n.pos.flags & PF_HAS_FIX)     flags |= 0x08;
  if (n.pos.flags & PF_ALERT)       flags |= 0x10;
  if (n.pos.flags & PF_GPS_ONBOARD) flags |= 0x20;
  if (n.via != VIA_DIRECT)          flags |= 0x40;
  // Fix age as of now, not as of the packet.
  uint8_t fixAge = (n.pos.flags & PF_HAS_FIX) && n.fixTimeUs ? ageToDs(now - n.fixTimeUs) : FIX_AGE_NONE;
  r[0] = 1;
  r[1] = slot | flags;
  put32(r + 2, n.pos.lat);
  put32(r + 6, n.pos.lon);
  put16(r + 10, n.pos.speedCms);
  r[12] = n.pos.heading;
  r[13] = n.pos.batt;
  r[14] = n.pos.phoneBatt;
  r[15] = (uint8_t)n.rssi;
  r[16] = (uint8_t)n.snr;
  r[17] = ageToDs(now - n.lastHeardUs);
  r[18] = fixAge;
  r[19] = n.via;
  s_nodesChr->notify(r, sizeof(r));
}

static void sendName(uint8_t slot, const char* name) {
  uint8_t r[2 + NAME_LEN];
  r[0] = 2;
  r[1] = slot;
  memset(r + 2, 0, NAME_LEN);
  memcpy(r + 2, name, strnlen(name, NAME_LEN));
  s_nodesChr->notify(r, sizeof(r));
}

// Messages go to the phone in 20-byte pieces:
// type 4 | origin | id | total length | offset | up to 15 characters
static void sendMessage(const Message& m) {
  for (uint8_t off = 0; off < m.len; off += 15) {
    uint8_t r[20];
    uint8_t n = min(15, m.len - off);
    r[0] = 4;
    r[1] = m.origin;
    r[2] = m.id;
    r[3] = m.len;
    r[4] = off;
    memcpy(r + 5, m.text + off, n);
    s_nodesChr->notify(r, 5 + n);
  }
}

// Data items go to the phone in 20-byte pieces, like messages:
// type 7 | origin | id | total length | offset | up to 15 bytes
static void sendData(const DataItem& d) {
  for (uint8_t off = 0; off < d.len; off += 15) {
    uint8_t r[20];
    uint8_t n = min(15, d.len - off);
    r[0] = 7;
    r[1] = d.origin;
    r[2] = d.id;
    r[3] = d.len;
    r[4] = off;
    memcpy(r + 5, d.data + off, n);
    s_nodesChr->notify(r, 5 + n);
  }
}

static void sendWaypoint(const Waypoint& w) {
  uint8_t r[13];
  r[0] = 5;
  r[1] = (w.known ? 0x01 : 0) | (w.active ? 0x02 : 0);
  r[2] = w.origin;
  put16(r + 3, w.version);
  put32(r + 5, w.lat);
  put32(r + 9, w.lon);
  s_nodesChr->notify(r, sizeof(r));
  uint8_t l[1 + WPT_LABEL];
  size_t n = strnlen(w.label, WPT_LABEL);
  l[0] = 6;
  memcpy(l + 1, w.label, n);
  s_nodesChr->notify(l, 1 + n);
}

static void sendStatus(int64_t now) {
  uint8_t heard = 0;
  for (int s = 0; s < NUM_SLOTS; s++)
    if (g_nodes[s].known && now - g_nodes[s].lastHeardUs < 10000000LL) heard++;
  uint8_t r[10];
  r[0] = 3;
  r[1] = g_cfg.slot;
  r[2] = g_cfg.netId;
  r[3] = (g_status.synced ? 0x01 : 0) | (g_status.slotConflict ? 0x02 : 0) | (g_status.alert ? 0x04 : 0) |
         (g_status.radioOk ? 0x08 : 0) | (g_status.gpsOnboard ? 0x10 : 0);
  r[4] = g_status.batt;
  r[5] = g_status.refSlot < 0 ? 0xFF : (uint8_t)g_status.refSlot;
  r[6] = (uint8_t)g_cfg.txPower;
  r[7] = heard;
  put16(r + 8, (uint16_t)g_status.txCount);
  s_nodesChr->notify(r, sizeof(r));
}

void ble_poll(int64_t now) {
  if (!g_status.bleConnected) return;
  bool full = s_sendAll || now - s_lastFull > 1000000LL;
  bool names = s_sendAll || now - s_lastNames > 5000000LL;
  s_sendAll = false;

  NodeInfo snap[NUM_SLOTS];
  bool send[NUM_SLOTS], sendNm[NUM_SLOTS];
  lock();
  for (int s = 0; s < NUM_SLOTS; s++) {
    send[s]   = g_nodes[s].known && (full || g_nodes[s].bleDirty);
    sendNm[s] = g_nodes[s].known && g_nodes[s].name[0] && (names || g_nodes[s].nameDirty);
    if (send[s] || sendNm[s]) snap[s] = g_nodes[s];
    g_nodes[s].bleDirty = false;
    g_nodes[s].nameDirty = false;
  }
  unlock();

  for (int s = 0; s < NUM_SLOTS; s++) {
    if (sendNm[s]) sendName(s, snap[s].name);
    if (send[s]) sendNode(s, snap[s], now);
  }
  // New messages since last time (only recent ones if we were disconnected).
  while (s_inboxSent != g_inboxHead) {
    lock();
    if ((uint8_t)(g_inboxHead - s_inboxSent) > MSG_INBOX) s_inboxSent = g_inboxHead - MSG_INBOX;
    Message m = g_inbox[s_inboxSent % MSG_INBOX];
    s_inboxSent++;
    unlock();
    if (now - m.receivedUs < MSG_FRESH_US) sendMessage(m);
  }
  // New data items (only recent ones if we were disconnected).
  while (s_dataSent != g_dataInHead) {
    lock();
    if ((uint8_t)(g_dataInHead - s_dataSent) > DATA_INBOX) s_dataSent = g_dataInHead - DATA_INBOX;
    DataItem d = g_dataInbox[s_dataSent % DATA_INBOX];
    s_dataSent++;
    unlock();
    if (now - d.receivedUs < MSG_FRESH_US) sendData(d);
  }
  if (g_wptBleDirty || names) {
    lock();
    Waypoint w = g_wpt;
    g_wptBleDirty = false;
    unlock();
    sendWaypoint(w);
  }
  if (names) {
    sendName(g_cfg.slot, g_cfg.name);
    s_lastNames = now;
  }
  if (full) {
    sendStatus(now);
    s_lastFull = now;
  }
}
