// State shared between the radio loop, the BLE link and the UI task.
// Writers take g_lock; readers copy what they need under g_lock.
#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "protocol.h"

#define VIA_DIRECT 0xFF

struct Config {
  uint8_t netId;                // convoy group; units ignore other groups
  uint8_t slot;                 // 0-7 (shown to users as 1-8)
  char    name[NAME_LEN + 1];
  int8_t  txPower;              // dBm
};

struct NodeInfo {
  bool     known;
  int64_t  lastHeardUs;         // last update, direct or relayed
  int64_t  lastDirectUs;        // last packet heard from the unit itself
  int64_t  fixTimeUs;           // local time its position was fresh (0 = no fix)
  PosBlock pos;
  uint8_t  seq;
  int8_t   rssi;
  int8_t   snr;
  uint8_t  via;                 // VIA_DIRECT or the slot that relayed it
  char     name[NAME_LEN + 1];
  bool     bleDirty;
  bool     nameDirty;
};

struct OwnFix {
  bool     valid;
  int32_t  lat, lon;
  uint16_t speedCms;
  uint8_t  heading;
  uint8_t  accuracy;
  uint8_t  phoneBatt;
  bool     alert;
  int64_t  fixTimeUs;
};

struct Status {
  bool    synced;               // following another unit's frame timing
  int8_t  refSlot;              // slot we follow, -1 = none (we lead)
  bool    slotConflict;         // another unit is using our slot
  uint8_t batt;
  bool    alert;
  bool    bleConnected;
  bool    gpsOnboard;           // last transmitted fix came from the board GPS
  bool    radioOk;
  uint32_t txCount;
  uint32_t rxCount;
};

struct Message {
  uint8_t origin;               // slot of the unit that wrote it
  uint8_t id;
  uint8_t len;
  char    text[MSG_MAX + 1];
  int64_t receivedUs;
};

// Incoming messages waiting to go to the phone (ring buffer, written by the radio loop).
#define MSG_INBOX 4
extern Message          g_inbox[MSG_INBOX];
extern volatile uint8_t g_inboxHead;      // next write position; count of messages ever received
extern Message          g_lastMsg;        // most recent, for the OLED (receivedUs 0 = none)

// Outgoing message from the phone, picked up by the radio loop.
extern volatile bool    g_outPending;
extern Message          g_outMsg;

struct Waypoint {
  bool     known;               // false until we've set or heard one
  bool     active;              // false = cleared
  uint16_t version;
  uint8_t  origin;              // slot that last changed it
  int32_t  lat, lon;            // degrees * 1e7
  char     label[WPT_LABEL + 1];
};

extern Waypoint         g_wpt;          // the convoy's shared waypoint
extern volatile bool    g_wptBleDirty;  // phone needs an update
// Change from the phone (active = set/move, !active = clear), picked up by the radio loop.
extern volatile bool    g_wptPending;
extern Waypoint         g_wptNew;

// LoRa data channel (see data_link.h).
#include "data_link.h"
#define DATA_INBOX 8
extern DataItem         g_dataInbox[DATA_INBOX];  // received items waiting to go to the phone (ring)
extern volatile uint8_t g_dataInHead;             // count of items ever received
#define DATA_OUTQ 6
extern DataItem         g_dataOut[DATA_OUTQ];     // items from the phone waiting to be sent (ring)
extern volatile uint8_t g_dataOutHead;            // written by BLE; the radio loop keeps its own tail

extern Config           g_cfg;
extern NodeInfo         g_nodes[NUM_SLOTS];
extern OwnFix           g_phoneFix;   // written by BLE
extern OwnFix           g_gpsFix;     // written by the GPS poller
extern Status           g_status;
extern SemaphoreHandle_t g_lock;

// Config written by the phone, applied by the radio loop.
extern volatile bool    g_cfgPending;
extern Config           g_cfgNew;

// Toggled by the board button or the phone.
extern volatile bool    g_alertToggle;

static inline void lock()   { xSemaphoreTake(g_lock, portMAX_DELAY); }
static inline void unlock() { xSemaphoreGive(g_lock); }
