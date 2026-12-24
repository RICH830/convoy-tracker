// Over-the-air protocol and timing.
//
// Up to 8 units share one LoRa channel using fixed time slots (TDMA):
//
//   |<------------------------- 1 s frame -------------------------->|
//   | slot 1 | slot 2 | slot 3 | slot 4 | slot 5 | slot 6 | slot 7 | slot 8 |
//      125 ms each. A unit transmits one ~40 ms packet in its own slot.
//
// Units align their frame clock to the lowest-numbered slot they can hear,
// so the whole convoy converges on one timing without GPS time.
//
// Packet = header + own position block + optional extension
//   header (3):   netId | ver(2) ext(3) slot(3) | seq
//   position (16) see PosBlock
//   ext RELAY (18): originSlot | originSeq | PosBlock   (one other unit's position)
//   ext NAME  (12): unit name, NUL padded
//   ext MSG   (3+n): origin(3) | 0x80 relayed | msgId | len | text[len]  (n <= MSG_MAX)
//   ext WPT  (13+n): origin(3) | 0x80 relayed | op (0 set, 1 clear) | version u16
//                    | lat i32 | lon i32 | len | label[len]  (n <= WPT_LABEL)
//   ext DATA  (4+n): origin(3) | 0x80 relayed | id | part(4) count(4) | len | bytes[len]  (n <= DATA_PART)
//                    one part of a small item from the phone app; see data_link.h
//
// The convoy shares one waypoint. Each change bumps its version and the
// highest version wins (ties go to the higher slot). Units re-send the
// waypoint they hold every ~30 s, so late joiners and cars that were out of
// range catch up.
//
// Messages take priority over the other extensions. The sender repeats a
// message in its next 3 frames; every unit that hears it directly repeats it
// once more (marked relayed) for units out of the sender's range.
#pragma once
#include <stdint.h>
#include <string.h>

// --- Radio: UK/EU 869.4-869.65 MHz sub-band (10% duty cycle, 500 mW ERP) ---
#define LORA_FREQ_MHZ   869.525f
#define LORA_BW_KHZ     250.0f
#define LORA_SF         7
#define LORA_CR         5        // 4/5
#define LORA_SYNC       0x12     // private network sync word
#define LORA_PREAMBLE   8

// --- Timing ---
#define NUM_SLOTS       8
#define FRAME_US        1000000LL
#define SLOT_US         (FRAME_US / NUM_SLOTS)
#define TX_GUARD_US     5000LL    // transmit this far into our slot
#define TX_WINDOW_US    25000LL   // give up on this frame if we're later than this
#define SYNC_HOLD_US    3000000LL // follow a reference unit heard within this long
#define RELAY_MAX_US    3000000LL // only relay units heard directly within this long
#define BOOT_LISTEN_US  2200000LL // listen this long before first transmit

// --- Packet layout ---
#define PROTO_VER       1
#define HDR_LEN         3
#define POS_LEN         16
#define NAME_LEN        12
#define EXT_NONE        0
#define EXT_RELAY       1
#define EXT_NAME        2
#define EXT_MSG         3
#define EXT_WPT         4
#define EXT_DATA        5
#define RELAY_LEN       (2 + POS_LEN)
#define MSG_MAX         40       // characters; a full message packet is ~57 ms on air
#define MSG_HDR_LEN     3
#define MSG_REPEATS     3        // times the sender transmits its own message
#define MSG_RELAY_REPEATS 1      // times a receiver passes a message on
#define WPT_HDR_LEN     13
#define WPT_LABEL       18
#define WPT_REFRESH_US  30000000LL
#define EXT_MAX         (MSG_HDR_LEN + MSG_MAX)   // largest extension
#define DATA_HDR_LEN    4
#define DATA_PART       (EXT_MAX - DATA_HDR_LEN)  // 39 bytes per part
#define DATA_PARTS_MAX  3
#define DATA_MAX        (DATA_PART * DATA_PARTS_MAX)  // 117 bytes per item
#define DATA_REPEATS    2                // times the sender transmits each part
#define DATA_ASSEMBLE_US 20000000LL      // give up on a half-received item after this long
#define MAX_PKT         (HDR_LEN + POS_LEN + EXT_MAX)

// PosBlock.flags
#define PF_HAS_FIX      0x01
#define PF_ALERT        0x02     // "need to stop" / attention flag
#define PF_GPS_ONBOARD  0x04     // position from the board's GPS, not a phone

#define FIX_AGE_NONE    255
#define BATT_UNKNOWN    255
#define ACC_UNKNOWN     255

struct PosBlock {
  int32_t  lat;        // degrees * 1e7
  int32_t  lon;        // degrees * 1e7
  uint16_t speedCms;   // cm/s
  uint8_t  heading;    // 0-255 = 0-360 degrees
  uint8_t  batt;       // unit battery %
  uint8_t  phoneBatt;  // phone battery %
  uint8_t  fixAgeDs;   // age of the fix in 0.1 s units at transmit time
  uint8_t  flags;
  uint8_t  accuracy;   // metres
};

static inline void put32(uint8_t* p, int32_t v) {
  p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}
static inline int32_t get32(const uint8_t* p) {
  return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}
static inline void put16(uint8_t* p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static inline uint16_t get16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static inline void packPos(const PosBlock& b, uint8_t* p) {
  put32(p, b.lat);
  put32(p + 4, b.lon);
  put16(p + 8, b.speedCms);
  p[10] = b.heading;
  p[11] = b.batt;
  p[12] = b.phoneBatt;
  p[13] = b.fixAgeDs;
  p[14] = b.flags;
  p[15] = b.accuracy;
}

static inline void unpackPos(const uint8_t* p, PosBlock& b) {
  b.lat       = get32(p);
  b.lon       = get32(p + 4);
  b.speedCms  = get16(p + 8);
  b.heading   = p[10];
  b.batt      = p[11];
  b.phoneBatt = p[12];
  b.fixAgeDs  = p[13];
  b.flags     = p[14];
  b.accuracy  = p[15];
}

static inline uint8_t ageToDs(int64_t ageUs) {
  if (ageUs < 0) return 0;
  int64_t ds = ageUs / 100000;
  return ds > 254 ? 254 : (uint8_t)ds;
}
