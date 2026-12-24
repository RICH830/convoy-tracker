// LoRa data channel: small binary items from the phone app (SOS, markers, a shared destination, status,
// private messages), carried in up to DATA_PARTS_MAX parts of DATA_PART bytes, one part per frame.
//
// Over the air, each part is extension EXT_DATA:
//   origin(3) | 0x80 relayed | id | part(4) count(4) | len | bytes[len]
//
// The sender transmits each part DATA_REPEATS times. A unit that hears a part from the sender itself
// passes that part on once (marked relayed) for cars out of the sender's range. Receivers put the parts
// back together and hand each item to their phone once.
//
// Plain C++ with no Arduino or radio code, so it can be tested on a computer (see test/data_link_test.cpp).
#pragma once
#include <stdint.h>
#include <string.h>
#include "protocol.h"

struct DataItem {
  uint8_t origin;               // slot of the unit whose phone wrote it
  uint8_t id;
  uint8_t len;
  uint8_t data[DATA_MAX];
  int64_t receivedUs;
};

// Split an item into over-the-air parts. Returns the number of parts (0 if it doesn't fit).
// out[i] holds part i (DATA_HDR_LEN + its bytes), outLen[i] its length.
static inline uint8_t dataSplit(uint8_t origin, uint8_t id, const uint8_t* data, uint8_t len,
                                uint8_t out[][EXT_MAX], uint8_t outLen[]) {
  if (len == 0 || len > DATA_MAX) return 0;
  uint8_t count = (len + DATA_PART - 1) / DATA_PART;
  for (uint8_t p = 0; p < count; p++) {
    uint8_t off = p * DATA_PART, n = (len - off) < DATA_PART ? (len - off) : DATA_PART;
    out[p][0] = origin & 0x07;
    out[p][1] = id;
    out[p][2] = (uint8_t)((p << 4) | count);
    out[p][3] = n;
    memcpy(out[p] + DATA_HDR_LEN, data + off, n);
    outLen[p] = DATA_HDR_LEN + n;
  }
  return count;
}

// Puts parts back together, one item at a time per origin slot.
struct DataAssembler {
  struct Slot {
    bool    active, done;
    uint8_t id, count, mask, relayedMask;
    uint8_t len[DATA_PARTS_MAX];
    uint8_t bytes[DATA_PARTS_MAX][DATA_PART];
    int64_t startUs;
  } slots[NUM_SLOTS];
  uint16_t seen[NUM_SLOTS][4];  // ids already handed on, per origin (0xFFFF = empty)
  uint8_t  seenPos[NUM_SLOTS];

  void reset() {
    memset(slots, 0, sizeof(slots));
    memset(seen, 0xFF, sizeof(seen));
    memset(seenPos, 0, sizeof(seenPos));
  }

  bool wasSeen(uint8_t origin, uint8_t id) const {
    for (int i = 0; i < 4; i++) if (seen[origin][i] == id) return true;
    return false;
  }
  void markSeen(uint8_t origin, uint8_t id) {
    seen[origin][seenPos[origin]] = id;
    seenPos[origin] = (seenPos[origin] + 1) % 4;
  }

  // Take one received part. Returns true when it completes a new item (written to *item).
  // *relayThis is set when this part should be passed on (heard from the sender itself, first time).
  bool add(const uint8_t* e, size_t extLen, uint8_t mySlot, int64_t nowUs, DataItem* item, bool* relayThis) {
    *relayThis = false;
    if (extLen < DATA_HDR_LEN) return false;
    uint8_t origin = e[0] & 0x07;
    bool    relayed = e[0] & 0x80;
    uint8_t id = e[1], part = e[2] >> 4, count = e[2] & 0x0F;
    size_t  n = e[3];
    if (n > DATA_PART) n = DATA_PART;
    if (n > extLen - DATA_HDR_LEN) n = extLen - DATA_HDR_LEN;
    if (origin == mySlot || count == 0 || count > DATA_PARTS_MAX || part >= count || n == 0) return false;

    Slot& s = slots[origin];
    if (!s.active || s.id != id || s.count != count || nowUs - s.startUs > DATA_ASSEMBLE_US) {
      memset(&s, 0, sizeof(s));
      s.active = true; s.id = id; s.count = count; s.startUs = nowUs;
    }
    uint8_t bit = 1 << part;
    if (!relayed && !(s.relayedMask & bit)) { s.relayedMask |= bit; *relayThis = true; }
    if (s.mask & bit) return false;
    s.mask |= bit;
    s.len[part] = (uint8_t)n;
    memcpy(s.bytes[part], e + DATA_HDR_LEN, n);
    if (s.done || s.mask != (uint8_t)((1 << count) - 1)) return false;
    s.done = true;
    if (wasSeen(origin, id)) return false;
    markSeen(origin, id);
    item->origin = origin;
    item->id = id;
    item->len = 0;
    for (uint8_t p = 0; p < count; p++) {
      memcpy(item->data + item->len, s.bytes[p], s.len[p]);
      item->len += s.len[p];
    }
    item->receivedUs = nowUs;
    return true;
  }
};
