// Host test for the LoRa data channel framing:  g++ -std=c++17 -I../src data_link_test.cpp && ./a.out
#include <stdio.h>
#include <stdlib.h>
#include <vector>
#include <algorithm>
#include <random>
#include "data_link.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

struct Part { std::vector<uint8_t> b; };
static std::vector<Part> split(uint8_t origin, uint8_t id, const std::vector<uint8_t>& data) {
  uint8_t out[DATA_PARTS_MAX][EXT_MAX], lens[DATA_PARTS_MAX];
  uint8_t n = dataSplit(origin, id, data.data(), (uint8_t)data.size(), out, lens);
  std::vector<Part> v;
  for (int i = 0; i < n; i++) v.push_back({ std::vector<uint8_t>(out[i], out[i] + lens[i]) });
  return v;
}
static std::vector<uint8_t> bytes(int n, int seed) { std::vector<uint8_t> v(n); for (int i = 0; i < n; i++) v[i] = (uint8_t)(seed * 31 + i * 7); return v; }

int main() {
  std::mt19937 rng(1);
  // 1. every size round-trips, parts in any order, with repeats and relayed copies mixed in
  for (int len = 1; len <= DATA_MAX; len++) {
    DataAssembler a; a.reset();
    auto data = bytes(len, len);
    auto parts = split(3, (uint8_t)len, data);
    CHECK((int)parts.size() == (len + DATA_PART - 1) / DATA_PART, "len %d gave %d parts", len, (int)parts.size());
    for (auto& p : parts) CHECK(p.b.size() <= EXT_MAX, "part too big");
    std::vector<Part> stream;
    for (auto& p : parts) { stream.push_back(p); stream.push_back(p); Part r = p; r.b[0] |= 0x80; stream.push_back(r); }
    std::shuffle(stream.begin(), stream.end(), rng);
    int done = 0; DataItem item; bool relay;
    std::vector<uint8_t> got;
    for (auto& p : stream) if (a.add(p.b.data(), p.b.size(), 0, 1000, &item, &relay)) { done++; got.assign(item.data, item.data + item.len); }
    CHECK(done == 1, "len %d completed %d times", len, done);
    CHECK(got == data, "len %d bytes differ", len);
    CHECK(item.origin == 3, "origin");
  }
  // 2. too big / empty are refused
  { uint8_t out[DATA_PARTS_MAX][EXT_MAX], l[DATA_PARTS_MAX]; auto big = bytes(DATA_MAX + 1, 1);
    CHECK(dataSplit(0, 1, big.data(), DATA_MAX + 1, out, l) == 0, "oversize accepted");
    CHECK(dataSplit(0, 1, big.data(), 0, out, l) == 0, "empty accepted"); }
  // 3. relay decisions: only parts heard from the sender itself, once each
  { DataAssembler a; a.reset(); auto parts = split(2, 9, bytes(80, 2)); DataItem it; bool relay; int relays = 0;
    for (int k = 0; k < 2; k++) for (auto& p : parts) { a.add(p.b.data(), p.b.size(), 0, 1000, &it, &relay); relays += relay; }
    CHECK(relays == (int)parts.size(), "relayed %d of %d parts", relays, (int)parts.size());
    DataAssembler b; b.reset(); relays = 0;
    for (auto& p : parts) { Part r = p; r.b[0] |= 0x80; b.add(r.b.data(), r.b.size(), 0, 1000, &it, &relay); relays += relay; }
    CHECK(relays == 0, "relayed a relayed part"); }
  // 4. our own items echoed back are ignored
  { DataAssembler a; a.reset(); auto parts = split(5, 1, bytes(20, 3)); DataItem it; bool relay;
    CHECK(!a.add(parts[0].b.data(), parts[0].b.size(), 5, 1000, &it, &relay) && !relay, "own item accepted"); }
  // 5. two cars interleaved
  { DataAssembler a; a.reset(); auto p1 = split(1, 7, bytes(100, 4)), p2 = split(6, 7, bytes(90, 5)); DataItem it; bool relay; int done = 0;
    for (size_t i = 0; i < 3; i++) { if (i < p1.size() && a.add(p1[i].b.data(), p1[i].b.size(), 0, 1000, &it, &relay)) done++;
                                     if (i < p2.size() && a.add(p2[i].b.data(), p2[i].b.size(), 0, 1000, &it, &relay)) done++; }
    CHECK(done == 2, "interleaved completed %d", done); }
  // 6. the same item arriving again later (another relay) isn't handed on twice
  { DataAssembler a; a.reset(); auto parts = split(4, 3, bytes(50, 6)); DataItem it; bool relay; int done = 0;
    for (auto& p : parts) done += a.add(p.b.data(), p.b.size(), 0, 1000, &it, &relay);
    auto other = split(4, 4, bytes(10, 7)); done += a.add(other[0].b.data(), other[0].b.size(), 0, 2000, &it, &relay);   // a different item in between
    for (auto& p : parts) done += a.add(p.b.data(), p.b.size(), 0, 3000, &it, &relay);
    CHECK(done == 2, "duplicate handed on (done %d)", done); }
  // 7. a lost part never completes; a stale half-item is replaced after the timeout
  { DataAssembler a; a.reset(); auto parts = split(2, 11, bytes(117, 8)); DataItem it; bool relay; int done = 0;
    done += a.add(parts[0].b.data(), parts[0].b.size(), 0, 0, &it, &relay);
    done += a.add(parts[2].b.data(), parts[2].b.size(), 0, 1000000, &it, &relay);
    CHECK(done == 0, "completed with a part missing");
    done += a.add(parts[1].b.data(), parts[1].b.size(), 0, DATA_ASSEMBLE_US + 5000000, &it, &relay);
    CHECK(done == 0, "used parts from before the timeout"); }
  // 8. garbage doesn't crash or complete
  { DataAssembler a; a.reset(); DataItem it; bool relay; int done = 0;
    for (int k = 0; k < 20000; k++) { uint8_t b[EXT_MAX]; size_t n = rng() % (EXT_MAX + 1); for (size_t i = 0; i < n; i++) b[i] = rng();
      done += a.add(b, n, 0, k * 1000, &it, &relay); if (done) { CHECK(it.len <= DATA_MAX, "oversized item"); done = 0; } } }
  printf(fails ? "%d FAILURES\n" : "all data channel tests passed\n", fails);
  return fails != 0;
}
