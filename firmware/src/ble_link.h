// Bluetooth LE link to the phone app.
//
// Service 7e0c0000-2b6a-4d31-9c8e-5a7b3c1d0000
//   ...0001 POS    write     phone -> unit: own position (15 bytes)
//     lat i32 (1e-7 deg) | lon i32 | speed u16 (cm/s) | heading u16 (0.01 deg, 0xFFFF = unknown)
//     | accuracy u8 (m) | phone battery u8 (%) | flags u8 (bit0 fix valid, bit1 alert)
//   ...0002 NODES  notify    unit -> phone: records, first byte is the type
//     1 node   (20): type | slot(3) flags(5) | lat i32 | lon i32 | speed u16 | heading u8
//                    | batt u8 | phoneBatt u8 | rssi i8 | snr i8 | age u8 (0.1 s since heard)
//                    | fixAge u8 (0.1 s) | via u8 (0xFF direct)
//                    flags: 0x08 fix, 0x10 alert, 0x20 gps onboard, 0x40 relayed
//     2 name   (14): type | slot | name[12]
//     3 status (10): type | slot | netId | flags | batt | refSlot (0xFF none) | txPower
//                    | heard count | tx count u16
//                    flags: 0x01 synced, 0x02 slot conflict, 0x04 alert, 0x08 radio ok, 0x10 gps onboard
//     4 message (<=20, in pieces): type | origin slot | id | total length | offset | text (<=15)
//     5 waypoint (13): type | flags (0x01 known, 0x02 active) | origin slot | version u16 | lat i32 | lon i32
//     6 waypoint label (<=19): type | label  (always follows a type 5 record)
//     7 data (<=20, in pieces): type | origin slot | id | total length | offset | bytes (<=15)
//   ...0003 CONFIG read/write netId u8 | slot u8 (0-7) | txPower i8 | name[12]
//   ...0004 MSG    write     phone -> unit: message text, printable ASCII, up to 40 characters
//   ...0005 WPT    write     phone -> unit: op u8 (0 set/move, 1 clear) | lat i32 | lon i32 | label (<=18)
//   ...0006 DATA   write     phone -> unit: one item for the LoRa data channel, 1-117 bytes (see data_link.h);
//                            the app defines the contents (first byte = item type)
#pragma once
#include <stdint.h>

void ble_init();
void ble_poll(int64_t now);
void ble_configChanged();
