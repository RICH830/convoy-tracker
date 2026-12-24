# convoy-tracker
Keep track of convoy members on road trips using LoRa nodes, phones and the internet.

Open the app: https://rich830.github.io/convoy-tracker/ (Chrome on Android for Bluetooth to the LoRa unit). Add `?demo` to try it with a simulated convoy.

## Features
- **🧭 Navigation (Convoy mode):** search a place or postcode, use the convoy pin or tap the map; spoken turn-by-turn directions, arrival time, automatic re-routing; with a free TomTom key (⚙ Settings → Map) it routes round traffic, shows jams and delays, and offers faster routes; 🚐 saved vehicles (height, width, length, weight) so routes avoid low bridges and narrow roads; ⛽ Find fuel lists stations along the route with the time each adds, and can add one as a stop or send it to the convoy, and the destination can be sent to the whole convoy.
- **Driving extras (Convoy mode):** speedometer with the road's speed limit, a re-centre button, average-speed zones with progress and your average, and a light / dark / auto (after sunset) appearance.
- **Convoy mode:** live map of every car with initials, speed, heading and battery (tap a dot), edge arrows for cars off screen, heading-up map with upright street names, "Need stop" alerts, a shared waypoint pin.
- **Tactical mode** (menu at the top left): MGRS / OS grid / lat-long readout with height, range & bearing, road / satellite / topo maps, shared typed markers, team colours and roles, status, SOS beacon that centres everyone's map on you.
- **⋯ More menu:** shared drawings (lines, areas, circles, rectangles), routes you can follow with next-point distance and bearing, geofence alerts when anyone enters or leaves an area, tracks & replay of the last 3 hours, offline map download, and line of sight with a terrain profile.
- **Chat:** everyone, or private messages to one person; history kept on the phone.
- **Links:** LoRa radio through the unit (positions, messages, the pin, and with the current firmware also SOS, markers, status, shared destinations and private messages), plus an end-to-end encrypted internet link (free public relay `broker.hivemq.com` by default); phones without a unit can join as a car, a home base or a read-only viewer.

Map data © OpenStreetMap contributors, vector tiles by OpenFreeMap, elevation from the Terrarium tiles on AWS (Mapzen), imagery © Esri.

## Firmware (the LoRa units)

The `firmware/` folder is the ESP32 program for the LoRa units, built with [PlatformIO](https://platformio.org/)
(the PlatformIO extension in VS Code).

**Boards:** Heltec WiFi LoRa 32 V3 (`heltec_v3`, the default), LilyGO T-Beam with SX1276 (`tbeam`) or SX1262
(`tbeam_sx1262`) radio, and LilyGO LoRa32 v2.1 (`lora32_v21`).

**Flashing:** open the `firmware` folder in VS Code, pick your board's environment in the PlatformIO toolbar, plug the
board in by USB and press **Upload** (or run `pio run -e heltec_v3 -t upload`). Then connect to it from the app
(⚙ Settings → You → 📡 Connect LoRa unit) and set each car's name and slot; every car needs a different slot.

**Update every unit together.** The current firmware adds a LoRa data channel (SOS, tactical markers, status,
shared destinations and private messages over the radio). Units on older firmware still share positions, messages
and the pin, but ignore the new data, and the app says so when you connect.

**Radio:** 869.525 MHz (UK/EU 869.4–869.65 MHz sub-band, 10% duty cycle). Each unit sends one short packet per
second in its own time slot (8 slots); a packet is at most about 50 ms on air.

`firmware/test/data_link_test.cpp` tests the data channel's packet splitting and reassembly on a computer:
`g++ -std=c++17 -Isrc test/data_link_test.cpp && ./a.out` (from the `firmware` folder).
