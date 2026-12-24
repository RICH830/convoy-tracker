// Board hardware: power management, battery, onboard GPS.
#pragma once
#include <stdint.h>

void    hw_init();             // power rails etc. Call before the radio starts.
void    hw_poll(int64_t now);  // GPS parsing; call from the main loop
uint8_t hw_batteryPercent();   // call from the UI task only (shares I2C with the display)
