// Pin maps for the supported ESP32 LoRa boards.
// Pick the board with the PlatformIO environment (see platformio.ini).
#pragma once

#if defined(BOARD_HELTEC_V3)
  // Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262)
  #define BOARD_NAME      "Heltec V3"
  #ifndef RADIO_SX1262
    #define RADIO_SX1262  1
  #endif
  #define LORA_SCK        9
  #define LORA_MISO       11
  #define LORA_MOSI       10
  #define LORA_CS         8
  #define LORA_RST        12
  #define LORA_IRQ        14      // DIO1
  #define LORA_BUSY       13
  #define LORA_TCXO_V     1.8f
  #define TX_POWER_MAX    20

  #define HAS_OLED        1
  #define OLED_SDA        17
  #define OLED_SCL        18
  #define OLED_RST        21
  #define VEXT_PIN        36      // drive LOW to power the OLED

  #define BUTTON_PIN      0       // PRG button
  #define LED_PIN         35

  #define BATT_ADC_PIN    1
  #define BATT_ADC_CTRL   37      // enables the battery divider (polarity varies by board rev)
  #define BATT_ADC_MULT   4.9f

  // Optional external GPS module (NMEA, 9600 baud). Harmless if none is fitted.
  #define HAS_GPS         1
  #define GPS_RX_PIN      47      // wire to the module's TX
  #define GPS_TX_PIN      48      // wire to the module's RX
  #define GPS_BAUD        9600

#elif defined(BOARD_TBEAM)
  // LilyGO T-Beam v1.x (ESP32 + SX1276 or SX1262, AXP192/AXP2101 PMU, GPS)
  #define BOARD_NAME      "T-Beam"
  #define LORA_SCK        5
  #define LORA_MISO       19
  #define LORA_MOSI       27
  #define LORA_CS         18
  #define LORA_RST        23
  #undef LORA_IRQ                 // the board's own pin file says 26 (the SX1276's DIO0)
  #if RADIO_SX1262
    #define LORA_IRQ      33      // DIO1
    #define LORA_BUSY     32
    #define LORA_TCXO_V   1.8f
  #else
    #define LORA_IRQ      26      // DIO0
    #define LORA_DIO1     33
  #endif
  #define TX_POWER_MAX    20

  #define HAS_PMU         1
  #define I2C_SDA         21
  #define I2C_SCL         22

  #define HAS_GPS         1
  #define GPS_RX_PIN      34
  #define GPS_TX_PIN      12
  #define GPS_BAUD        9600

  #define HAS_OLED        1       // optional SSD1306 on the I2C header
  #define OLED_SDA        I2C_SDA
  #define OLED_SCL        I2C_SCL

  #define BUTTON_PIN      38      // middle user button

#elif defined(BOARD_LORA32_V21)
  // LilyGO TTGO LoRa32 v2.1 / T3 v1.6.1 (ESP32 + SX1276)
  #define BOARD_NAME      "LoRa32 v2.1"
  #define LORA_SCK        5
  #define LORA_MISO       19
  #define LORA_MOSI       27
  #define LORA_CS         18
  #define LORA_RST        23
  #define LORA_IRQ        26      // DIO0
  #define LORA_DIO1       33
  #define TX_POWER_MAX    17

  #define HAS_OLED        1
  #define OLED_SDA        21
  #define OLED_SCL        22

  #define LED_PIN         25
  #define BATT_ADC_PIN    35
  #define BATT_ADC_MULT   2.0f

#else
  #error "No board selected. Build with one of the environments in platformio.ini."
#endif

#ifndef RADIO_SX1262
  #define RADIO_SX1262 0
#endif
