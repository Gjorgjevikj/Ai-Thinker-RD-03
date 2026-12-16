/*
    basic_presence - minimal Ai-Thinker Rd-03 presence detection (ESP32-S3)

    The radar is put into Normal mode, in which it sends text lines ("ON", "Range 120", "OFF").
    The sketch prints when someone arrives or leaves, and the distance once per second while someone is there.

    Wiring: Rd-03 TX -> RADAR_RX_PIN, Rd-03 RX -> RADAR_TX_PIN, 3.3V, GND.

    Memory: this sketch does not use Debug mode, so it can be built with the build flag RD03_DEBUG_FRAMES=0,
    which saves about 3.2 KB of RAM (see "Memory use and Debug mode" in the README).

    For the Ai-Thinker Rd-03 only: the Rd-03D, Rd-03E and Rd-03 V2 speak other protocols and are not supported.
    Part of the Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
    Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
*/
#include <Ai-Thinker-RD-03.h>

// ESP32-S3-DevKitC-1, radar on Serial1 (any free pins can be used)
#define RADAR_RX_PIN 18 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 17 // ESP32 pin connected to the radar RX

AiThinker_RD_03 radar;
int lastPresence = -1; // unknown at start
unsigned long lastPrint = 0;

void setup()
{
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN); // the radar UART: 115200 8N1
    radar.begin(Serial1);
    delay(500);
    // Normal mode is the power-on default; set it anyway, in case another sketch left the radar in another mode
    if (!radar.setSystemMode(AiThinker_RD_03::NORMAL_MODE))
        Serial.println("Switching to Normal mode failed - check the wiring");
}

void loop()
{
    radar.read(); // call often: collects the bytes arrived on the UART
    if (!radar.newData()) // nothing new yet (about 10 readings per second)
        return;

    const bool present = radar.presence();
    if ((int)present != lastPresence)
    {
        lastPresence = present;
        Serial.println(present ? "Someone is there" : "No one is there");
        lastPrint = 0; // print the distance right away
    }
    if (present && millis() - lastPrint >= 1000)
    {
        lastPrint = millis();
        Serial.print("  distance: ");
        Serial.print(radar.distance());
        Serial.println(" cm");
    }
}
