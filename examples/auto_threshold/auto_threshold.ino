/*
    auto_threshold - Ai-Thinker Rd-03 automatic threshold generation (ESP32-S3)

    The radar measures the empty area in front of it and sets the trigger and hold thresholds of all 16 gates
    from the measured background, multiplied by two factors (protocol V1.0.1, commands 0x0009 / 0x000A).
    The sketch:
      1. reads and keeps the current thresholds,
      2. counts down (leave the area in front of the radar!),
      3. starts the generation and queries the progress continuously until it reaches 100 %
         (on firmware v2.0.2 the generation advances only while the progress is being queried:
         about 1 % per 3 queries, so about 300 queries or 30 s; without queries it stops),
      4. prints the old and the new thresholds side by side.
    Then, over the Serial Monitor:
      c  run the generation again
      r  write the thresholds back that were there before the first run
      s  save the current parameters, so that they survive power-off (saveParameters();
         this also sets the hold threshold of gate 15 to 100)
    Without 's' the new thresholds last only until the radar is powered off.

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

const uint16_t TRIGGER_FACTOR_10 = 40; // trigger threshold = 4.0 x background (10..200 = 1.0..20.0)
const uint16_t HOLD_FACTOR_10 = 15;    // hold threshold = 1.5 x background
const int COUNTDOWN_SECONDS = 10;      // time to leave the area before the generation starts
const unsigned long MAX_WAIT_MS = 120000;  // about 30 s are needed
const unsigned long QUERY_INTERVAL_MS = 50; // the generation advances only while it is queried

typedef AiThinker_RD_03 RD03;
RD03 radar;
RD03::RadarParameters original; // the parameters before the first run
bool haveOriginal = false;

void printThresholds(const RD03::RadarParameters& before, const RD03::RadarParameters& after)
{
    Serial.println("gate  trigger before -> after (dB)   hold before -> after (dB)");
    for (int g = 0; g < RD03::GATES; g++)
        Serial.printf("%4d  %6lu -> %6lu (%4.1f)       %6lu -> %6lu (%4.1f)\n", g,
            (unsigned long)before.triggerThreshold[g], (unsigned long)after.triggerThreshold[g],
            RD03::linearTodB(after.triggerThreshold[g]),
            (unsigned long)before.holdThreshold[g], (unsigned long)after.holdThreshold[g],
            RD03::linearTodB(after.holdThreshold[g]));
}

void generate()
{
    RD03::RadarParameters before;
    if (!radar.reqParameters(before))
    {
        Serial.println("Reading the parameters failed - check the wiring");
        return;
    }
    if (!haveOriginal)
    {
        original = before;
        haveOriginal = true;
    }

    Serial.printf("Leave the area in front of the radar - the generation starts in %d s\n", COUNTDOWN_SECONDS);
    for (int i = COUNTDOWN_SECONDS; i > 0; i--)
    {
        Serial.printf("%d ", i);
        delay(1000);
    }
    Serial.println();

    if (!radar.startAutoThreshold(TRIGGER_FACTOR_10, HOLD_FACTOR_10))
    {
        Serial.println("Starting the threshold generation failed");
        return;
    }
    const unsigned long start = millis();
    unsigned long lastPrint = 0;
    uint16_t percent = 0;
    int failures = 0;
    while (percent < 100 && millis() - start < MAX_WAIT_MS && failures < 10)
    {
        const unsigned long t = millis();
        while (millis() - t < QUERY_INTERVAL_MS)
            radar.read(); // keep the UART buffer empty while waiting
        if (!radar.reqAutoThresholdProgress(percent))
            failures++;
        else if (millis() - lastPrint >= 1000 || percent >= 100)
        {
            lastPrint = millis();
            Serial.printf("  %2lu s: %u %%\n", (millis() - start) / 1000, percent);
        }
    }
    if (percent < 100)
    {
        Serial.println(failures ? "The progress query failed" : "The generation did not finish");
        return;
    }
    RD03::RadarParameters after;
    if (radar.reqParameters(after))
        printThresholds(before, after);
    Serial.println("Send c (again), r (restore the old thresholds) or s (save)");
}

void restore()
{
    if (!haveOriginal)
        return;
    bool ok = radar.enableConfigMode(); // one command mode session for the 32 writes
    for (int g = 0; ok && g < RD03::GATES; g++)
        ok = radar.setTriggerThreshold(g, original.triggerThreshold[g]) && radar.setHoldThreshold(g, original.holdThreshold[g]);
    radar.disableConfigMode();
    Serial.println(ok ? "The old thresholds are written back" : "Writing the old thresholds FAILED");
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN); // the radar UART: 115200 8N1
    radar.begin(Serial1);
    delay(1500);

    char fw[16];
    if (radar.reqFirmwareVersion(fw, sizeof fw))
        Serial.printf("Firmware %s\n", fw);
    generate();
}

void loop()
{
    radar.read(); // keep the UART buffer empty
    switch (Serial.read())
    {
    case 'c': generate(); break;
    case 'r': restore(); break;
    case 's': Serial.println(radar.saveParameters() ? "Saved" : "Saving FAILED"); break;
    }
}
