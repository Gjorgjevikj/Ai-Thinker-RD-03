/*
    configure_and_persist - read, change, verify and save Ai-Thinker Rd-03 parameters (ESP32-S3)

    1. reads all the parameters
    2. changes the highest gate, the disappear delay and the trigger threshold of gate 3
    3. reads them back to verify the change
    4. SAVE_TO_FLASH 0 (default): writes the original values back. Nothing is saved, the radar is unchanged.
       SAVE_TO_FLASH 1: keeps the new values and saves them with saveParameters(), so that they survive power-off.

    How the Rd-03 saves (tested on firmware v2.0.2):
      - plain writes change the parameters only until the radar is powered off
      - saveParameters() (a write with the "ABD" pair of the protocol) saves ALL the current parameters;
        after it the radar also saves every later write, until it is powered off
      - every save sets the hold threshold of gate 15 to 100 (its parameter word is the "ABD" word 0x002F)
    So: make all the changes, then call saveParameters() once.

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

#define SAVE_TO_FLASH 0
#define TEST_GATE 3

typedef AiThinker_RD_03 RD03;
RD03 radar;

void printParameters(const char* title, const RD03::RadarParameters& p)
{
    Serial.println(title);
    Serial.printf("  gates %lu..%lu (%lu..%lu cm), disappear delay %lu s, frames to detect %lu, to disappear %lu\n",
        (unsigned long)p.minGate, (unsigned long)p.maxGate,
        (unsigned long)(p.minGate * RD03::GATE_CM), (unsigned long)((p.maxGate + 1) * RD03::GATE_CM),
        (unsigned long)p.disappearDelay, (unsigned long)p.minFramesDetect, (unsigned long)p.minFramesDisappear);
    Serial.println("  gate  trigger         hold");
    for (int g = 0; g < RD03::GATES; g++)
        Serial.printf("  %4d  %6lu %5.1f dB  %6lu %5.1f dB\n", g,
            (unsigned long)p.triggerThreshold[g], RD03::linearTodB(p.triggerThreshold[g]),
            (unsigned long)p.holdThreshold[g], RD03::linearTodB(p.holdThreshold[g]));
}

bool writeValues(uint32_t maxGate, uint32_t delaySeconds, uint32_t trigger)
{
    bool ok = radar.enableConfigMode(); // optional: one command mode session for all the writes
    ok = ok && radar.setMaxGate(maxGate);
    ok = ok && radar.setDisappearDelay(delaySeconds);
    ok = ok && radar.setTriggerThreshold(TEST_GATE, trigger);
    radar.disableConfigMode();
    return ok;
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN); // the radar UART: 115200 8N1
    radar.begin(Serial1);
    delay(1500);

    // 1. read
    RD03::RadarParameters orig;
    if (!radar.reqParameters(orig))
    {
        Serial.println("Reading the parameters failed - check the wiring");
        return;
    }
    printParameters("Original parameters:", orig);

    // 2. change - values that differ from the current ones
    const uint32_t newGate = orig.maxGate == 8 ? 9 : 8;
    const uint32_t newDelay = orig.disappearDelay == 30 ? 40 : 30;
    uint32_t newTrigger = RD03::dBToLinear(30.0f); // 1000
    if (newTrigger == orig.triggerThreshold[TEST_GATE])
        newTrigger = RD03::dBToLinear(33.0f);
    bool ok = writeValues(newGate, newDelay, newTrigger);
    Serial.println(ok ? "\nNew values written." : "\nWriting the new values FAILED.");

    // 3. verify
    RD03::RadarParameters p;
    ok = radar.reqParameters(p) && p.maxGate == newGate && p.disappearDelay == newDelay
        && p.triggerThreshold[TEST_GATE] == newTrigger;
    Serial.printf("Read back: highest gate %lu, delay %lu s, trigger of gate %d %lu - %s\n", (unsigned long)p.maxGate,
        (unsigned long)p.disappearDelay, TEST_GATE, (unsigned long)p.triggerThreshold[TEST_GATE], ok ? "OK" : "MISMATCH");

#if SAVE_TO_FLASH
    // 4. save: the new values (and every other current parameter) survive power-off
    ok = radar.saveParameters();
    Serial.println(ok ? "Saved. Power the radar off and on, then run this sketch again to see the saved values."
                      : "Saving FAILED.");
#else
    // 4. restore the original values (plain writes, so the saved parameters are not touched)
    ok = writeValues(orig.maxGate, orig.disappearDelay, orig.triggerThreshold[TEST_GATE]);
    Serial.println(ok ? "Original values written back." : "Writing the original values back FAILED.");
#endif
}

void loop()
{
    radar.read(); // keep the UART buffer empty
}
