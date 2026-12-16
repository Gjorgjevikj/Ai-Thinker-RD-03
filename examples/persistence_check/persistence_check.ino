/*
    persistence_check - sensor-in-the-loop test: do the parameters survive a power cycle of the Rd-03? (ESP32-S3)

    Writes a known test set through every parameter setter, saves it with saveParameters(), lets you power-cycle
    the radar, then reads everything back and reports PASS / FAIL per item.
    The original values are stored in the ESP32 NVS (Preferences), so they survive a reset of the ESP32 too and
    can be restored with 'o'.

    How the Rd-03 saves (firmware v2.0.2): plain writes are lost at power-off; saveParameters() (a write with the
    "ABD" pair of the protocol) saves all the current parameters, and after it the radar also saves every later
    write until it is powered off. Every save sets the hold threshold of gate 15 to 100, so the test set keeps it
    at 100. With SAVE_PARAMETERS 0 the test set is written plain only: then the check after the power cycle is
    expected to FAIL (if no save happened since the radar was powered on).

    Commands (Serial Monitor, 115200, any line ending):
      w  store the originals in NVS (first time only), write and save the test set, then verify it
      r  read back and compare with the test set (do this after power-cycling the radar)
      p  power-cycle the radar through MODULE_POWER_PIN (if wired)
      a  automatic run: w, p, r (needs MODULE_POWER_PIN)
      o  write and save the original values again, then forget them
      s  show the current values

    Wiring: Rd-03 TX -> RADAR_RX_PIN, Rd-03 RX -> RADAR_TX_PIN, 3.3V, GND.
    Optional: MODULE_POWER_PIN switches the radar supply (e.g. through a MOSFET or a relay).

    Memory: this sketch does not use Debug mode, so it can be built with the build flag RD03_DEBUG_FRAMES=0,
    which saves about 3.2 KB of RAM (see "Memory use and Debug mode" in the README).

    For the Ai-Thinker Rd-03 only: the Rd-03D, Rd-03E and Rd-03 V2 speak other protocols and are not supported.
    Part of the Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
    Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
*/
#include <Ai-Thinker-RD-03.h>
#include <Preferences.h>

// ESP32-S3-DevKitC-1, radar on Serial1 (any free pins can be used)
#define RADAR_RX_PIN 18 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 17 // ESP32 pin connected to the radar RX
#define MODULE_POWER_PIN -1 // -1: not wired, power-cycle the radar by hand
#define MODULE_POWER_ON HIGH
#define SAVE_PARAMETERS 1 // 1: save the test set with saveParameters(), 0: plain writes only

typedef AiThinker_RD_03 RD03;
typedef RD03::RadarParameters Params;

RD03 radar;
Preferences prefs;

bool writeSet(const Params& s, bool save)
{
    bool ok = radar.enableConfigMode(); // one command mode session for all the writes
    ok = ok && radar.setMinGate(s.minGate) && radar.setMaxGate(s.maxGate);
    ok = ok && radar.setMinFramesForDetection(s.minFramesDetect) && radar.setMinFramesForDisappear(s.minFramesDisappear);
    ok = ok && radar.setDisappearDelay(s.disappearDelay);
    for (int g = 0; ok && g < RD03::GATES; g++)
        ok = radar.setTriggerThreshold(g, s.triggerThreshold[g]) && radar.setHoldThreshold(g, s.holdThreshold[g]);
    if (ok && save)
        ok = radar.saveParameters();
    radar.disableConfigMode();
    return ok;
}

void printParams(const char* title, const Params& s)
{
    Serial.printf("%s: gates %lu..%lu, frames to detect %lu, to disappear %lu, delay %lu s\n", title,
        (unsigned long)s.minGate, (unsigned long)s.maxGate, (unsigned long)s.minFramesDetect,
        (unsigned long)s.minFramesDisappear, (unsigned long)s.disappearDelay);
    for (int g = 0; g < RD03::GATES; g++)
        Serial.printf("  gate %2d: trigger %6lu  hold %6lu\n", g, (unsigned long)s.triggerThreshold[g],
            (unsigned long)s.holdThreshold[g]);
}

int compare(const Params& e, const Params& got)
{
    int fails = 0;
    auto check = [&](const char* name, uint32_t ev, uint32_t gv) {
        const bool ok = ev == gv;
        if (!ok) fails++;
        Serial.printf("  %-26s expected %6lu got %6lu  %s\n", name, (unsigned long)ev, (unsigned long)gv, ok ? "PASS" : "FAIL");
    };
    check("min gate", e.minGate, got.minGate);
    check("max gate", e.maxGate, got.maxGate);
    check("frames to detect", e.minFramesDetect, got.minFramesDetect);
    check("frames to disappear", e.minFramesDisappear, got.minFramesDisappear);
    check("disappear delay", e.disappearDelay, got.disappearDelay);
    char name[32];
    for (int g = 0; g < RD03::GATES; g++)
    {
        snprintf(name, sizeof(name), "trigger threshold gate %d", g);
        check(name, e.triggerThreshold[g], got.triggerThreshold[g]);
        snprintf(name, sizeof(name), "hold threshold gate %d", g);
        check(name, e.holdThreshold[g], got.holdThreshold[g]);
    }
    return fails;
}

bool loadOriginal(Params& s)
{
    return prefs.getBytes("orig", &s, sizeof(s)) == sizeof(s);
}

// the test set: each value moved away from the original, staying in the documented range
bool makeTestSet(Params& t)
{
    Params o;
    if (!loadOriginal(o))
        return false;
    t = o;
    t.minGate = o.minGate == 1 ? 2 : 1;
    t.maxGate = o.maxGate == 10 ? 11 : 10;
    t.minFramesDetect = o.minFramesDetect == 2 ? 3 : 2;
    t.minFramesDisappear = o.minFramesDisappear == 8 ? 9 : 8;
    t.disappearDelay = o.disappearDelay == 7 ? 8 : 7; // seconds
    for (int g = 0; g < RD03::GATES; g++)
    {
        t.triggerThreshold[g] = o.triggerThreshold[g] + 1 + g; // a small change keeps the radar usable
        t.holdThreshold[g] = o.holdThreshold[g] + 1 + g;
    }
#if SAVE_PARAMETERS
    t.holdThreshold[RD03::GATES - 1] = 100; // every save sets it to 100 (it is the "ABD" word 0x002F)
#endif
    return true;
}

void cmdWrite()
{
    Params o, t, got;
    if (!loadOriginal(o))
    {
        if (!radar.reqParameters(o)) { Serial.println("Reading the original values failed."); return; }
        prefs.putBytes("orig", &o, sizeof(o));
        printParams("Original values stored in NVS", o);
    }
    makeTestSet(t);
    Serial.println(writeSet(t, SAVE_PARAMETERS) ? (SAVE_PARAMETERS ? "Test set written and saved." : "Test set written (plain).")
                                                : "Writing the test set FAILED (some command not acknowledged).");
    if (!radar.reqParameters(got)) { Serial.println("Reading back failed."); return; }
    Serial.println("Immediate read-back:");
    const int f = compare(t, got);
    Serial.printf("Immediate read-back: %s (%d mismatches)\n", f ? "FAIL" : "PASS", f);
    Serial.println("Now power-cycle the radar (or send 'p'), wait 2 s and send 'r'.");
}

void cmdRead()
{
    Params t, got;
    if (!makeTestSet(t)) { Serial.println("No test set written yet - send 'w' first."); return; }
    if (!radar.reqParameters(got)) { Serial.println("Reading back failed."); return; }
    Serial.println("Read-back after the power cycle:");
    const int f = compare(t, got);
    Serial.printf("PERSISTENCE: %s (%d mismatches)\n", f ? "FAIL" : "PASS", f);
}

void cmdPowerCycle()
{
#if MODULE_POWER_PIN >= 0
    Serial.println("Power-cycling the radar...");
    digitalWrite(MODULE_POWER_PIN, !MODULE_POWER_ON);
    delay(1500);
    digitalWrite(MODULE_POWER_PIN, MODULE_POWER_ON);
    delay(2000);
#else
    Serial.println("MODULE_POWER_PIN is not set - power-cycle the radar by hand.");
#endif
}

void cmdRestore()
{
    Params o;
    if (!loadOriginal(o)) { Serial.println("No original values stored."); return; }
    if (writeSet(o, true)) // saved, as the test set may have been saved
    {
        prefs.remove("orig");
        Serial.println("Original values written and saved.");
        if (o.holdThreshold[RD03::GATES - 1] != 100)
            Serial.printf("Note: the hold threshold of gate 15 was %lu; saving has set it to 100.\n",
                (unsigned long)o.holdThreshold[RD03::GATES - 1]);
    }
    else
        Serial.println("Restoring FAILED - the original values are kept in NVS, try again.");
}

void cmdShow()
{
    Params s;
    if (radar.reqParameters(s)) printParams("Current", s);
    else Serial.println("Reading failed.");
}

void setup()
{
    Serial.begin(115200);
#if MODULE_POWER_PIN >= 0
    pinMode(MODULE_POWER_PIN, OUTPUT);
    digitalWrite(MODULE_POWER_PIN, MODULE_POWER_ON);
#endif
    Serial1.begin(115200, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN); // the radar UART: 115200 8N1
    radar.begin(Serial1);
    prefs.begin("rd03chk", false);
    delay(1500);
    Serial.println("persistence_check: w=write test set, r=read back, p=power cycle, a=auto, o=restore, s=show");
    Params o;
    if (loadOriginal(o))
        printParams("Stored original values (restore with 'o')", o);
}

void loop()
{
    radar.read(); // keep the UART buffer empty
    if (!Serial.available())
        return;
    switch (Serial.read())
    {
    case 'w': cmdWrite(); break;
    case 'r': cmdRead(); break;
    case 'p': cmdPowerCycle(); break;
    case 'a':
#if MODULE_POWER_PIN >= 0
        cmdWrite(); cmdPowerCycle(); cmdRead();
#else
        Serial.println("Automatic mode needs MODULE_POWER_PIN.");
#endif
        break;
    case 'o': cmdRestore(); break;
    case 's': cmdShow(); break;
    default: break;
    }
}
