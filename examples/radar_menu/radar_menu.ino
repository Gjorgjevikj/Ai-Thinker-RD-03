/*
    radar_menu - menu on the serial monitor for configuring and reading the Ai-Thinker Rd-03 (ESP32-S3)

    At the start the sketch
      1. checks that the radar answers (it opens and closes the command mode),
      2. reads its protocol and firmware version, serial number and parameters,
      3. finds out which commands the module supports. Only commands that change nothing are used for that.
    The menu then offers only what the connected module supports.

    Before a library function is called, the call is printed with its arguments, and after it the result:
        >> radar.setTriggerThreshold(gate = 3, value = 1000)
        << OK (14 ms)

    Using it: serial monitor at 115200 with line ending "New Line" (or "Both NL & CR").
    Type the number of a command and press Enter. When a value is asked for:
      Enter alone keeps the value shown as "now", q cancels the command (nothing is changed).
    Thresholds can be typed as linear values (1000) or in dB (30dB); 10 * log10(value) = dB.

    Please note:
      - the changes are kept only until the radar is powered off; "Save the parameters" saves them all
        (and after it the radar also saves every later change, until it is powered off). Saving sets the hold
        threshold of gate 15 to 100, as that is the "ABD" word of the protocol (tested on firmware v2.0.2)
      - the radar does not report its system mode; the menu tells it from the data that the radar sends
      - the Rd-03 has no commands for a restart, a factory reset or another baud rate (always 115200)

    Wiring: Rd-03 TX -> RADAR_RX_PIN, Rd-03 RX -> RADAR_TX_PIN, 3.3V, GND.

    Memory: this sketch uses Debug mode (RDMaps), so it needs RD03_DEBUG_FRAMES=1, the default, and a large UART
    receive buffer (see "Memory use and Debug mode" in the README).

    For the Ai-Thinker Rd-03 only: the Rd-03D, Rd-03E and Rd-03 V2 speak other protocols and are not supported.
    Part of the Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
    Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
*/
#include <Ai-Thinker-RD-03.h>
#include <stdarg.h>
#include <math.h>

// ESP32-S3-DevKitC-1, radar on Serial1 (any free pins can be used)
#define RADAR_RX_PIN 18 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 17 // ESP32 pin connected to the radar RX

// no pause between the commands is needed and 300 ms is enough for every answer (measured with ack_timing);
// both can be changed in the menu
#define INTER_COMMAND_DELAY_MS 0
#define ACK_TIMEOUT_MS 300

#define LIVE_PRINT_MS 500      // how often the live data are printed
#define DATA_TIMEOUT_MS 2000   // wait for data
#define AUTO_THRESHOLD_MAX_MS 120000UL // the generation needs about 30 s of continuous progress queries
#define INPUT_SIZE 40          // longest input line
#define MENU_WIDTH 40          // characters in a column of the menu

typedef AiThinker_RD_03 R; // shorter names for the enums of the library

// what the connected module supports (see inspectRadar())
struct Features
{
    bool firmware, serial, parameters, frames, autoThreshold;
};

R radar;
Features has;
bool found = false; // the radar answers
unsigned long calledAt = 0;

// ---------------------------------------------------------------- input from the serial monitor

bool afterCR = false; // the last character read was CR: a LF that follows belongs to the same line end

// waits for a line (without the line end), the radar data are processed meanwhile
void readLine(char* line, int size)
{
    int n = 0;
    for (;;)
    {
        radar.read(); // keep the UART buffer empty
        if (!Serial.available())
        {
            delay(1);
            continue;
        }
        const char c = Serial.read();
        if (c == '\n' && afterCR) // the second half of CR LF
        {
            afterCR = false;
            continue;
        }
        afterCR = c == '\r';
        if (c == '\r' || c == '\n')
            break;
        if (c == '\b' || c == 127) // backspace
            n = n > 0 ? n - 1 : 0;
        else if (n < size - 1 && (c > ' ' || (c == ' ' && n > 0))) // no leading spaces
            line[n++] = c;
    }
    while (n > 0 && line[n - 1] == ' ') // no trailing spaces
        n--;
    line[n] = 0;
    Serial.println(line); // echo
}

// any key pressed? (the rest of the line is dropped)
bool keyPressed()
{
    if (!Serial.available())
        return false;
    const bool lineEnd = Serial.read() == '\n' && afterCR; // the rest of the previous line, not a new key
    afterCR = false;
    if (lineEnd)
        return false;
    delay(50);
    while (Serial.available())
        Serial.read();
    return true;
}

bool isCancel(const char* line)
{
    return strcmp(line, "q") == 0 || strcmp(line, "Q") == 0;
}

// converts a whole line to a number, false if it is anything else
bool parseNumber(const char* line, long& value)
{
    char* end;
    value = strtol(line, &end, 10);
    return end != line && *end == 0;
}

// Asks for a number lowest..highest until a valid one is entered. Enter keeps the current value.
// Returns false if the user cancelled.
bool askNumber(const char* what, long lowest, long highest, long current, long& value)
{
    char line[INPUT_SIZE];
    for (;;)
    {
        Serial.printf("  %s [%ld..%ld], now %ld, q = cancel: ", what, lowest, highest, current);
        readLine(line, sizeof(line));
        if (isCancel(line))
            return false;
        if (line[0] == 0)
        {
            value = current;
            return true;
        }
        if (parseNumber(line, value) && value >= lowest && value <= highest)
            return true;
        Serial.printf("  Please enter a whole number from %ld to %ld.\n", lowest, highest);
    }
}

const uint32_t MAX_THRESHOLD = 65535; // the automatic generation does not go higher either

// Asks for a threshold: a linear value or a value in dB ("30dB"). Enter keeps the current value.
bool askThreshold(const char* what, uint32_t current, uint32_t& value)
{
    char line[INPUT_SIZE];
    for (;;)
    {
        Serial.printf("  %s [1..%lu or 0dB..48.1dB], now %lu (%.1f dB), q = cancel: ", what, (unsigned long)MAX_THRESHOLD,
            (unsigned long)current, R::linearTodB(current));
        readLine(line, sizeof(line));
        if (isCancel(line))
            return false;
        if (line[0] == 0)
        {
            value = current;
            return true;
        }
        char* end;
        const float number = strtof(line, &end);
        const bool dB = end != line && (strcmp(end, "dB") == 0 || strcmp(end, "db") == 0 || strcmp(end, "DB") == 0);
        long linear;
        if (dB && number >= 0 && R::dBToLinear(number) <= MAX_THRESHOLD)
        {
            value = R::dBToLinear(number);
            Serial.printf("  %.1f dB = %lu\n", number, (unsigned long)value);
            return true;
        }
        if (!dB && parseNumber(line, linear) && linear >= 1 && linear <= (long)MAX_THRESHOLD)
        {
            value = linear;
            return true;
        }
        Serial.printf("  Please enter a whole number from 1 to %lu, or a value in dB such as 30dB.\n", (unsigned long)MAX_THRESHOLD);
    }
}

// Asks for one of n options, current = index of the current one or -1 if it is not known.
// Returns the index of the chosen option or -1 if the user cancelled.
int askChoice(const char* what, const char* const* options, int n, int current)
{
    char line[INPUT_SIZE];
    Serial.printf("  %s:\n", what);
    for (int i = 0; i < n; i++)
        Serial.printf("    %d) %s%s\n", i + 1, options[i], i == current ? "   <- now" : "");
    for (;;)
    {
        Serial.printf("  Choose 1..%d, %sq = cancel: ", n, current >= 0 ? "Enter = keep, " : "");
        readLine(line, sizeof(line));
        long value;
        if (isCancel(line))
            return -1;
        if (line[0] == 0 && current >= 0)
            return current;
        if (parseNumber(line, value) && value >= 1 && value <= n)
            return value - 1;
        Serial.printf("  Please enter a number from 1 to %d.\n", n);
    }
}

bool askYes(const char* question)
{
    char line[INPUT_SIZE];
    Serial.printf("  %s (y/n): ", question);
    readLine(line, sizeof(line));
    return line[0] == 'y' || line[0] == 'Y';
}

void cancelled()
{
    Serial.println("  Cancelled, nothing was changed.");
}

// ---------------------------------------------------------------- reporting the calls

// prints the library call that is about to be made
void call(const char* format, ...)
{
    char text[160];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    Serial.printf(">> radar.%s\n", text);
    calledAt = millis();
}

// prints the result of the call, returns ok
bool result(bool ok)
{
    const unsigned long took = millis() - calledAt;
    if (ok)
        Serial.printf("<< OK (%lu ms)\n", took);
    else
        Serial.printf("<< FAILED: no answer or rejected by the radar (%lu ms)\n", took);
    return ok;
}

// ---------------------------------------------------------------- reading the radar

bool readFirmware()
{
    char text[24];
    call("reqFirmwareVersion(text, %u)", (unsigned)sizeof(text));
    if (!result(radar.reqFirmwareVersion(text, sizeof(text))))
        return false;
    Serial.printf("   Firmware: %s\n", text);
    return true;
}

bool readSerial()
{
    char text[24];
    call("reqSerialNumber(text, %u)", (unsigned)sizeof(text));
    if (!result(radar.reqSerialNumber(text, sizeof(text))))
        return false;
    Serial.printf("   Serial number: %s\n", text);
    return true;
}

bool readProtocol()
{
    call("enableConfigMode()"); // the radar reports the versions when it enters the command mode
    if (!result(radar.enableConfigMode()))
        return false;
    call("disableConfigMode()");
    result(radar.disableConfigMode());
    Serial.printf("<< protocolVersion() = %u, commandBufferSize() = %u\n", radar.protocolVersion(), radar.commandBufferSize());
    return true;
}

bool readParameters(R::RadarParameters& p)
{
    call("reqParameters(p)");
    return result(radar.reqParameters(p));
}

void printParameters(const R::RadarParameters& p)
{
    Serial.printf("   Detection range: gates %lu..%lu = %lu..%lu cm (%d cm per gate)\n", (unsigned long)p.minGate,
        (unsigned long)p.maxGate, (unsigned long)(p.minGate * R::GATE_CM), (unsigned long)((p.maxGate + 1) * R::GATE_CM), R::GATE_CM);
    Serial.printf("   Frames to detect: %lu, frames to disappear: %lu, disappear delay: %lu s\n",
        (unsigned long)p.minFramesDetect, (unsigned long)p.minFramesDisappear, (unsigned long)p.disappearDelay);
    Serial.println("   Thresholds  gate  trigger            hold");
    for (int g = 0; g < R::GATES; g++)
        Serial.printf("               %4d  %6lu (%4.1f dB)  %6lu (%4.1f dB)\n", g,
            (unsigned long)p.triggerThreshold[g], R::linearTodB(p.triggerThreshold[g]),
            (unsigned long)p.holdThreshold[g], R::linearTodB(p.holdThreshold[g]));
}

bool showParameters()
{
    R::RadarParameters p;
    if (!readParameters(p))
        return false;
    printParameters(p);
    return true;
}

// the frame counts are not in the protocol document (parameters 0x0002 / 0x0003)
bool readFrameCounts()
{
    uint32_t v;
    call("reqParameter(MIN_FRAMES_DETECT, value)");
    if (!result(radar.reqParameter(R::MIN_FRAMES_DETECT, v)))
        return false;
    Serial.printf("   Frames to detect: %lu\n", (unsigned long)v);
    return true;
}

bool readAutoThresholdProgress()
{
    uint16_t percent;
    call("reqAutoThresholdProgress(percent)");
    if (!result(radar.reqAutoThresholdProgress(percent)))
        return false;
    Serial.printf("   Automatic threshold: %u %%\n", percent);
    return true;
}

// ---------------------------------------------------------------- data

const char* dataName(R::DataType t)
{
    return t == R::NORMAL_DATA ? "Normal mode (text lines)" : t == R::REPORT_DATA ? "Report mode (gate energies)"
        : t == R::DEBUG_DATA ? "Debug mode (RDMaps)" : "nothing";
}

// waits for new data, returns its type (NO_DATA if none arrives)
R::DataType waitForData(unsigned long timeout)
{
    radar.read();
    radar.newData(); // forget the data received until now
    const unsigned long start = millis();
    while (millis() - start < timeout)
    {
        radar.read();
        if (radar.newData())
            return radar.dataType();
        delay(1);
    }
    return R::NO_DATA;
}

bool showMode()
{
    Serial.println(">> radar.read(), radar.newData(), radar.dataType()");
    const R::DataType t = waitForData(DATA_TIMEOUT_MS);
    Serial.printf("   The radar is sending: %s\n", dataName(t));
    return t != R::NO_DATA;
}

void printData()
{
    switch (radar.dataType())
    {
    case R::NORMAL_DATA:
        Serial.printf("%-8s distance %5u cm\n", radar.presence() ? "PRESENT" : "-", radar.distance());
        break;
    case R::REPORT_DATA:
        Serial.printf("%-8s distance %5u cm | dB:", radar.presence() ? "PRESENT" : "-", radar.distance());
        for (int g = 0; g < radar.reportGates(); g++)
            Serial.printf(" %2.0f", R::linearTodB(radar.energyAtGate(g)));
        Serial.println();
        break;
    case R::DEBUG_DATA:
    {
        int bestD = 0, bestG = 0;
        uint32_t best = 0;
        for (int d = 0; d < R::DOPPLER_BINS; d++)
            for (int g = 0; g < R::GATES; g++)
                if (radar.doppler(d, g) > best)
                {
                    best = radar.doppler(d, g);
                    bestD = d;
                    bestG = g;
                }
        Serial.printf("RDMap: strongest point Doppler bin %2d, gate %2d (%4d cm): %lu (%.1f dB)\n", bestD, bestG,
            bestG * R::GATE_CM, (unsigned long)best, R::linearTodB(best));
        break;
    }
    default:
        break;
    }
}

bool liveData()
{
    Serial.println(">> radar.read() in a loop and the getters of the data. Press Enter to stop");
    unsigned long lastPrint = millis() - LIVE_PRINT_MS, lastData = millis();
    radar.newData(); // forget the data received until now
    while (!keyPressed())
    {
        radar.read();
        if (radar.newData())
        {
            lastData = millis();
            if (millis() - lastPrint >= LIVE_PRINT_MS)
            {
                lastPrint = millis();
                printData();
            }
        }
        else if (millis() - lastData > DATA_TIMEOUT_MS)
        {
            Serial.println("   No data from the radar");
            lastData = millis();
        }
        delay(1);
    }
    return true;
}

bool setMode()
{
    const char* const options[] = { "Normal: presence and distance as text lines (power-on default)",
        "Report: presence, distance and the energy of each gate", "Debug: range-Doppler maps (about 6 KB/s)" };
    const char* const names[] = { "NORMAL_MODE", "REPORT_MODE", "DEBUG_MODE" };
    const R::SystemMode modes[] = { R::NORMAL_MODE, R::REPORT_MODE, R::DEBUG_MODE };
    const R::DataType now = waitForData(DATA_TIMEOUT_MS);
    const int current = now == R::NORMAL_DATA ? 0 : now == R::REPORT_DATA ? 1 : now == R::DEBUG_DATA ? 2 : -1;
    const int i = askChoice("System mode", options, 3, current);
    if (i < 0)
    {
        cancelled();
        return false;
    }
    call("setSystemMode(%s)", names[i]);
    return result(radar.setSystemMode(modes[i])) && showMode();
}

// ---------------------------------------------------------------- finding and inspecting the radar

// a failed query is repeated once, so that one lost command does not hide a feature
bool supports(bool (*query)())
{
    return query() || query();
}

void printFeature(const char* name, bool supported)
{
    Serial.printf("   %-42s %s\n", name, supported ? "yes" : "no, not offered in the menu");
}

// reads everything from the module and finds out what it supports (changes nothing)
bool connectRadar()
{
    Print* const log = radar.logger();
    const R::LogLevel level = radar.logLevelSet();
    radar.setLogger(nullptr); // no warnings about the missing answers, they are expected here
    Serial.println("\n=== Reading the module === (commands that it does not support will fail)");
    showMode();
    found = supports(readProtocol);
    if (found)
    {
        has.firmware = supports(readFirmware);
        has.serial = supports(readSerial);
        has.parameters = supports(showParameters);
        has.frames = has.parameters && supports(readFrameCounts);
        has.autoThreshold = supports(readAutoThresholdProgress);

        Serial.println("\n=== Supported by this module ===");
        printFeature("Firmware version (undocumented)", has.firmware);
        printFeature("Serial number (undocumented)", has.serial);
        printFeature("Parameters (range, delay, thresholds)", has.parameters);
        printFeature("Frame counts (undocumented)", has.frames);
        printFeature("Automatic threshold generation", has.autoThreshold);
    }
    else
        Serial.println("The radar does not answer. Check the wiring (TX and RX crossed), the pins and the power supply.");
    radar.setLogger(log, level);
    return found;
}

// ---------------------------------------------------------------- configuring the radar

// prints whether the radar stored what was requested
bool checkStored(bool same)
{
    Serial.println(same ? "   Checked, the radar stored the requested values." : "   NOT as requested, see the values above.");
    return same;
}

bool setRange()
{
    R::RadarParameters p;
    long minGate, maxGate;
    if (!readParameters(p))
        return false;
    if (!askNumber("Nearest gate (70 cm each)", 0, R::GATES - 1, p.minGate, minGate)
        || !askNumber("Farthest gate", minGate, R::GATES - 1, p.maxGate < (uint32_t)minGate ? minGate : p.maxGate, maxGate))
    {
        cancelled();
        return false;
    }
    // the range must stay valid after each command: move the farthest gate first if the range moves away
    const bool maxFirst = (uint32_t)minGate > p.maxGate;
    for (int step = 0; step < 2; step++)
    {
        if ((step == 0) == maxFirst)
        {
            call("setMaxGate(%ld)", maxGate);
            if (!result(radar.setMaxGate(maxGate)))
                return false;
        }
        else
        {
            call("setMinGate(%ld)", minGate);
            if (!result(radar.setMinGate(minGate)))
                return false;
        }
    }
    if (!readParameters(p))
        return false;
    Serial.printf("   Gates %lu..%lu\n", (unsigned long)p.minGate, (unsigned long)p.maxGate);
    return checkStored(p.minGate == (uint32_t)minGate && p.maxGate == (uint32_t)maxGate);
}

bool setDelay()
{
    R::RadarParameters p;
    long seconds;
    if (!readParameters(p))
        return false;
    if (!askNumber("Disappear delay in seconds", 0, 65535, p.disappearDelay, seconds))
    {
        cancelled();
        return false;
    }
    call("setDisappearDelay(%ld)", seconds);
    if (!result(radar.setDisappearDelay(seconds)) || !readParameters(p))
        return false;
    Serial.printf("   Disappear delay %lu s\n", (unsigned long)p.disappearDelay);
    return checkStored(p.disappearDelay == (uint32_t)seconds);
}

bool setFrames()
{
    R::RadarParameters p;
    long detect, disappear;
    if (!readParameters(p))
        return false;
    if (!askNumber("Frames to detect a person", 1, 100, p.minFramesDetect, detect)
        || !askNumber("Frames to decide that no one is there", 1, 100, p.minFramesDisappear, disappear))
    {
        cancelled();
        return false;
    }
    call("setMinFramesForDetection(%ld)", detect);
    if (!result(radar.setMinFramesForDetection(detect)))
        return false;
    call("setMinFramesForDisappear(%ld)", disappear);
    if (!result(radar.setMinFramesForDisappear(disappear)) || !readParameters(p))
        return false;
    Serial.printf("   Frames to detect %lu, to disappear %lu\n", (unsigned long)p.minFramesDetect, (unsigned long)p.minFramesDisappear);
    return checkStored(p.minFramesDetect == (uint32_t)detect && p.minFramesDisappear == (uint32_t)disappear);
}

bool setThresholds()
{
    const long ALL = R::GATES; // the number after the last gate
    R::RadarParameters p;
    long gate;
    uint32_t trigger, hold;
    if (!readParameters(p))
        return false;
    printParameters(p);
    Serial.printf("  Which gate? 0..%d = one gate, %ld = all the gates with the same values\n", R::GATES - 1, ALL);
    if (!askNumber("Gate", 0, ALL, ALL, gate))
    {
        cancelled();
        return false;
    }
    const int shown = gate == ALL ? 0 : gate; // the gate whose values are offered as the current ones
    if (gate == ALL)
        Serial.println("  The values shown as \"now\" are those of gate 0");
    Serial.println("  A person is detected above the trigger threshold and kept while the energy is above the hold threshold.");
    if (!askThreshold("Trigger threshold", p.triggerThreshold[shown], trigger)
        || !askThreshold("Hold threshold", p.holdThreshold[shown], hold))
    {
        cancelled();
        return false;
    }
    bool ok = true;
    if (gate == ALL)
    {
        call("enableConfigMode()"); // one command mode session for the 32 commands
        ok = result(radar.enableConfigMode());
        call("setTriggerThreshold(g, %lu) and setHoldThreshold(g, %lu) for g = 0..%d", (unsigned long)trigger,
            (unsigned long)hold, R::GATES - 1);
        for (int g = 0; ok && g < R::GATES; g++)
            ok = radar.setTriggerThreshold(g, trigger) && radar.setHoldThreshold(g, hold);
        result(ok);
        call("disableConfigMode()");
        result(radar.disableConfigMode());
    }
    else
    {
        call("setTriggerThreshold(gate = %ld, value = %lu)", gate, (unsigned long)trigger);
        ok = result(radar.setTriggerThreshold(gate, trigger));
        call("setHoldThreshold(gate = %ld, value = %lu)", gate, (unsigned long)hold);
        ok = result(radar.setHoldThreshold(gate, hold)) && ok;
    }
    if (!ok || !readParameters(p))
        return false;
    printParameters(p);
    bool same = true;
    for (int g = 0; g < R::GATES; g++)
        if ((gate == ALL || g == gate) && (p.triggerThreshold[g] != trigger || p.holdThreshold[g] != hold))
        {
            Serial.printf("   Note: the radar stored other values than requested for gate %d\n", g);
            same = false;
        }
    return checkStored(same);
}

bool autoThreshold()
{
    long trigger10, hold10;
    Serial.println("  The radar measures the empty area and sets all 32 thresholds to factor x the measured background.");
    if (!askNumber("Trigger factor x 10 (40 = 4.0)", 10, 200, 40, trigger10)
        || !askNumber("Hold factor x 10 (15 = 1.5)", 10, 200, 15, hold10)
        || !askYes("All the thresholds will be replaced. Leave the area in front of the radar now. Start?"))
    {
        cancelled();
        return false;
    }
    R::RadarParameters before;
    if (!readParameters(before))
        return false;
    call("startAutoThreshold(triggerFactor10 = %ld, holdFactor10 = %ld)", trigger10, hold10);
    if (!result(radar.startAutoThreshold(trigger10, hold10)))
        return false;
    // on firmware v2.0.2 the generation advances only while the progress is queried
    Serial.println(">> radar.reqAutoThresholdProgress(percent) every 50 ms until 100 %");
    const unsigned long start = millis();
    unsigned long lastPrint = 0;
    uint16_t percent = 0;
    int failures = 0;
    while (percent < 100 && failures < 10 && millis() - start < AUTO_THRESHOLD_MAX_MS)
    {
        const unsigned long t = millis();
        while (millis() - t < 50)
            radar.read();
        if (!radar.reqAutoThresholdProgress(percent))
            failures++;
        else if (millis() - lastPrint >= 2000 || percent >= 100)
        {
            lastPrint = millis();
            Serial.printf("   %2lu s: %u %%\n", (millis() - start) / 1000, percent);
        }
    }
    calledAt = start;
    if (!result(percent >= 100))
        return false;
    R::RadarParameters after;
    if (!readParameters(after))
        return false;
    Serial.println("   gate  trigger before -> after       hold before -> after");
    for (int g = 0; g < R::GATES; g++)
        Serial.printf("   %4d  %6lu -> %6lu (%4.1f dB)  %6lu -> %6lu (%4.1f dB)\n", g,
            (unsigned long)before.triggerThreshold[g], (unsigned long)after.triggerThreshold[g], R::linearTodB(after.triggerThreshold[g]),
            (unsigned long)before.holdThreshold[g], (unsigned long)after.holdThreshold[g], R::linearTodB(after.holdThreshold[g]));
    Serial.println("   The new thresholds are kept until the radar is powered off; use \"Save the parameters\" to keep them.");
    return true;
}

bool saveParameters()
{
    if (!askYes("Save ALL the current parameters in the radar (the hold threshold of gate 15 becomes 100)?"))
    {
        cancelled();
        return false;
    }
    call("saveParameters()");
    if (!result(radar.saveParameters()))
        return false;
    Serial.println("   Saved. Until the radar is powered off, it now also saves every later change.");
    return true;
}

// ---------------------------------------------------------------- settings of the library (nothing is sent to the radar)

bool setTimeout()
{
    long ms;
    if (!askNumber("Longest wait for an answer of the radar (ACK) in ms", 10, 2000, radar.getFrameTimeOut(), ms))
    {
        cancelled();
        return false;
    }
    call("setFrameTimeOut(%ld)", ms);
    radar.setFrameTimeOut(ms);
    Serial.printf("<< getFrameTimeOut() = %lu\n", radar.getFrameTimeOut());
    return true;
}

bool setCommandDelay()
{
    long ms;
    if (!askNumber("Shortest time between two commands in ms", 0, 1000, radar.getInterCommandDelay(), ms))
    {
        cancelled();
        return false;
    }
    call("setInterCommandDelay(%ld)", ms);
    radar.setInterCommandDelay(ms);
    Serial.printf("<< getInterCommandDelay() = %lu\n", radar.getInterCommandDelay());
    return true;
}

bool setPersistentWrites()
{
    const char* const options[] = { "off: plain writes, kept until power-off (default)",
        "on: every write saves all the parameters (sets the hold threshold of gate 15 to 100)" };
    const int i = askChoice("Persistent writes", options, 2, radar.persistent() ? 1 : 0);
    if (i < 0)
    {
        cancelled();
        return false;
    }
    call("setPersistent(%s)", i ? "true" : "false");
    radar.setPersistent(i == 1);
    Serial.printf("<< persistent() = %s\n", radar.persistent() ? "true" : "false");
    return true;
}

// ---------------------------------------------------------------- menu

// when an item is offered
bool always() { return true; }
bool hasFirmware() { return has.firmware; }
bool hasSerial() { return has.serial; }
bool hasParameters() { return has.parameters; }
bool hasFrames() { return has.frames; }
bool hasAutoThreshold() { return has.autoThreshold; }

struct MenuItem
{
    int column;        // 0 = left, 1 = right
    const char* group; // heading, printed when it changes
    const char* text;  // at most MENU_WIDTH - 7 characters
    bool (*available)();
    bool (*run)();
};

// first all the items of the left column, then those of the right one
const MenuItem menu[] = {
    { 0, "Read", "Firmware version", hasFirmware, readFirmware },
    { 0, "Read", "Serial number", hasSerial, readSerial },
    { 0, "Read", "Protocol version", always, readProtocol },
    { 0, "Read", "All the parameters", hasParameters, showParameters },

    { 0, "Data", "Show live data", always, liveData },
    { 0, "Data", "Which mode is the radar in", always, showMode },
    { 0, "Data", "System mode (Normal/Report/Debug)", always, setMode },

    { 0, "Library settings", "Timeout for the answers (ACK)", always, setTimeout },
    { 0, "Library settings", "Delay between commands", always, setCommandDelay },
    { 0, "Library settings", "Persistent writes", always, setPersistentWrites },

    { 1, "Configure", "Detection range (gates)", hasParameters, setRange },
    { 1, "Configure", "Disappear delay", hasParameters, setDelay },
    { 1, "Configure", "Frames to detect / disappear", hasFrames, setFrames },
    { 1, "Configure", "Thresholds of the gates", hasParameters, setThresholds },
    { 1, "Configure", "Automatic threshold", hasAutoThreshold, autoThreshold },
    { 1, "Configure", "Save the parameters", hasParameters, saveParameters },

    { 1, "Module", "Find and inspect again", always, connectRadar }
};
const int N_MENU = sizeof(menu) / sizeof(menu[0]);

// prints the available items in two columns, numbered from 1, and puts their indexes in shown[]
// returns how many there are
int printMenu(int* shown)
{
    struct Cell
    {
        int number; // 0 = heading of a group
        const char* text;
    };
    Cell cells[2][2 * N_MENU]; // enough even if every item had its own heading
    int rows[2] = { 0, 0 };
    int n = 0;
    const char* group = "";
    for (int i = 0; i < N_MENU; i++)
    {
        if (!menu[i].available())
            continue;
        const int c = menu[i].column;
        if (strcmp(group, menu[i].group) != 0)
        {
            group = menu[i].group;
            cells[c][rows[c]++] = { 0, group };
        }
        shown[n++] = i;
        cells[c][rows[c]++] = { n, menu[i].text };
    }

    Serial.printf("\n=== Menu === Rd-03, persistent writes %s\n", radar.persistent() ? "ON" : "off");
    for (int row = 0; row < rows[0] || row < rows[1]; row++)
    {
        for (int c = 0; c < 2; c++)
        {
            char text[MENU_WIDTH + 1] = "";
            if (row < rows[c] && cells[c][row].number)
                snprintf(text, sizeof(text), "  %2d) %s", cells[c][row].number, cells[c][row].text);
            else if (row < rows[c])
                snprintf(text, sizeof(text), " %s", cells[c][row].text);
            if (c == 0)
                Serial.printf("%-*s", MENU_WIDTH, text); // filled with spaces up to the right column
            else
                Serial.println(text);
        }
    }
    return n;
}

void setup()
{
    Serial.begin(115200);
    Serial1.setRxBufferSize(4096); // before begin(): room for the RDMap stream of Debug mode
    Serial1.begin(115200, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN); // the radar UART: 115200 8N1
    radar.begin(Serial1);
    radar.setInterCommandDelay(INTER_COMMAND_DELAY_MS);
    radar.setFrameTimeOut(ACK_TIMEOUT_MS);
    radar.setLogger(&Serial, R::LOG_WARN); // the library's warnings, e.g. a damaged frame
    delay(1500); // the radar needs some time after power on
    Serial.printf("\nRd-03 radar menu, library %s\n", AI_THINKER_RD_03_VERSION);
    connectRadar();
}

void loop()
{
    char line[INPUT_SIZE];
    if (!found)
    {
        Serial.print("Press Enter to look for the radar again: ");
        readLine(line, sizeof(line));
        connectRadar();
        return;
    }
    int shown[N_MENU];
    const int n = printMenu(shown);
    Serial.printf("Command 1..%d: ", n);
    readLine(line, sizeof(line));
    if (line[0] == 0)
        return; // print the menu again
    long choice;
    if (!parseNumber(line, choice) || choice < 1 || choice > n)
    {
        Serial.println("  There is no such command.");
        return;
    }
    const MenuItem& item = menu[shown[choice - 1]];
    Serial.printf("\n--- %s: %s ---\n", item.group, item.text);
    item.run();
}
