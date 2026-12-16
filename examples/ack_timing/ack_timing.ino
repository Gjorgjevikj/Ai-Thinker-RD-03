/*
    ack_timing - measures how fast the Ai-Thinker Rd-03 answers the commands (ESP32-S3)

    Purpose: find low but reliable values for setInterCommandDelay() and setFrameTimeOut() for your module.

    The radar accepts commands only in command mode, where it sends no data. While it sends data, the only command
    it accepts is "open command mode". So there are two different situations, measured separately:

      A. COMMAND SESSION - the radar is already in command mode and several commands are sent one after another:
             enableConfigMode(); reqFirmwareVersion(); reqParameter(...); ... disableConfigMode();
         measured: the commands only, "open" and "close command mode" are sent outside of the measurement.

      B. NORMAL MODE, C. REPORT MODE, D. DEBUG MODE - the radar sends data and has to enter command mode:
             enableConfigMode();
         measured: only the ACK delay of "open command mode". It arrives while the radar is busy sending, so the ACK
         may take longer or the command may be missed. Debug mode is the hardest case: the radar sends 1288-byte
         RDMaps back to back, and the ACK comes after the map that is being sent.
         Before every "open command mode" the test waits for new data and then for a random part of the data interval.

    The steps of A:
      1. measure  a long pause between the commands: minimum / average / maximum ACK delay of every command
      2. sweep    ever shorter pauses (sweepDelays[]), stops at the first one at which commands fail
      3. verify   the suggested values with the normal library functions
    The steps of B, C and D:
      1. measure  minimum / average / maximum ACK delay of "open command mode", waiting up to ENABLE_TIMEOUT_MS,
                  and how many of the commands would be acknowledged in time with shorter timeouts (tolerances[])
      2. verify   the suggested timeout with enableConfigMode() / disableConfigMode()
    A summary that compares A to D is printed at the end. The whole test takes about 4 minutes.

    The ACK delay is the time from the last byte of the command sent to the complete ACK frame received.
    A command is never sent twice in a row, only a command that failed may be repeated.
    The pause (inter-command delay) is counted from the end of sending the previous command and the library
    always waits for the ACK first, so a pause shorter than the ACK delay has the same effect as no pause.

    In B, C and D every "open command mode" is sent only once and counted as
      acknowledged   the ACK arrived within ENABLE_TIMEOUT_MS
      ignored        no ACK and the radar went on sending data
      no ACK in time the radar stopped sending data (it did enter command mode), but the ACK was lost or too late
    enableConfigMode() of the library sends the command up to 3 times, so a few missed ones are harmless.

    Please note:
      - with WRITE_COMMANDS 1 the disappear delay is read and the SAME value is written back in every round of A.
        These are plain writes: the Rd-03 keeps them only until it is powered off, unless saveParameters() was
        called since it was powered on (then it saves every write, about 60 per run)
      - "set system mode" is measured with the Normal mode; the radar is left in Normal mode
      - starting the automatic threshold generation is not measured, as it changes the thresholds

    Send 'r' in the serial monitor to run the test again.

    Result on a real module (Rd-03 V1, firmware v2.0.2, ESP32-S3): rd03.out.txt in this folder.
    Most commands answer in about 6 ms and no pause between the commands is needed. Two take longer:
      - the automatic threshold progress query: 32 to 189 ms (it seems to do the generation work itself)
      - "open command mode" in Debug mode: up to 117 ms, the radar first finishes the RDMap that it is sending
    The library's default timeout of 300 ms is based on this.

    Wiring: Rd-03 TX -> RADAR_RX_PIN, Rd-03 RX -> RADAR_TX_PIN, 3.3V, GND.

    Memory: this sketch uses Debug mode (RDMaps), so it needs RD03_DEBUG_FRAMES=1, the default, and a large UART
    receive buffer (see "Memory use and Debug mode" in the README).

    For the Ai-Thinker Rd-03 only: the Rd-03D, Rd-03E and Rd-03 V2 speak other protocols and are not supported.
    Part of the Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
    Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
*/
#include <Ai-Thinker-RD-03.h>

// ESP32-S3-DevKitC-1, radar on Serial1 (any free pins can be used)
#define RADAR_RX_PIN 18 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 17 // ESP32 pin connected to the radar RX

#define WRITE_COMMANDS 1 // 1: also measure a command that writes a parameter (the value is not changed)

// number of rounds: in one round of the session every command is sent once
#define SESSION_MEASURE_ROUNDS 20
#define SESSION_SWEEP_ROUNDS 10
#define REPORTING_ROUNDS 60 // "open command mode" commands sent in each data mode (B, C, D)
#define VERIFY_ROUNDS 20

#define LONG_DELAY_MS 200UL      // pause between the commands while measuring (surely long enough)
#define LONG_TIMEOUT_MS 1000UL   // wait for an ACK in the session (surely long enough)
#define ENABLE_TIMEOUT_MS 400UL  // wait for the ACK of "open command mode" while sending data; also the longest timeout suggested
#define DATA_TIMEOUT_MS 2000UL   // give up waiting for data after this time
#define MAX_FAILURES 5           // give up a step after this many failures

typedef AiThinker_RD_03 RD03;

const unsigned long sweepDelays[] = { 50, 30, 20, 10, 5, 2, 1, 0 }; // pauses in ms, descending (A)
const unsigned long tolerances[] = { 10, 20, 50, 100, 150, 200, 300, ENABLE_TIMEOUT_MS }; // timeouts in ms, ascending (B, C, D)
const int N_TOLERANCES = sizeof(tolerances) / sizeof(tolerances[0]);

enum Situation { COMMAND_SESSION, NORMAL, REPORT, DEBUG, N_SITUATIONS };
const char* const situationNames[N_SITUATIONS] = { "A. command session", "B. Normal mode", "C. Report mode", "D. Debug mode" };
const RD03::SystemMode situationMode[N_SITUATIONS] = { RD03::NORMAL_MODE, RD03::NORMAL_MODE, RD03::REPORT_MODE, RD03::DEBUG_MODE };
const RD03::DataType situationData[N_SITUATIONS] = { RD03::NO_DATA, RD03::NORMAL_DATA, RD03::REPORT_DATA, RD03::DEBUG_DATA };
const unsigned long dataIntervalMs[N_SITUATIONS] = { 0, 105, 107, 211 }; // measured on firmware v2.0.2

struct Command
{
    const char* name;
    RD03::RadarCommand cmd;
    bool inSession;   // sent in the command session (A)
    uint8_t valueLen; // number of value bytes after the command word
    uint8_t value[6];
    bool use;         // false: not answered by this module / not to be sent
    // ACK delay statistics of the current step
    unsigned long acked, failed, minUs, maxUs;
    unsigned long long sumUs;
};

// The commands in the order in which they are sent. No command may follow itself, so the first and the last
// command of the session must differ.
Command commands[] = {
    { "open command mode",    RD03::ENABLE_CONFIG_MODE,    false, 2, { 0x01, 0x00 } }, // measured while sending data (B, C, D)
    { "read firmware",        RD03::READ_FIRMWARE_VERSION, true,  0, {} },
    { "read max gate",        RD03::READ_PARAMETER,        true,  2, { 0x01, 0x00 } },
    { "read serial number",   RD03::READ_SERIAL_NUMBER,    true,  0, {} },
    { "write disappear delay",RD03::SET_PARAMETER,         true,  6, { 0x04, 0x00 } }, // value: see prepareCommands()
    { "read trigger gate 3",  RD03::READ_PARAMETER,        true,  2, { 0x13, 0x00 } },
    { "auto threshold query", RD03::QUERY_AUTO_THRESHOLD,  true,  0, {} },
    { "set mode Normal",      RD03::SET_SYSTEM_PARAMETER,  true,  6, { 0x00, 0x00, 0x64, 0x00, 0x00, 0x00 } }
};
Command& openCommandMode = commands[0];

enum Result { ACKED, REJECTED, NO_ACK };

// average and maximum ACK delay of several commands
struct Delays
{
    unsigned long count, maxUs;
    unsigned long long sumUs;
};

struct SituationResult
{
    bool valid;              // false: could not be tested
    Delays delays;           // of the measure step: all the commands (A) / "open command mode" (B, C, D)
    unsigned long longestUs; // longest ACK delay in all the successful steps
    unsigned long sent, ignored, late; // "open command mode" commands (B, C, D)
    unsigned long lowestPause, pause;  // lowest reliable and suggested pause (only A)
    unsigned long timeout;   // suggested timeout
    int failedVerify;
};

RD03 radar;
uint32_t disappearDelay = 0; // the value written back

// ---------------------------------------------------------------- commands

void prepareCommands()
{
    for (Command& c : commands)
    {
        c.use = true;
        if (c.cmd == RD03::SET_PARAMETER)
        {
            c.use = WRITE_COMMANDS;
            for (int b = 0; b < 4; b++)
                c.value[2 + b] = disappearDelay >> (8 * b);
        }
    }
}

void clearStats()
{
    for (Command& c : commands)
    {
        c.acked = c.failed = c.maxUs = 0;
        c.minUs = 0xFFFFFFFFUL;
        c.sumUs = 0;
    }
}

// Sends one command and measures the time until its ACK has been received (data is skipped).
// The library functions check for the ACK once per millisecond; here it is polled continuously.
Result issue(Command& c, unsigned long timeout = LONG_TIMEOUT_MS)
{
    uint8_t frame[4 + 2 + 2 + sizeof(c.value) + 4] = { 0xFD, 0xFC, 0xFB, 0xFA };
    int n = 4;
    frame[n++] = 2 + c.valueLen; // length of command word + value
    frame[n++] = 0;
    frame[n++] = c.cmd & 0xFF;
    frame[n++] = c.cmd >> 8;
    for (int i = 0; i < c.valueLen; i++)
        frame[n++] = c.value[i];
    for (int i = 4; i > 0; i--) // 04 03 02 01
        frame[n++] = i;

    radar.read(); // process what has been received until now
    const unsigned long previousAck = radar.ackMillis();
    radar.sendRaw(frame, n); // waits for the inter-command delay and returns when the last byte has been sent
    const unsigned long sentAt = micros();
    while (micros() - sentAt < timeout * 1000UL)
    {
        if (radar.read() == 0)
        {
            yield();
            continue;
        }
        if (radar.ackMillis() == previousAck)
            continue; // no new ACK frame yet (data has its own buffers)
        const unsigned long us = micros() - sentAt;
        if (radar.lastAckReply() != (c.cmd | 0x0100) || radar.lastAckStatus() != 0) // the command word and the status
            return REJECTED;
        c.acked++;
        c.sumUs += us;
        if (us < c.minUs) c.minUs = us;
        if (us > c.maxUs) c.maxUs = us;
        return ACKED;
    }
    return NO_ACK;
}

// after a failure: let the radar recover and drop an ACK that comes too late
void settle()
{
    delay(300);
    radar.read();
}

// issues a command and counts a failure, returns the number of failures (0 / 1)
int issueAndCount(Command& c)
{
    if (issue(c) == ACKED)
        return 0;
    c.failed++;
    settle();
    return 1;
}

// ---------------------------------------------------------------- A: command session

// all the commands one after another, the radar is already in command mode
int sessionRound()
{
    int failures = 0;
    for (Command& c : commands)
        if (c.use && c.inSession)
            failures += issueAndCount(c);
    return failures;
}

// ---------------------------------------------------------------- B, C, D: data modes

// waits until new data of the given type arrives: the radar is really sending
bool waitForData(RD03::DataType type)
{
    radar.read();
    radar.newData(); // forget the data received until now
    const unsigned long start = millis();
    while (millis() - start < DATA_TIMEOUT_MS)
    {
        radar.read();
        if (radar.newData() && radar.dataType() == type)
            return true;
        yield();
    }
    return false;
}

// waits a random part of the data interval, reading the data meanwhile
void randomPause(Situation s)
{
    const unsigned long ms = random(dataIntervalMs[s]), start = millis();
    while (millis() - start < ms)
        radar.read();
}

// Sends "open command mode" REPORTING_ROUNDS times, each time while the radar is sending data.
// inTime[i] = how many of them were acknowledged within tolerances[i]
bool measureEnable(Situation s, SituationResult& res, unsigned long* inTime)
{
    for (int i = 0; i < N_TOLERANCES; i++)
        inTime[i] = 0;
    for (int r = 0; r < REPORTING_ROUNDS; r++)
    {
        if (!waitForData(situationData[s]))
            return false;
        randomPause(s);                // at any moment between two data items
        radar.setInterCommandDelay(0); // the previous command was sent long ago
        const unsigned long long sumBefore = openCommandMode.sumUs;
        const Result result = issue(openCommandMode, ENABLE_TIMEOUT_MS);
        radar.setInterCommandDelay(LONG_DELAY_MS);
        res.sent++;
        if (result == ACKED)
        {
            const unsigned long us = openCommandMode.sumUs - sumBefore;
            for (int i = 0; i < N_TOLERANCES; i++)
                if (us <= tolerances[i] * 1000UL)
                    inTime[i]++;
        }
        else
        {
            openCommandMode.failed++;
            settle();
            if (waitForData(situationData[s]))
            {
                res.ignored++; // still sending data
                continue;
            }
            res.late++; // in command mode
        }
        if (!radar.disableConfigMode() && !radar.disableConfigMode()) // back to sending data, not measured
            return false;
    }
    return true;
}

// ---------------------------------------------------------------- the steps

// library settings that surely work, used for everything that is not measured
void safeTiming()
{
    radar.setInterCommandDelay(LONG_DELAY_MS);
    radar.setFrameTimeOut(LONG_TIMEOUT_MS);
}

bool setDataMode(Situation s)
{
    safeTiming();
    return radar.setSystemMode(situationMode[s]) && waitForData(situationData[s]);
}

// runs a number of rounds of the session with the given pause between the commands, returns the number of failed commands
int runSession(unsigned long pause, int rounds)
{
    clearStats();
    safeTiming();
    int failures = 0;
    if (radar.enableConfigMode()) // not measured here
    {
        radar.setInterCommandDelay(pause);
        for (int r = 0; r < rounds && failures < MAX_FAILURES; r++)
            failures += sessionRound();
        safeTiming();
    }
    else
    {
        Serial.println("          entering command mode failed");
        failures = MAX_FAILURES;
    }
    if (!radar.disableConfigMode())
        radar.disableConfigMode();
    return failures;
}

// the command with the longest ACK delay in the current step
const Command& slowest()
{
    const Command* s = &commands[0];
    for (const Command& c : commands)
        if (c.maxUs > s->maxUs)
            s = &c;
    return *s;
}

void addDelays(Delays& d, const Command& c)
{
    d.count += c.acked;
    d.sumUs += c.sumUs;
    if (c.maxUs > d.maxUs)
        d.maxUs = c.maxUs;
}

float averageMs(unsigned long long sumUs, unsigned long count)
{
    return count ? sumUs / 1000.0f / count : 0.0f;
}

void printTable()
{
    Serial.println("command                 ACKs  failed   min ms   avg ms   max ms");
    for (const Command& c : commands)
    {
        if (c.acked + c.failed == 0)
            continue; // not sent in this situation
        Serial.printf("%-22s %5lu  %6lu", c.name, c.acked, c.failed);
        if (c.acked)
            Serial.printf(" %8.2f %8.2f %8.2f", c.minUs / 1000.0f, averageMs(c.sumUs, c.acked), c.maxUs / 1000.0f);
        Serial.println();
    }
}

// one line of the sweep: all the commands together
void printSweepLine(unsigned long pause, int failures, bool ok)
{
    Delays all = { 0, 0, 0 };
    for (const Command& c : commands)
        addDelays(all, c);
    Serial.printf("%8lu  %5lu  %6d %8.2f %8.2f  %-22s", pause, all.count, failures,
        averageMs(all.sumUs, all.count), all.maxUs / 1000.0f, all.count ? slowest().name : "-");
    Serial.println(ok ? "ok" : "NOT RELIABLE");
    for (const Command& c : commands)
        if (c.failed)
            Serial.printf("          failed: %s (%lu x)\n", c.name, c.failed);
}

// sends one command with the normal library function
bool libraryCall(const Command& c)
{
    uint32_t v;
    switch (c.cmd)
    {
    case RD03::READ_FIRMWARE_VERSION:
    {
        char text[16];
        return radar.reqFirmwareVersion(text, sizeof text);
    }
    case RD03::READ_SERIAL_NUMBER:
    {
        char text[16];
        return radar.reqSerialNumber(text, sizeof text);
    }
    case RD03::READ_PARAMETER:
        return radar.reqParameter(c.value[0] | (c.value[1] << 8), v);
    case RD03::SET_PARAMETER:
        return radar.setDisappearDelay(disappearDelay);
    case RD03::QUERY_AUTO_THRESHOLD:
    {
        uint16_t percent;
        return radar.reqAutoThresholdProgress(percent);
    }
    case RD03::SET_SYSTEM_PARAMETER:
        return radar.setSystemMode(RD03::NORMAL_MODE);
    default:
        return false; // a command without a library function here
    }
}

// The session with the normal library functions and the suggested settings, returns the number of failures
int verifySession(unsigned long pause, unsigned long timeout)
{
    int failures = 0;
    for (int r = 0; r < VERIFY_ROUNDS && failures < MAX_FAILURES; r++)
    {
        safeTiming(); // entering command mode is tested in B, C and D
        if (!radar.enableConfigMode())
        {
            Serial.println("          failed: enableConfigMode()");
            failures++;
            settle();
            continue;
        }
        radar.setInterCommandDelay(pause);
        radar.setFrameTimeOut(timeout);
        for (const Command& c : commands)
        {
            if (!c.use || !c.inSession || libraryCall(c))
                continue;
            Serial.printf("          failed: %s\n", c.name);
            failures++;
            settle();
        }
        if (!radar.disableConfigMode())
        {
            Serial.println("          failed: disableConfigMode()");
            failures++;
            settle();
        }
    }
    safeTiming();
    return failures;
}

// enableConfigMode() while sending data with the suggested timeout, returns the number of failures
int verifyEnable(Situation s, unsigned long timeout)
{
    int failures = 0;
    for (int r = 0; r < VERIFY_ROUNDS && failures < MAX_FAILURES; r++)
    {
        if (!waitForData(situationData[s]))
            return failures + 1;
        randomPause(s);
        radar.setInterCommandDelay(0);
        radar.setFrameTimeOut(timeout);
        if (!radar.enableConfigMode())
        {
            Serial.println("          failed: enableConfigMode()");
            failures++;
            settle();
        }
        safeTiming();
        if (!radar.disableConfigMode())
            radar.disableConfigMode();
    }
    return failures;
}

// twice the longest ACK delay + 5 ms, rounded up to 10 ms
unsigned long timeoutFor(unsigned long longestUs)
{
    return (2 * longestUs / 1000 + 5 + 9) / 10 * 10;
}

// A: measure, sweep and verify
SituationResult testSession()
{
    SituationResult res = SituationResult();
    Serial.printf("\n=== %s ===\n", situationNames[COMMAND_SESSION]);
    Serial.println("The radar is in command mode (no data), the commands follow one after another.");

    // 1. measure
    Serial.printf("\n1. ACK delay, %d rounds, %lu ms between the commands\n", SESSION_MEASURE_ROUNDS, LONG_DELAY_MS);
    int failures = runSession(LONG_DELAY_MS, SESSION_MEASURE_ROUNDS);
    printTable();
    if (failures)
    {
        Serial.printf("Not reliable even with %lu ms between the commands - check the wiring and the power supply.\n", LONG_DELAY_MS);
        return res;
    }
    for (const Command& c : commands)
        addDelays(res.delays, c);
    res.longestUs = res.delays.maxUs;

    // 2. sweep
    Serial.printf("\n2. Shorter and shorter pause between the commands, %d rounds each\n", SESSION_SWEEP_ROUNDS);
    Serial.println("pause ms   ACKs  failed   avg ms   max ms  slowest command");
    bool limitFound = false;
    unsigned long oneAbove = LONG_DELAY_MS;
    res.lowestPause = LONG_DELAY_MS;
    for (unsigned long d : sweepDelays)
    {
        failures = runSession(d, SESSION_SWEEP_ROUNDS);
        printSweepLine(d, failures, failures == 0);
        if (failures)
        {
            limitFound = true;
            break;
        }
        oneAbove = res.lowestPause;
        res.lowestPause = d;
        if (slowest().maxUs > res.longestUs)
            res.longestUs = slowest().maxUs;
    }
    res.pause = limitFound ? oneAbove : res.lowestPause; // one step above the lowest reliable one if a shorter one failed
    res.timeout = timeoutFor(res.longestUs);

    // 3. verify
    Serial.printf("\n3. Verifying pause %lu ms and timeout %lu ms with the library functions, %d rounds\n",
        res.pause, res.timeout, VERIFY_ROUNDS);
    res.failedVerify = verifySession(res.pause, res.timeout);
    Serial.println(res.failedVerify ? "FAILED - larger values are needed" : "passed");
    res.valid = true;
    return res;
}

// B, C, D: measure and verify "open command mode"
SituationResult testDataMode(Situation s)
{
    SituationResult res = SituationResult();
    Serial.printf("\n=== %s ===\n", situationNames[s]);
    Serial.println("The radar is sending data, only \"open command mode\" is measured.");
    if (!setDataMode(s))
    {
        Serial.println("The mode could not be set.");
        return res;
    }

    // 1. measure
    Serial.printf("\n1. ACK delay, %d times, waiting up to %lu ms\n", REPORTING_ROUNDS, ENABLE_TIMEOUT_MS);
    clearStats();
    unsigned long inTime[N_TOLERANCES];
    const bool completed = measureEnable(s, res, inTime);
    printTable();
    Serial.printf("sent %lu: acknowledged %lu, ignored %lu, no ACK in time %lu\n", res.sent, openCommandMode.acked, res.ignored, res.late);
    if (!completed)
    {
        Serial.println("Stopped - the radar does not return to sending data.");
        return res;
    }
    if (openCommandMode.acked == 0)
        return res;
    Serial.println("timeout ms  acknowledged in time");
    for (int i = 0; i < N_TOLERANCES; i++)
        Serial.printf("%10lu  %5lu of %lu\n", tolerances[i], inTime[i], res.sent);
    addDelays(res.delays, openCommandMode);
    res.longestUs = res.delays.maxUs;
    res.timeout = timeoutFor(res.longestUs);
    if (res.timeout > ENABLE_TIMEOUT_MS)
        res.timeout = ENABLE_TIMEOUT_MS;

    // 2. verify
    Serial.printf("\n2. Verifying timeout %lu ms with enableConfigMode(), %d times\n", res.timeout, VERIFY_ROUNDS);
    res.failedVerify = verifyEnable(s, res.timeout);
    Serial.println(res.failedVerify ? "FAILED - a longer timeout is needed" : "passed");
    res.valid = true;
    return res;
}

void printSummary(const SituationResult* results)
{
    Serial.println("\n=== Summary ===");
    Serial.println("                        measured            ACK delay ms         lowest    suggested ms");
    Serial.println("                        commands            avg      longest     pause ms  pause   timeout");
    unsigned long timeout = 0;
    bool complete = true;
    for (int s = 0; s < N_SITUATIONS; s++)
    {
        const SituationResult& r = results[s];
        Serial.printf("%-22s  ", situationNames[s]);
        if (!r.valid)
        {
            Serial.println("not reliable, no result");
            complete = false;
            continue;
        }
        Serial.printf("%-17s  %6.2f  %11.2f  ", s == COMMAND_SESSION ? "in session" : "open command mode",
            averageMs(r.delays.sumUs, r.delays.count), r.longestUs / 1000.0f);
        if (s == COMMAND_SESSION)
            Serial.printf("%11lu  %5lu", r.lowestPause, r.pause);
        else
            Serial.printf("%11s  %5s", "-", "-");
        Serial.printf("  %7lu%s\n", r.timeout, r.failedVerify ? "  VERIFY FAILED" : "");
        if (r.failedVerify)
            complete = false;
        if (r.timeout > timeout) timeout = r.timeout;
    }
    for (int s = NORMAL; s < N_SITUATIONS; s++)
        if (results[s].sent)
            Serial.printf("\"open command mode\" in %s: %lu of %lu ignored, %lu without ACK in time\n", situationNames[s],
                results[s].ignored, results[s].sent, results[s].late);

    Serial.println(complete ? "\nThe library uses one timeout for all the commands, so take the longest one:"
        : "\nNOT all the situations were reliable - use larger values than these:");
    if (results[COMMAND_SESSION].valid)
        Serial.printf("    radar.setInterCommandDelay(%lu);\n", results[COMMAND_SESSION].pause);
    Serial.printf("    radar.setFrameTimeOut(%lu);\n", timeout);
}

bool readParameters(RD03::RadarParameters& p)
{
    safeTiming();
    return radar.reqParameters(p);
}

void runTest()
{
    Serial.println("\nACK timing test");
    RD03::RadarParameters original;
    if (!readParameters(original))
    {
        Serial.println("The radar does not answer - check the wiring. Send 'r' to try again.");
        return;
    }
    disappearDelay = original.disappearDelay;
    prepareCommands();
    if (!radar.setSystemMode(RD03::NORMAL_MODE))
        Serial.println("Setting Normal mode failed");

    // leave out the commands that the module does not answer (tried twice)
    runSession(LONG_DELAY_MS, 2);
    for (Command& c : commands)
        if (c.use && c.inSession && c.acked == 0)
        {
            c.use = false;
            Serial.printf("\"%s\" is not supported by this module - left out\n", c.name);
        }

    SituationResult results[N_SITUATIONS];
    results[COMMAND_SESSION] = testSession();
    for (int s = NORMAL; s < N_SITUATIONS; s++)
        results[s] = testDataMode((Situation)s);
    printSummary(results);

    // back to Normal mode; the parameters must be the same as before the test
    safeTiming();
    if (!radar.setSystemMode(RD03::NORMAL_MODE))
        Serial.println("WARNING: the radar could not be switched back to Normal mode!");
    RD03::RadarParameters now;
    Serial.println(readParameters(now) && memcmp(&now, &original, sizeof(now)) == 0 ? "The radar parameters are unchanged."
        : "WARNING: the radar parameters could not be read or differ from those before the test!");
    Serial.println("Send 'r' to run the test again.");
}

void setup()
{
    Serial.begin(115200);
    Serial1.setRxBufferSize(4096); // before begin(): room for the RDMap stream of Debug mode
    Serial1.begin(115200, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN); // the radar UART: 115200 8N1
    radar.begin(Serial1);
    radar.setLogger(nullptr); // the failures are counted and reported here
    delay(1500);
    runTest();
}

void loop()
{
    radar.read();
    if (Serial.available() && Serial.read() == 'r')
        runTest();
}
