/*
    soak_test - on-target endurance test for the Ai-Thinker-RD-03 library (ESP32-S3)

    Runs SOAK_MINUTES in each of the modes in testModes[] (Normal, Report, Debug by default) and counts:
      items       complete data: Normal-mode readings ("Range" / "OFF" lines), Report frames, RDMaps
      bad         implausible data (distance over MAX_DISTANCE_CM, a Report frame without 16 gates,
                  an RDMap of zeros only): should stay 0, the library drops the corrupted frames
      gaps        intervals without data longer than GAP_FACTOR x the normal interval (lost data)
      bytes       Report and Debug mode: bytes returned by read() in loop() vs. bytes in the frames completed there
                  (the difference was discarded); Normal mode: the lines differ in length, only the bytes are shown
      inCmd       data completed while a command waited for its ACK: counted as items, but their bytes were read
                  inside the command, not by read(), so they are left out of the byte comparison
    Every CONFIG_CYCLE_MS it runs a command cycle: read all the parameters, write the disappear delay back with the
    same value, read again and compare. The time spent in command mode is excluded from the gap statistics.
    A report is printed every REPORT_MS, a summary after each mode and PASS / FAIL at the end.
    The radar is left in Normal mode.

    The write is a plain write: the Rd-03 keeps it only until it is powered off, unless saveParameters() was called
    since it was powered on (then it saves every write).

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

#define SOAK_MINUTES 10 // per mode
#define CONFIG_CYCLE_MS 60000UL
#define REPORT_MS 30000UL
#define GAP_FACTOR 3             // a gap: no data for this many normal intervals
#define MAX_DISTANCE_CM 1200     // 16 gates of 70 cm, with a margin
#define INTER_COMMAND_DELAY_MS 0 // pause between commands, not needed (measured with ack_timing)
#define ACK_TIMEOUT_MS 300       // see ack_timing: Debug mode needs the longest

typedef AiThinker_RD_03 RD03;

const RD03::SystemMode testModes[] = { RD03::NORMAL_MODE, RD03::REPORT_MODE, RD03::DEBUG_MODE };
const int N_MODES = sizeof(testModes) / sizeof(testModes[0]);

const uint16_t REPORT_FRAME_LEN = 45; // 4 header + 2 length + 35 data + 4 trailer
const uint16_t MAP_FRAME_LEN = 1288;  // 4 header + 1280 data + 4 trailer

RD03 radar;

struct Stats
{
    unsigned long items, bad, gaps, inCmd, maxGapMs;
    unsigned long long bytesRead, bytesInFrames;
    unsigned long cfgCycles, cfgFail, cfgMismatch;
} st, total;

int modeIndex = 0;
RD03::DataType expected;
unsigned long intervalMs; // normal interval between the data items in this mode
unsigned long modeStart, lastDataAt, lastCfg, lastReport;
bool finished = false;

const char* modeName(RD03::SystemMode m)
{
    return m == RD03::NORMAL_MODE ? "Normal" : m == RD03::REPORT_MODE ? "Report" : "Debug";
}

bool plausible()
{
    switch (radar.dataType())
    {
    case RD03::NORMAL_DATA:
        return radar.distance() <= MAX_DISTANCE_CM;
    case RD03::REPORT_DATA:
        return radar.distance() <= MAX_DISTANCE_CM && radar.reportGates() == RD03::GATES;
    case RD03::DEBUG_DATA:
    {
        const uint32_t* map = radar.dopplerTable();
        for (int i = 0; map && i < RD03::DOPPLER_BINS * RD03::GATES; i++)
            if (map[i])
                return true;
        return false;
    }
    default:
        return false;
    }
}

// counts the new data (after newData() returned true); its bytes only if read() returned them
void countItem(bool bytesFromRead)
{
    st.items++;
    if (radar.dataType() != expected || !plausible())
        st.bad++;
    if (!bytesFromRead)
        st.inCmd++;
    else if (expected == RD03::REPORT_DATA)
        st.bytesInFrames += REPORT_FRAME_LEN;
    else if (expected == RD03::DEBUG_DATA)
        st.bytesInFrames += MAP_FRAME_LEN;
}

void configCycle()
{
    st.cfgCycles++;
    RD03::RadarParameters a, b;
    const bool ok = radar.reqParameters(a) && radar.setDisappearDelay(a.disappearDelay) && radar.reqParameters(b);
    if (!ok)
        st.cfgFail++;
    else if (memcmp(&a, &b, sizeof(a)) != 0)
        st.cfgMismatch++;
    if (radar.newData()) // data came in while a command waited for its ACK
        countItem(false);
    lastDataAt = millis(); // the command time does not count as a gap
}

void report(const char* title, const Stats& s, unsigned long seconds, bool bytes)
{
    Serial.printf("%s t=%lus items=%lu bad=%lu gaps=%lu maxGap=%lums bytes=%llu", title, seconds, s.items, s.bad,
        s.gaps, s.maxGapMs, s.bytesRead);
    if (bytes)
        Serial.printf(" inFrames=%llu discarded=%lld", s.bytesInFrames, (long long)(s.bytesRead - s.bytesInFrames));
    Serial.printf(" inCmd=%lu cfg=%lu fail=%lu mismatch=%lu\n", s.inCmd, s.cfgCycles, s.cfgFail, s.cfgMismatch);
}

void startMode()
{
    const RD03::SystemMode m = testModes[modeIndex];
    expected = m == RD03::NORMAL_MODE ? RD03::NORMAL_DATA : m == RD03::REPORT_MODE ? RD03::REPORT_DATA : RD03::DEBUG_DATA;
    intervalMs = m == RD03::DEBUG_MODE ? 211 : 107; // measured on firmware v2.0.2
    st = Stats();
    if (!radar.setSystemMode(m))
        Serial.printf("# setting %s mode failed\n", modeName(m));
    radar.newData(); // forget the data before the switch
    Serial.printf("\n=== %s mode, %d minutes ===\n", modeName(m), SOAK_MINUTES);
    modeStart = lastDataAt = lastCfg = lastReport = millis();
}

void endMode()
{
    char title[32];
    snprintf(title, sizeof title, "[%s final]", modeName(testModes[modeIndex]));
    report(title, st, (millis() - modeStart) / 1000, expected != RD03::NORMAL_DATA);
    total.items += st.items; total.bad += st.bad; total.gaps += st.gaps;
    total.cfgCycles += st.cfgCycles; total.cfgFail += st.cfgFail; total.cfgMismatch += st.cfgMismatch;
}

void setup()
{
    Serial.begin(115200);
    Serial1.setRxBufferSize(4096); // before begin(): room for the RDMap stream of Debug mode
    Serial1.begin(115200, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN); // the radar UART: 115200 8N1
    radar.begin(Serial1);
    radar.setLogger(&Serial, RD03::LOG_WARN);
    radar.setFrameTimeOut(ACK_TIMEOUT_MS);
    radar.setInterCommandDelay(INTER_COMMAND_DELAY_MS);
    delay(1500);
    Serial.printf("Soak test: %d minutes in each of %d modes\n", SOAK_MINUTES, N_MODES);
    startMode();
}

void loop()
{
    if (finished)
        return;

    st.bytesRead += radar.read();
    const unsigned long now = millis();
    if (radar.newData())
    {
        countItem(true);
        const unsigned long gap = now - lastDataAt;
        if (gap > st.maxGapMs) st.maxGapMs = gap;
        if (gap > GAP_FACTOR * intervalMs) st.gaps++;
        lastDataAt = now;
    }

    if (now - lastCfg >= CONFIG_CYCLE_MS)
    {
        lastCfg = now;
        configCycle();
    }
    if (now - lastReport >= REPORT_MS)
    {
        lastReport = now;
        report("[soak]", st, (now - modeStart) / 1000, expected != RD03::NORMAL_DATA);
    }
    if (now - modeStart >= SOAK_MINUTES * 60000UL)
    {
        endMode();
        if (++modeIndex < N_MODES)
        {
            startMode();
            return;
        }
        finished = true;
        if (!radar.setSystemMode(RD03::NORMAL_MODE))
            Serial.println("# setting Normal mode failed");
        const bool pass = total.items > 0 && total.bad == 0 && total.cfgFail == 0 && total.cfgMismatch == 0;
        Serial.printf("\nAll modes: items=%lu bad=%lu gaps=%lu cfg=%lu fail=%lu mismatch=%lu\n", total.items, total.bad,
            total.gaps, total.cfgCycles, total.cfgFail, total.cfgMismatch);
        Serial.println(pass ? "SOAK TEST PASSED" : "SOAK TEST FAILED");
        if (total.gaps)
            Serial.println("Note: gaps mean lost data - check the UART RX buffer size and the loop() load.");
    }
}
