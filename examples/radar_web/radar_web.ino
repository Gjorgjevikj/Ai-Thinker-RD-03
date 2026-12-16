/*
    radar_web - web interface for reading and configuring the Rd-03, hosted on the ESP32 itself

    The ESP32 serves one page that
      - shows the live data: presence and distance, the energy of every distance gate (Report mode),
        the range-Doppler map (Debug mode) and a time graph,
      - configures the radar: system mode, thresholds (drag them in the picture), detection range, disappear delay,
        frame counts, automatic threshold generation, saving the parameters,
      - shows all the raw bytes as the radar sends them, in a window at the bottom (minimize it or turn it off).
    The page is complete in page.h, the browser loads nothing from the internet.

    Wi-Fi: with WIFI_SSID and WIFI_PASSWORD filled in, the ESP32 joins that network. If WIFI_SSID is empty,
    or the network cannot be joined, it starts its own access point AP_SSID.
    Open http://rd03.local or the address printed on the serial monitor (115200 baud),
    on its own access point http://192.168.4.1

    ATTENTION: with the settings as they are here the access point is open and the page has no login, so anyone nearby
    can change the settings of the radar. Fill in AP_PASSWORD and / or PAGE_USER and PAGE_PASSWORD to prevent it.

    Needs the libraries "ESP Async WebServer" and "Async TCP", both by ESP32Async (Library Manager).

    Changes are kept by the radar until it is powered off, unless they are saved (the "Saving" card of the page,
    see saveParameters() and setPersistent() of the library). Whether the radar keeps the system mode after power-off
    has not been tested; the sketch does not change the mode at the start, the page shows the mode of the data.

    Wiring (ESP32-S3-DevKitC-1): Rd-03 TX -> GPIO 18, Rd-03 RX -> GPIO 17, 3.3 V, GND.

    Memory: this sketch uses Debug mode (RDMaps), so it needs RD03_DEBUG_FRAMES=1, the default, and a large UART
    receive buffer (see "Memory use and Debug mode" in the README).

    For the Ai-Thinker Rd-03 only: the Rd-03D, Rd-03E and Rd-03 V2 speak other protocols and are not supported.
    Part of the Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
    Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
*/
#include <WiFi.h>
#include <ESPmDNS.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Ai-Thinker-RD-03.h>
#include <stdarg.h>
#include "radar_tap.h" // copies the raw bytes between the radar and the library
#include "page.h"      // the web page

// ---------------------------------------------------------------- settings

#define WIFI_SSID "" // the network to join, empty = start an own access point
#define WIFI_PASSWORD ""

#define AP_SSID "RD03-Radar" // the own access point
#define AP_PASSWORD ""       // empty = open network, otherwise at least 8 characters

#define PAGE_USER "" // login for the page, empty = no login
#define PAGE_PASSWORD ""

#define HOST_NAME "rd03" // http://rd03.local

#define RADAR_RX_PIN 18 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 17 // ESP32 pin connected to the radar RX
#define RADAR_BAUD 115200

// measured with ack_timing: no pause between the commands is needed, the slowest answers take 189 ms
#define INTER_COMMAND_DELAY_MS 0
#define ACK_TIMEOUT_MS 300

#define WIFI_TIMEOUT_MS 20000   // how long to try to join the network
#define MODE_TIMEOUT_MS 2500    // wait for the data of the new system mode
#define AUTO_QUERY_MS 50        // the automatic threshold advances only while its progress is queried
#define AUTO_MAX_MS 120000UL    // give up the automatic threshold after this time (it needs about 30 s)
#define RAW_INTERVAL_MS 50      // how often the raw bytes are sent to the page
#define HEALTH_INTERVAL_MS 1000 // how often the sign of life is sent, the page reconnects when it is missing
#define MAX_PAGES 4             // how many pages can be open at the same time

const uint32_t MAX_THRESHOLD = 65535; // the largest value offered (the automatic generation stops there too)

// ---------------------------------------------------------------- the radar

typedef AiThinker_RD_03 R; // shorter names for the enums of the library

// what is known about the connected module
struct RadarInfo
{
    bool found;                                                     // it answers
    bool hasFirmware, hasSerial, hasParameters, hasFrames, hasAuto; // what it supports
    char firmware[24], serial[24];
    R::RadarParameters parameters;
};

RadarTap tap(Serial1);
AiThinker_RD_03 radar;
RadarInfo info;

// the automatic threshold generation, run step by step from loop()
struct AutoThreshold
{
    bool running;
    unsigned long startedAt, queriedAt;
    uint16_t percent;
    int failures;
    uint32_t page;           // the page that started it gets the result
    bool canRestore;         // the thresholds from before the last run are kept
    uint32_t trigger[R::GATES], hold[R::GATES];
} autoRun;

bool joinedNetwork = false;          // false: the own access point is used
volatile uint32_t wifiDrops = 0;     // how many times the connection to the network was lost
volatile uint8_t wifiDropReason = 0; // wifi_err_reason_t of the last time

// ---------------------------------------------------------------- the open pages

// The web server runs in its own task, but the functions of the radar library block and may be used from one task only.
// So the web server only puts the commands into a queue, and loop() executes them.
struct Command
{
    uint32_t page; // number of the WebSocket client
    char text[260];
};
struct Page
{
    uint32_t id;     // number of the WebSocket client, 0 = free
    bool raw;        // wants the raw bytes
    uint32_t missed; // raw bytes that could not be sent to it
};

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
AsyncAuthenticationMiddleware login;
QueueHandle_t commands;
Page pages[MAX_PAGES]; // used only by loop()
char token[17];        // random, the page has to know it to connect to the WebSocket

// a JSON text for the pages
struct Text
{
    char buffer[1024];
    size_t length = 0;

    void add(const char* format, ...) __attribute__((format(printf, 2, 3)))
    {
        va_list args;
        va_start(args, format);
        const int n = vsnprintf(buffer + length, sizeof(buffer) - length, format, args);
        va_end(args);
        if (n > 0)
            length = min(length + static_cast<size_t>(n), sizeof(buffer) - 1);
    }
    template <class T> void addList(const char* name, const T* values, int n)
    {
        add("\"%s\":[", name);
        for (int i = 0; i < n; i++)
            add("%s%lu", i ? "," : "", static_cast<unsigned long>(values[i]));
        add("]");
    }
};

// page = 0: to all the pages
void sendText(const Text& text, uint32_t page)
{
    for (Page& p : pages)
        if (p.id && (page == 0 || p.id == page))
            ws.text(p.id, text.buffer, text.length);
}

// to all the pages whose connection is not too slow (live data, they may miss some)
void sendLive(const Text& text)
{
    for (Page& p : pages)
        if (p.id && ws.availableForWrite(p.id))
            ws.text(p.id, text.buffer, text.length);
}

// tells the pages what loop() is busy with, "" = ready again
void sendBusy(const char* what)
{
    Text t;
    t.add("{\"t\":\"busy\",\"text\":\"%s\"}", what);
    sendText(t, 0);
    if (*what)
        Serial.println(what);
}

// result of a command, the page shows it in the card that the command came from
void sendResult(uint32_t page, const char* card, bool ok, const char* message)
{
    Text t;
    t.add("{\"t\":\"result\",\"card\":\"%s\",\"ok\":%d,\"text\":\"%s\"}", card, ok, message);
    sendText(t, page);
}

// all the settings, page = 0: to all the pages
void sendState(uint32_t page)
{
    Text t;
    t.add("{\"t\":\"state\",\"found\":%d,\"protocol\":%u,\"buffer\":%u,\"persist\":%d,\"restore\":%d",
        info.found, radar.protocolVersion(), radar.commandBufferSize(), radar.persistent(), autoRun.canRestore);
    if (info.hasFirmware)
        t.add(",\"firmware\":\"%s\"", info.firmware);
    if (info.hasSerial)
        t.add(",\"serial\":\"%s\"", info.serial);
    if (info.hasAuto)
        t.add(",\"auto\":1");
    if (info.hasParameters)
    {
        const R::RadarParameters& p = info.parameters;
        t.add(",\"range\":[%lu,%lu,%lu],", static_cast<unsigned long>(p.minGate), static_cast<unsigned long>(p.maxGate),
            static_cast<unsigned long>(p.disappearDelay));
        t.addList("trigger", p.triggerThreshold, R::GATES);
        t.add(",");
        t.addList("hold", p.holdThreshold, R::GATES);
        if (info.hasFrames)
            t.add(",\"frames\":[%lu,%lu]", static_cast<unsigned long>(p.minFramesDetect),
                static_cast<unsigned long>(p.minFramesDisappear));
    }
    t.add("}");
    sendText(t, page);
}

// the data of the last frame or line, read with the getters of the library
void sendLiveData()
{
    Text t;
    t.add("{\"t\":\"data\",\"ms\":%lu,\"type\":%d", radar.dataMillis(), radar.dataType());
    if (radar.hasTargetData())
        t.add(",\"p\":%d,\"d\":%u", radar.presence(), radar.distance());
    if (radar.hasReportData())
    {
        uint16_t energy[R::GATES] = {};
        for (int g = 0; g < radar.reportGates() && g < R::GATES; g++)
            energy[g] = radar.energyAtGate(g);
        t.add(",");
        t.addList("e", energy, R::GATES);
    }
    t.add("}");
    sendLive(t);

    // the RDMap as a binary message: kind 3, 0, millis (4 bytes), then the 20 x 16 values of 4 bytes, little endian
    const uint32_t* map = radar.dopplerTable();
    if (radar.hasMapData() && map)
    {
        static uint8_t message[RadarTap::HEAD + R::DOPPLER_BINS * R::GATES * 4];
        const uint32_t ms = radar.dataMillis();
        message[0] = 3;
        message[1] = 0;
        memcpy(message + 2, &ms, 4);
        memcpy(message + RadarTap::HEAD, map, R::DOPPLER_BINS * R::GATES * 4);
        for (Page& p : pages)
            if (p.id && ws.availableForWrite(p.id))
                ws.binary(p.id, message, sizeof(message));
    }
}

// Sign of life, sent also when the radar is silent: running time and signal strength
void sendHealth()
{
    Text t;
    t.add("{\"t\":\"esp\",\"up\":%lu", millis() / 1000);
    if (joinedNetwork)
        t.add(",\"rssi\":%d", static_cast<int>(WiFi.RSSI()));
    t.add("}");
    sendLive(t);

    static uint32_t reported = 0;
    if (wifiDrops != reported)
    {
        reported = wifiDrops;
        Serial.printf("Wi-Fi connection lost (%lu times, last reason %u), joining again\n",
            static_cast<unsigned long>(reported), wifiDropReason);
    }
}

// the raw bytes collected since the last time, to the pages that show them
void sendRaw()
{
    static unsigned long sentAt = 0;
    if (tap.size() == 0 || millis() - sentAt < RAW_INTERVAL_MS)
        return;
    sentAt = millis();
    for (Page& p : pages)
    {
        if (!p.id || !p.raw)
            continue;
        if (!ws.availableForWrite(p.id)) // the connection is too slow: the page will show how much is missing
        {
            p.missed += tap.size();
            continue;
        }
        if (p.missed)
        {
            uint8_t lost[RadarTap::HEAD + 4];
            ws.binary(p.id, lost, RadarTap::makeLost(lost, p.missed));
            p.missed = 0;
        }
        ws.binary(p.id, tap.data(), tap.size());
    }
    tap.clear();
}

// ---------------------------------------------------------------- reading the radar

// a failed query is repeated once, so that one lost command does not hide a feature
bool supports(bool (*query)())
{
    return query() || query();
}

bool readFirmware()
{
    return radar.reqFirmwareVersion(info.firmware, sizeof(info.firmware));
}

bool readSerial()
{
    return radar.reqSerialNumber(info.serial, sizeof(info.serial));
}

bool readParameters()
{
    R::RadarParameters p;
    if (!radar.reqParameters(p))
        return false; // keeps the old ones
    info.parameters = p;
    return true;
}

bool readFrames()
{
    uint32_t v;
    return radar.reqParameter(R::MIN_FRAMES_DETECT, v);
}

bool readAutoProgress()
{
    uint16_t percent;
    return radar.reqAutoThresholdProgress(percent);
}

// finds the radar and reads everything from it (changes no settings)
bool findRadar()
{
    sendBusy("Looking for the radar...");
    Print* const log = radar.logger();
    const R::LogLevel level = radar.logLevelSet();
    radar.setLogger(nullptr); // no warnings about the missing answers, they are expected here
    const bool wasFound = info.found;
    const bool persist = radar.persistent();
    info = RadarInfo();
    info.found = radar.enableConfigMode(); // one session, so the radar stops sending only once
    if (info.found)
    {
        sendBusy("Reading the radar...");
        info.hasFirmware = supports(readFirmware);
        info.hasSerial = supports(readSerial);
        info.hasParameters = supports(readParameters);
        info.hasFrames = info.hasParameters && supports(readFrames);
        info.hasAuto = supports(readAutoProgress);
        radar.disableConfigMode();
        Serial.printf("The radar answers, firmware %s\n", info.hasFirmware ? info.firmware : "unknown");
    }
    else
    {
        Serial.println("The radar does not answer. Check the wiring (TX and RX crossed), the pins and the power supply.");
        if (wasFound)
            autoRun.canRestore = false; // perhaps another radar
    }
    radar.setPersistent(persist);
    radar.setLogger(log, level);
    return info.found;
}

// waits for data of the given type, the other data are sent to the pages meanwhile
bool waitForData(R::DataType type, unsigned long timeout)
{
    const unsigned long start = millis();
    while (millis() - start < timeout)
    {
        radar.read();
        if (radar.newData())
        {
            sendLiveData();
            if (radar.dataType() == type)
                return true;
        }
        sendRaw();
        delay(1);
    }
    return false;
}

// ---------------------------------------------------------------- the automatic threshold

void stopAuto()
{
    autoRun.running = false;
    sendBusy("");
}

// one step: queries the progress, every AUTO_QUERY_MS
void runAuto()
{
    if (!autoRun.running || millis() - autoRun.queriedAt < AUTO_QUERY_MS)
        return;
    uint16_t percent = 0;
    if (radar.reqAutoThresholdProgress(percent))
    {
        autoRun.percent = percent;
        autoRun.failures = 0;
    }
    else
        autoRun.failures++;
    autoRun.queriedAt = millis(); // after the answer, the query takes up to 190 ms

    Text t;
    t.add("{\"t\":\"auto\",\"percent\":%u,\"s\":%lu}", autoRun.percent, (millis() - autoRun.startedAt) / 1000);
    sendText(t, 0);

    if (autoRun.percent >= 100)
    {
        stopAuto();
        sendBusy("Reading the new thresholds...");
        const bool ok = readParameters();
        sendBusy("");
        sendResult(autoRun.page, "auto", ok, ok ? "Done, the new thresholds are shown in the gates" : "Done, but reading the new thresholds failed");
        sendState(0);
    }
    else if (autoRun.failures >= 10 || millis() - autoRun.startedAt > AUTO_MAX_MS)
    {
        stopAuto();
        sendResult(autoRun.page, "auto", false, autoRun.failures ? "The radar stopped answering, the thresholds are not changed"
            : "Not finished in time, the thresholds are not changed");
        sendState(0);
    }
}

// ---------------------------------------------------------------- commands from the page

bool inRange(long value, long lowest, long highest)
{
    return value >= lowest && value <= highest;
}

// writes the thresholds that differ from the stored ones, in one command mode session, then reads all back
bool writeThresholds(const uint32_t* trigger, const uint32_t* hold)
{
    bool ok = radar.enableConfigMode();
    for (int g = 0; ok && g < R::GATES; g++)
    {
        if (trigger[g] != info.parameters.triggerThreshold[g])
            ok = radar.setTriggerThreshold(g, trigger[g]);
        if (ok && hold[g] != info.parameters.holdThreshold[g])
            ok = radar.setHoldThreshold(g, hold[g]);
    }
    ok = readParameters() && ok; // the page shows what the radar has really stored
    radar.disableConfigMode();
    return ok;
}

// Executes "name number number ...". The cards of the page are named like the commands.
void execute(const Command& command)
{
    char name[12] = "";
    int nameLength = 0;
    if (sscanf(command.text, "%11s%n", name, &nameLength) != 1)
        return;
    const char* const rest = command.text + nameLength;

    const int MOST = 2 * R::GATES;
    long v[MOST]; // the numbers
    int n = 0;
    for (const char* p = rest; n < MOST; n++)
    {
        char* end;
        v[n] = strtol(p, &end, 10);
        if (end == p)
            break;
        p = end;
    }
    const uint32_t page = command.page;
    auto is = [&](const char* what, int numbers) { return strcmp(name, what) == 0 && n >= numbers; };
    auto result = [&](bool ok, const char* good) { sendResult(page, name, ok, ok ? good : "The radar did not accept the command"); };
    auto invalid = [&]() { sendResult(page, name, false, "Invalid value, nothing was changed"); };

    // --- the pages

    if (is("hello", 0)) // a new page
    {
        for (Page& p : pages)
            if (!p.id)
            {
                p = { page, false, 0 };
                sendState(page);
                if (autoRun.running)
                    sendBusy("Automatic threshold...");
                return;
            }
        ws.close(page, 1013, "too many pages"); // 1013 = try again later
        return;
    }
    if (is("bye", 0) || is("raw", 1))
    {
        for (Page& p : pages)
            if (p.id == page)
                p = { is("raw", 1) ? page : 0, n > 0 && v[0] != 0, 0 };
        return;
    }

    // --- the library (nothing is sent to the radar)

    if (is("persist", 1))
    {
        radar.setPersistent(v[0] != 0);
        sendResult(page, name, true, v[0] ? "On: every change is saved" : "Off: changes are kept until the radar is powered off");
        sendState(0);
        return;
    }

    // --- the radar

    if (is("stop", 0))
    {
        if (autoRun.running)
        {
            stopAuto();
            sendResult(autoRun.page, "auto", false, "Stopped, the thresholds are not changed");
        }
        return;
    }
    if (autoRun.running)
        return sendResult(page, name, false, "Wait until the automatic threshold is finished");

    if (is("find", 0))
    {
        const bool ok = findRadar();
        sendResult(page, name, ok, ok ? "The radar answers" : "The radar does not answer");
    }
    else if (!info.found)
        sendResult(page, name, false, "The radar has not been found");
    else if (is("mode", 1))
    {
        static const R::SystemMode modes[] = { R::NORMAL_MODE, R::REPORT_MODE, R::DEBUG_MODE };
        static const R::DataType types[] = { R::NORMAL_DATA, R::REPORT_DATA, R::DEBUG_DATA };
        if (!inRange(v[0], 0, 2))
            return invalid();
        sendBusy("Changing the mode...");
        bool ok = radar.setSystemMode(modes[v[0]]);
        if (ok && !waitForData(types[v[0]], MODE_TIMEOUT_MS))
            sendResult(page, name, false, "The radar accepted the command, but it does not send the data of this mode");
        else
            result(ok, "The radar sends the data of this mode");
    }
    else if (!info.hasParameters)
        sendResult(page, name, false, "This radar does not answer the parameter commands");
    else if (is("range", 3))
    {
        const R::RadarParameters& p = info.parameters;
        if (!inRange(v[0], 0, R::GATES - 1) || !inRange(v[1], v[0], R::GATES - 1) || !inRange(v[2], 0, 65535))
            return invalid();
        sendBusy("Saving...");
        bool ok = radar.enableConfigMode(); // one session for all the commands
        if (ok)
        {
            // the range must stay valid after each command: move the farthest gate first if the range moves away
            if (static_cast<uint32_t>(v[0]) > p.maxGate)
                ok = radar.setMaxGate(v[1]) && radar.setMinGate(v[0]);
            else
                ok = (v[0] == static_cast<long>(p.minGate) || radar.setMinGate(v[0]))
                    && (v[1] == static_cast<long>(p.maxGate) || radar.setMaxGate(v[1]));
            if (ok && v[2] != static_cast<long>(p.disappearDelay))
                ok = radar.setDisappearDelay(v[2]);
            ok = readParameters() && ok;
            radar.disableConfigMode();
        }
        result(ok, "Saved");
    }
    else if (is("frames", 2))
    {
        if (!info.hasFrames || !inRange(v[0], 1, 100) || !inRange(v[1], 1, 100))
            return invalid();
        sendBusy("Saving...");
        bool ok = radar.enableConfigMode();
        if (ok)
        {
            ok = radar.setMinFramesForDetection(v[0]) && radar.setMinFramesForDisappear(v[1]);
            ok = readParameters() && ok;
            radar.disableConfigMode();
        }
        result(ok, "Saved");
    }
    else if (is("thr", MOST))
    {
        uint32_t trigger[R::GATES], hold[R::GATES];
        for (int g = 0; g < R::GATES; g++)
        {
            if (!inRange(v[g], 1, MAX_THRESHOLD) || !inRange(v[R::GATES + g], 1, MAX_THRESHOLD))
                return invalid();
            trigger[g] = v[g];
            hold[g] = v[R::GATES + g];
        }
        sendBusy("Saving...");
        result(writeThresholds(trigger, hold), "Saved");
    }
    else if (is("save", 0))
    {
        sendBusy("Saving...");
        bool ok = radar.saveParameters();
        ok = readParameters() && ok; // gate 15 hold is 100 now
        result(ok, "Saved, the radar keeps the parameters after power-off");
    }
    else if (is("auto", 2))
    {
        if (!info.hasAuto || !inRange(v[0], 10, 200) || !inRange(v[1], 10, 200))
            return invalid();
        sendBusy("Starting the automatic threshold...");
        if (!readParameters() || !radar.startAutoThreshold(v[0], v[1]))
        {
            sendBusy("");
            return result(false, "");
        }
        memcpy(autoRun.trigger, info.parameters.triggerThreshold, sizeof(autoRun.trigger));
        memcpy(autoRun.hold, info.parameters.holdThreshold, sizeof(autoRun.hold));
        autoRun.canRestore = true;
        autoRun.running = true;
        autoRun.startedAt = millis();
        autoRun.queriedAt = millis() - AUTO_QUERY_MS;
        autoRun.percent = 0;
        autoRun.failures = 0;
        autoRun.page = page;
        sendBusy("Automatic threshold...");
        sendState(0);
        return; // runAuto() continues
    }
    else if (is("restore", 0))
    {
        if (!autoRun.canRestore)
            return invalid();
        sendBusy("Saving...");
        const bool ok = writeThresholds(autoRun.trigger, autoRun.hold);
        sendResult(page, "auto", ok, ok ? "The thresholds from before are back" : "The radar did not accept the command");
    }
    else
        return invalid();
    sendBusy("");
    sendState(0); // all the pages show the same settings
}

// ---------------------------------------------------------------- Wi-Fi and web server

// returns true if connected to the network, false if the own access point is used
bool startWiFi()
{
    if (strlen(WIFI_SSID) > 0)
    {
        WiFi.mode(WIFI_STA);
        WiFi.setHostname(HOST_NAME);
        WiFi.setSleep(false); // quicker answers
        WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN); // with several access points of the same name
        WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL); // join the strongest one, not the first one found
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        Serial.printf("Joining the network %s ", WIFI_SSID);
        const unsigned long start = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TIMEOUT_MS)
        {
            delay(500);
            Serial.print('.');
        }
        Serial.println();
        if (WiFi.status() == WL_CONNECTED)
        {
            Serial.printf("Joined, signal %d dBm (better than -70 is good)\n", static_cast<int>(WiFi.RSSI()));
            WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t details) {
                wifiDropReason = details.wifi_sta_disconnected.reason;
                wifiDrops = wifiDrops + 1;
            }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
            return true;
        }
        Serial.println("The network cannot be joined, starting an own access point");
        WiFi.disconnect(true);
    }
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(AP_SSID, strlen(AP_PASSWORD) > 0 ? AP_PASSWORD : nullptr))
        Serial.println("Starting the access point failed (AP_PASSWORD needs at least 8 characters)");
    return false;
}

// runs in the task of the web server, so it only fills the queue
void onWebSocket(AsyncWebSocket*, AsyncWebSocketClient* client, AwsEventType type, void* arg, uint8_t* data, size_t length)
{
    Command command = { client->id(), "" };
    if (type == WS_EVT_CONNECT)
    {
        client->setCloseClientOnQueueFull(false); // a slow page misses some data, but stays connected
        strcpy(command.text, "hello");
    }
    else if (type == WS_EVT_DISCONNECT)
        strcpy(command.text, "bye");
    else if (type == WS_EVT_DATA)
    {
        const AwsFrameInfo* frame = static_cast<AwsFrameInfo*>(arg);
        if (!frame->final || frame->index != 0 || frame->len != length || frame->opcode != WS_TEXT || length >= sizeof(command.text))
            return; // not from our page
        memcpy(command.text, data, length);
        command.text[length] = 0;
        if (strncmp(command.text, "hello", 5) == 0 || strncmp(command.text, "bye", 3) == 0)
            return; // only for the two events above
    }
    else
        return;
    xQueueSend(commands, &command, 0); // must not wait here; when the queue is full, loop() finds lost pages by itself
}

void startServer()
{
    snprintf(token, sizeof(token), "%08lx%08lx", static_cast<unsigned long>(esp_random()), static_cast<unsigned long>(esp_random()));
    if (strlen(PAGE_USER) > 0 && strlen(PAGE_PASSWORD) > 0)
    {
        login.setUsername(PAGE_USER);
        login.setPassword(PAGE_PASSWORD);
        login.setRealm("Rd-03 radar");
        login.setAuthType(AsyncAuthType::AUTH_DIGEST);
    }

    server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(200, "text/html; charset=utf-8", reinterpret_cast<const uint8_t*>(PAGE), sizeof(PAGE) - 1);
    }).addMiddleware(&login);

    // Other web sites open in the same browser could try to use the WebSocket too, but they cannot read this token.
    server.on("/token", HTTP_GET, [](AsyncWebServerRequest* request) {
        AsyncWebServerResponse* response = request->beginResponse(200, "text/plain", token);
        response->addHeader("Cache-Control", "no-store");
        request->send(response);
    }).addMiddleware(&login);

    server.onNotFound([](AsyncWebServerRequest* request) { request->send(404, "text/plain", "Not found"); });

    ws.handleHandshake([](AsyncWebServerRequest* request) {
        return request->hasParam("token") && request->getParam("token")->value() == token;
    });
    ws.onEvent(onWebSocket);
    server.addHandler(&ws);
    server.begin();
}

// ----------------------------------------------------------------

void setup()
{
    Serial.begin(115200);
    Serial.println("\nRd-03 radar web interface");
    Serial1.setRxBufferSize(4096); // Debug mode: an RDMap has 1288 bytes
    Serial1.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(tap); // instead of Serial1, to get a copy of the raw bytes
    radar.setInterCommandDelay(INTER_COMMAND_DELAY_MS);
    radar.setFrameTimeOut(ACK_TIMEOUT_MS);

    commands = xQueueCreate(16, sizeof(Command));
    joinedNetwork = startWiFi();
    startServer();
    if (MDNS.begin(HOST_NAME))
        MDNS.addService("http", "tcp", 80);
    if (!joinedNetwork)
        Serial.printf("Connect to the Wi-Fi network %s\n", AP_SSID);
    Serial.printf("Open http://%s.local or http://%s\n", HOST_NAME,
        (joinedNetwork ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str());

    if (millis() < 1500)
        delay(1500 - millis()); // the radar needs some time after power on
    findRadar();
}

void loop()
{
    radar.read(); // collects the bytes arrived on the UART
    if (radar.newData()) // new data: a line, a Report frame or an RDMap
        sendLiveData();
    runAuto();
    sendRaw();

    static unsigned long healthAt = 0;
    if (millis() - healthAt > HEALTH_INTERVAL_MS)
    {
        healthAt = millis();
        sendHealth();
    }

    Command command;
    if (xQueueReceive(commands, &command, 0))
        execute(command);

    static unsigned long cleanedAt = 0;
    if (millis() - cleanedAt > 1000)
    {
        cleanedAt = millis();
        ws.cleanupClients(MAX_PAGES + 1);
        for (Page& p : pages)
            if (p.id && !ws.hasClient(p.id))
                p = { 0, false, 0 };
    }
    delay(1); // time for the other tasks
}
