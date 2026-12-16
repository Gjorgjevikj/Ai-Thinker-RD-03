// Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
// Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
#include "Ai-Thinker-RD-03.h" // <Arduino.h> also provides memcmp / memmove / memcpy (<string.h>)
#include <math.h>

// definitions of the frame markers declared in the header (needed until C++17, memcmp takes their address)
constexpr uint8_t AiThinker_RD_03::ACK_HEAD[4];
constexpr uint8_t AiThinker_RD_03::ACK_FOOT[4];
constexpr uint8_t AiThinker_RD_03::REP_HEAD[4];
constexpr uint8_t AiThinker_RD_03::REP_FOOT[4];
constexpr uint8_t AiThinker_RD_03::MAP_HEAD[4];

// the header and the footer of the command frames, for the aggregate initialisation of the frame structs
#define RD03_CMD_HEAD { 0xFD, 0xFC, 0xFB, 0xFA }
#define RD03_CMD_FOOT { 0x04, 0x03, 0x02, 0x01 }

// the intra-frame data length of an ACK frame struct (header, length and trailer are 10 bytes)
#define ACK_DATA_LENGTH(AckFrame) static_cast<uint16_t>(sizeof(AckFrame) - 10)

AiThinker_RD_03::AiThinker_RD_03() : radarUART(nullptr), lastLineLen(0), ringHead(0), ringTail(0),
    dataFrameTS(0), ackFrameTS(0), frameTimeOut(300), interCommandDelay(0), lastCommandIssuedAt(0),
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266) || defined(ESP32) || defined(ESP8266)
    logOut(&RD03_DEBUG_STREAM), logLevel(LOG_WARN),
#else
    logOut(nullptr), logLevel(LOG_OFF), // off until setLogger(): on boards with one UART Serial may be wired to the radar
#endif
    protocolVer(0), bufferSize(0), textDistance(0), lastType(NO_DATA), textPresence(false),
    inConfigMode(false), newDataFlag(false), persistentWrites(false)
{
    memset(lastAck, 0, sizeof(lastAck));
    memset(lastReport, 0, sizeof(lastReport));
#if RD03_DEBUG_FRAMES
    memset(lastMap, 0, sizeof(lastMap));
#endif
    memset(lastLine, 0, sizeof(lastLine));
}

bool AiThinker_RD_03::begin(Stream& rStream)
{
    radarUART = &rStream;
    clearRing(); // bytes of another stream are not continued
    return true;
}

// ================================================================================================ receiving

// takes the available bytes from the UART into the circular buffer, in at most two blocks (up to the end of the buffer
// and from its beginning); asks readBytes() only for bytes that are already available, so it never waits
int AiThinker_RD_03::fillRing()
{
    const int avail = radarUART->available();
    if (avail <= 0)
        return 0;
    const unsigned room = RD03_RING_SIZE - ringCount();
    const unsigned n = static_cast<unsigned>(avail) < room ? static_cast<unsigned>(avail) : room;
    if (n == 0)
        return 0;
    const unsigned at = ringHead & (RD03_RING_SIZE - 1);
    const unsigned first = n < RD03_RING_SIZE - at ? n : RD03_RING_SIZE - at;
    size_t got = radarUART->readBytes(ring + at, first);
    if (got == first && n > first)
        got += radarUART->readBytes(ring, n - first);
    ringHead += static_cast<uint16_t>(got);
    return static_cast<int>(got);
}

void AiThinker_RD_03::ringCopy(uint8_t* to, unsigned len) const
{
    const unsigned at = ringTail & (RD03_RING_SIZE - 1);
    const unsigned part = len < RD03_RING_SIZE - at ? len : RD03_RING_SIZE - at;
    memcpy(to, ring + at, part);
    memcpy(to + part, ring, len - part); // the rest after the end of the circular buffer (if any)
}

// checks the possible binary frame at the tail (its first byte is 0xFD, 0xF4 or 0xAA) with the rules of the protocol:
//   ACK     FD FC FB FA, length 4..54 (the frame fits in lastAck), footer 04 03 02 01
//   Report  F4 F3 F2 F1, length 3 + 2 x gates (0x23 for 16 gates), footer F8 F7 F6 F5
//   RDMap   AA BF 10 14, 1288 bytes, trailer FD FC FB FA at offset 1284 (only there: the values may contain it)
// returns 1 valid (len = total length), 0 more bytes are needed, -1 not a frame, -2 a complete frame that is not valid
int8_t AiThinker_RD_03::checkFrame(uint16_t& len) const
{
    const unsigned n = ringCount();
    const uint8_t first = ringAt(0);
    const uint8_t* head = first == ACK_HEAD[0] ? ACK_HEAD : first == REP_HEAD[0] ? REP_HEAD : MAP_HEAD;
    for (unsigned i = 1; i < 4 && i < n; i++)
        if (ringAt(i) != head[i])
            return -1;
    uint16_t total;
    const uint8_t* foot;
    if (head == MAP_HEAD)
    {
        if (!RD03_DEBUG_FRAMES)
            return -1; // not received: its bytes are skipped
        total = sizeof(MapFrame);
        foot = ACK_HEAD;
    }
    else
    {
        if (n < 6)
            return 0;
        const uint16_t dl = ringAt(4) | (ringAt(5) << 8);
        if (head == ACK_HEAD ? (dl < 4 || dl + 10 > MAX_ACK)
                             : (dl < 3 || dl > 3 + 2 * GATES || (dl - 3) % 2 != 0))
            return -1;
        total = dl + 10;
        foot = head == ACK_HEAD ? ACK_FOOT : REP_FOOT;
    }
    if (n < total)
        return 0;
    for (unsigned i = 0; i < 4; i++)
        if (ringAt(total - 4 + i) != foot[i])
            return -2;
    len = total;
    return 1;
}

// checks a Normal-mode line at the tail (its first byte is 'O' or 'R'): "ON", "OFF" or "Range <1-5 digits>",
// ended by "\r\n" (or "\n"); the known start is checked first, so a stray 'O' / 'R' is rejected at once
// returns 1 valid (len, kind 'N' / 'F' / 'R', value = the distance), 0 more bytes are needed, -1 not such a line
int8_t AiThinker_RD_03::checkLine(uint16_t& len, char& kind, uint16_t& value) const
{
    static const char RANGE[] = "Range ";
    const unsigned n = ringCount();
    const bool range = ringAt(0) == 'R';
    for (unsigned i = 1; i < n && i < (range ? 6u : 2u); i++)
        if (range ? ringAt(i) != RANGE[i] : (ringAt(i) != 'N' && ringAt(i) != 'F'))
            return -1;
    unsigned eol = 0;
    while (eol < n && eol < static_cast<unsigned>(MAX_LINE) && ringAt(eol) != '\n')
        eol++;
    if (eol >= static_cast<unsigned>(MAX_LINE))
        return -1;
    if (eol == n)
        return 0; // the end of the line has not arrived yet
    unsigned end = eol; // the text is ringAt(0 .. end-1)
    if (end > 0 && ringAt(end - 1) == '\r')
        end--;
    if (!range)
    {
        if (end == 2 && ringAt(1) == 'N')
            kind = 'N';
        else if (end == 3 && ringAt(1) == 'F' && ringAt(2) == 'F')
            kind = 'F';
        else
            return -1;
        value = 0;
    }
    else
    {
        if (end < 7 || end > 11)
            return -1; // 1..5 digits
        uint32_t v = 0;
        for (unsigned i = 6; i < end; i++)
        {
            const uint8_t c = ringAt(i);
            if (c < '0' || c > '9')
                return -1;
            v = v * 10 + (c - '0');
        }
        if (v > 0xFFFF)
            return -1;
        kind = 'R';
        value = static_cast<uint16_t>(v);
    }
    len = static_cast<uint16_t>(eol + 1);
    return 1;
}

// the frame parser: skips the bytes that cannot start a frame or a line, drops only the first byte of a rejected
// frame (the frame being searched for may start inside it - a byte was lost or the frame was cut off), and copies a
// valid frame into its buffer; every rejection removes at least one byte, so it always ends
AiThinker_RD_03::FrameReady AiThinker_RD_03::nextFrame()
{
    while (ringCount())
    {
        const uint8_t first = ringAt(0);
        const bool binary = first == ACK_HEAD[0] || first == REP_HEAD[0] || first == MAP_HEAD[0];
        const bool text = first == 'O' || first == 'R';
        if (!binary && !text)
        {
            ringTail++; // not a frame start - skip
            continue;
        }
        uint16_t len = 0;
        char kind = 0;
        uint16_t value = 0;
        const int8_t check = binary ? checkFrame(len) : checkLine(len, kind, value);
        if (check == 0)
            return NO_FRAME_READY; // wait for more bytes
        if (check < 0)
        {
            if (check == -2)
                RD03_LOG_WARN("Invalid frame dropped\n");
            if (binary)
                RD03_LOG_DEBUG("Sync!\n");
            ringTail++; // drop only the first byte, search again from the next one
            continue;
        }
        const unsigned long now = millis();
        if (first == ACK_HEAD[0])
        {
            ringCopy(lastAck, len);
            ringTail += len;
            ackFrameTS = now;
            return ACK_FRAME_READY;
        }
        if (first == REP_HEAD[0])
        {
            ringCopy(lastReport, len);
            lastType = REPORT_DATA;
        }
#if RD03_DEBUG_FRAMES
        else if (first == MAP_HEAD[0])
        {
            ringCopy(lastMap, len);
            lastType = DEBUG_DATA;
        }
#endif
        else // a Normal-mode line
        {
            ringCopy(lastLine, len); // len <= MAX_LINE
            lastLineLen = static_cast<uint8_t>(len);
            if (kind == 'N')
            {
                textPresence = true; // the "Range" line follows - it completes the data
                ringTail += len;
                return LINE_READY;
            }
            textPresence = kind == 'R';
            textDistance = value;
            lastType = NORMAL_DATA;
        }
        ringTail += len;
        dataFrameTS = now;
        newDataFlag = true;
        return DATA_FRAME_READY;
    }
    return NO_FRAME_READY;
}

// processes all complete frames (first those already in the circular buffer, then the bytes available on the UART)
// returns the number of bytes taken from the UART
int AiThinker_RD_03::read()
{
    int rc = 0;
    for (;;)
    {
        while (nextFrame() != NO_FRAME_READY)
            ;
        const int n = fillRing(); // after nextFrame() an incomplete frame is shorter than the circular buffer
        if (n == 0)
            break;
        rc += n;
    }
    return rc;
}

// processes bytes (first those already in the circular buffer, then the UART) until one valid frame has been
// found - unlike read() it stops there, the following bytes stay in the circular buffer for later
AiThinker_RD_03::FrameReady AiThinker_RD_03::pollFrame()
{
    for (;;)
    {
        const FrameReady f = nextFrame();
        if (f != NO_FRAME_READY)
            return f;
        if (fillRing() == 0)
            return NO_FRAME_READY;
    }
}

bool AiThinker_RD_03::presence() const
{
    if (lastType == NORMAL_DATA)
        return textPresence;
    return lastType == REPORT_DATA && rep()->targetState != 0;
}

uint16_t AiThinker_RD_03::distance() const
{
    if (lastType == NORMAL_DATA)
        return textDistance;
    return lastType == REPORT_DATA ? rep()->distance : 0;
}

int AiThinker_RD_03::reportGates() const
{
    return lastType == REPORT_DATA ? (rep()->ifDataLength - 3) / 2 : 0;
}

uint16_t AiThinker_RD_03::energyAtGate(int gate) const
{
    return gate >= 0 && gate < reportGates() ? rep()->energy[gate] : 0;
}

uint32_t AiThinker_RD_03::doppler(int d, int gate) const
{
    const uint32_t* t = dopplerTable();
    return t && d >= 0 && d < DOPPLER_BINS && gate >= 0 && gate < GATES ? t[d * GATES + gate] : 0;
}

const uint32_t* AiThinker_RD_03::dopplerTable() const
{
#if RD03_DEBUG_FRAMES
    if (lastType == DEBUG_DATA)
        return &reinterpret_cast<const MapFrame*>(lastMap)->doppler[0][0];
#endif
    return nullptr;
}

// ================================================================================================ commands

// sends a complete frame: first waits until the inter-command delay since the previous command has passed,
// returns when all the bytes have been sent (flush)
void AiThinker_RD_03::sendRaw(const uint8_t* data, int size)
{
    RD03_DUMP_FRAME(data, size, ">>[", "]");
    if (interCommandDelay > 0)
    {
        const unsigned long sinceLast = millis() - lastCommandIssuedAt;
        if (sinceLast < interCommandDelay)
            delay(interCommandDelay - sinceLast);
    }
    radarUART->write(data, size);
    radarUART->flush();
    lastCommandIssuedAt = millis(); // the delay is measured from the end of sending the previous command
}

// waits for the ACK frame of the command (its reply word is the command word | 0x0100) - one deadline (frameTimeOut)
// for the whole wait; data frames and lines update the data, ACK frames of other commands are skipped
bool AiThinker_RD_03::waitForAck(RadarCommand cmd)
{
    const uint16_t reply = cmd | 0x0100;
    const unsigned long start = millis();
    while (millis() - start < frameTimeOut)
    {
        const FrameReady f = pollFrame();
        if (f == NO_FRAME_READY)
        {
            delay(1); // nothing to process - let the UART fill (also yields on ESP)
            continue;
        }
        if (f != ACK_FRAME_READY)
            continue; // data sent before the radar entered the command mode
        if (lastAckReply() == reply)
        {
            RD03_DUMP_FRAME(lastAck, ackDataLength() + 10, "<<[", "]");
            return true;
        }
        RD03_LOG_WARN("# ACK of another command skipped\n");
    }
    RD03_LOG_WARN("# TimeOut while waiting for ACK\n");
    return false;
}

// protocol 2.1.2: the radar may still be sending data, so the received bytes are dropped and the command is sent;
// without an ACK within the frame timeout it is sent again (attempts times); the ACK carries the protocol version
// and the command buffer size
bool AiThinker_RD_03::enableConfigMode(uint8_t attempts)
{
    const REQframeCommandWithValue frame = { RD03_CMD_HEAD, 0x0004, ENABLE_CONFIG_MODE, 0x0001, RD03_CMD_FOOT };
    for (uint8_t i = 0; i < attempts; i++)
    {
        while (radarUART->available()) // the data already received, and a late ACK of a previous attempt
            radarUART->read();
        clearRing(); // the partially received frame (if any), its remaining bytes were dropped
        sendRaw(reinterpret_cast<const uint8_t*>(&frame), sizeof(frame));
        if (waitForAck(ENABLE_CONFIG_MODE) && lastAckStatus() == 0)
        {
            const ACKframeEnableConfig* ack = reinterpret_cast<const ACKframeEnableConfig*>(lastAck);
            if (ack->start.ifDataLength >= 6)
                protocolVer = ack->protocolVer;
            if (ack->start.ifDataLength >= 8)
                bufferSize = ack->bufferSize;
            return inConfigMode = true;
        }
        RD03_LOG_WARN("# Enable config mode not acknowledged\n");
    }
    return inConfigMode = false;
}

bool AiThinker_RD_03::disableConfigMode()
{
    const REQframeCommand frame = { RD03_CMD_HEAD, 0x0002, DISABLE_CONFIG_MODE, RD03_CMD_FOOT };
    sendRaw(reinterpret_cast<const uint8_t*>(&frame), sizeof(frame));
    const bool ok = waitForAck(DISABLE_CONFIG_MODE) && lastAckStatus() == 0;
    inConfigMode = !ok;
    return ok;
}

// closes the command mode, unless the radar was in it before the command (then the sketch closes it)
void AiThinker_RD_03::leaveConfigMode(bool wasInConfigMode)
{
    if (!wasInConfigMode)
        disableConfigMode();
}

// the common path of all commands: opens the command mode if needed, sends the frame and waits for the ACK of this
// command; the ACK must have the status success and at least minLength bytes of intra-frame data (so that the answer
// is in it); the answer (outSize bytes from outOffset of the ACK frame) is copied to out only on success, and before
// the command mode is closed (that brings another ACK); closes the command mode if the radar was not in it before
bool AiThinker_RD_03::transact(const void* frame, size_t size, RadarCommand cmd, uint16_t minLength, void* out, size_t outSize, size_t outOffset)
{
    const bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return false; // the radar did not answer - do not send the command
    sendRaw(static_cast<const uint8_t*>(frame), static_cast<int>(size));
    const bool ok = waitForAck(cmd) && lastAckStatus() == 0 && ackDataLength() >= minLength;
    if (!ok)
        RD03_LOG_WARN("# Command failed\n");
    if (ok && out)
        memcpy(out, lastAck + outOffset, outSize);
    leaveConfigMode(wasInConfigMode);
    return ok;
}

// a command without a value: FD FC FB FA 02 00 <command word> 04 03 02 01
bool AiThinker_RD_03::query(RadarCommand cmd, uint16_t minLength, void* out, size_t outSize, size_t outOffset)
{
    const REQframeCommand frame = { RD03_CMD_HEAD, 0x0002, cmd, RD03_CMD_FOOT };
    return transact(&frame, sizeof(frame), cmd, minLength, out, outSize, outOffset);
}

bool AiThinker_RD_03::setSystemMode(SystemMode mode)
{
    const REQframeSetParameter frame = { RD03_CMD_HEAD, 0x0008, SET_SYSTEM_PARAMETER, 0x0000, mode, RD03_CMD_FOOT };
    return transact(&frame, sizeof(frame), SET_SYSTEM_PARAMETER);
}

bool AiThinker_RD_03::reqParameter(uint16_t word, uint32_t& value)
{
    const REQframeCommandWithValue frame = { RD03_CMD_HEAD, 0x0004, READ_PARAMETER, word, RD03_CMD_FOOT };
    return transact(&frame, sizeof(frame), READ_PARAMETER, ACK_DATA_LENGTH(ACKframeParameter),
        &value, sizeof(value), offsetof(ACKframeParameter, value));
}

bool AiThinker_RD_03::setParameter(uint16_t word, uint32_t value)
{
    return writeParameter(word, value, persistentWrites);
}

bool AiThinker_RD_03::saveParameters()
{
    const bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return false;
    uint32_t maxGate = 0;
    const bool ok = reqParameter(MAX_GATE, maxGate) && writeParameter(MAX_GATE, maxGate, true);
    leaveConfigMode(wasInConfigMode);
    return ok;
}

bool AiThinker_RD_03::writeParameter(uint16_t word, uint32_t value, bool save)
{
    if (save)
    {
        const REQframeSetParameterSaved frame = { RD03_CMD_HEAD, 0x000E, SET_PARAMETER, word, value, ABD, 0x64, RD03_CMD_FOOT };
        return transact(&frame, sizeof(frame), SET_PARAMETER);
    }
    const REQframeSetParameter frame = { RD03_CMD_HEAD, 0x0008, SET_PARAMETER, word, value, RD03_CMD_FOOT };
    return transact(&frame, sizeof(frame), SET_PARAMETER);
}

bool AiThinker_RD_03::reqParameters(RadarParameters& parameters)
{
    const bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return false;
    RadarParameters p;
    bool ok = reqParameter(MIN_GATE, p.minGate) && reqParameter(MAX_GATE, p.maxGate)
        && reqParameter(MIN_FRAMES_DETECT, p.minFramesDetect) && reqParameter(MIN_FRAMES_DISAPPEAR, p.minFramesDisappear)
        && reqParameter(DISAPPEAR_DELAY, p.disappearDelay);
    for (int g = 0; ok && g < GATES; g++)
        ok = reqParameter(TRIGGER_THRESHOLD + g, p.triggerThreshold[g]);
    for (int g = 0; ok && g < GATES; g++)
        ok = reqParameter(HOLD_THRESHOLD + g, p.holdThreshold[g]);
    leaveConfigMode(wasInConfigMode);
    if (ok)
        parameters = p;
    return ok;
}

bool AiThinker_RD_03::startAutoThreshold(uint16_t triggerFactor10, uint16_t holdFactor10)
{
    if (triggerFactor10 < 10 || triggerFactor10 > 200 || holdFactor10 < 10 || holdFactor10 > 200)
        return false;
    const REQframeAutoThreshold frame = { RD03_CMD_HEAD, 0x0006, START_AUTO_THRESHOLD, triggerFactor10, holdFactor10, RD03_CMD_FOOT };
    return transact(&frame, sizeof(frame), START_AUTO_THRESHOLD);
}

bool AiThinker_RD_03::reqAutoThresholdProgress(uint16_t& percent)
{
    return query(QUERY_AUTO_THRESHOLD, ACK_DATA_LENGTH(ACKframeAutoThreshold),
        &percent, sizeof(percent), offsetof(ACKframeAutoThreshold, percent));
}

// the answer is a 2-byte text length and the text; the length is checked against the ACK length (audit R-11)
bool AiThinker_RD_03::reqText(RadarCommand cmd, char* out, size_t size)
{
    if (!out || size == 0)
        return false;
    out[0] = '\0';
    // intra-frame data before the text: reply word, status and text length (ACKframeText has no trailer)
    const uint16_t before = static_cast<uint16_t>(sizeof(ACKframeText) - 6);
    uint8_t ack[MAX_ACK];
    if (!query(cmd, before, ack, sizeof(ack), 0))
        return false;
    const ACKframeText* f = reinterpret_cast<const ACKframeText*>(ack);
    const uint16_t textLen = f->textLength;
    if (textLen + before > f->start.ifDataLength)
    {
        RD03_LOG_WARN("# Text longer than its ACK\n");
        return false;
    }
    const size_t n = textLen < size - 1 ? textLen : size - 1;
    memcpy(out, ack + sizeof(ACKframeText), n);
    out[n] = '\0';
    return true;
}

bool AiThinker_RD_03::reqFirmwareVersion(char* out, size_t size)
{
    return reqText(READ_FIRMWARE_VERSION, out, size);
}

bool AiThinker_RD_03::reqSerialNumber(char* out, size_t size)
{
    return reqText(READ_SERIAL_NUMBER, out, size);
}

uint32_t AiThinker_RD_03::dBToLinear(float dB)
{
    if (dB <= 0.0f)
        return 1;
    const double v = pow(10.0, dB / 10.0) + 0.5;
    return v >= 4294967295.0 ? 0xFFFFFFFFUL : static_cast<uint32_t>(v);
}

float AiThinker_RD_03::linearTodB(uint32_t value)
{
    return value <= 1 ? 0.0f : static_cast<float>(10.0 * log10(static_cast<double>(value)));
}

// ================================================================================================ dumps

void AiThinker_RD_03::dumpBytes(const uint8_t* buff, int len, const char* pre, const char* post, Print& out)
{
    out.print(pre);
    static const char hexDigits[] = "0123456789abcdef";
    for (int i = 0; i < len; i++) // no printf, so it compiles on all platforms
    {
        out.print(hexDigits[buff[i] >> 4]);
        out.print(hexDigits[buff[i] & 0x0f]);
    }
    out.println(post);
}

void AiThinker_RD_03::dumpFrame(Print& out) const
{
    switch (lastType)
    {
    case NORMAL_DATA: dumpBytes(lastLine, lastLineLen, "[", "]", out); break;
    case REPORT_DATA: dumpBytes(lastReport, rep()->ifDataLength + 10, "[", "]", out); break;
#if RD03_DEBUG_FRAMES
    case DEBUG_DATA: dumpBytes(lastMap, 32, "[", "...]", out); break;
#endif
    default: dumpBytes(lastReport, 0, "[", "]", out); break;
    }
}

void AiThinker_RD_03::dumpAckFrame(Print& out) const
{
    const bool any = memcmp(lastAck, ACK_HEAD, sizeof(ACK_HEAD)) == 0; // the empty buffer has no header
    dumpBytes(lastAck, any ? ackDataLength() + 10 : 0, "[", "]", out);
}
