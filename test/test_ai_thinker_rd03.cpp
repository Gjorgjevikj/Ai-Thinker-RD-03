// Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
// Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
// Host unit tests for the Ai-Thinker-RD-03 library.
// Build and run:  make        (or see the Makefile for the plain g++ command)
//
// Frames marked "protocol" are copied from the Rd-03 serial communication protocol V1.0.1,
// frames marked "module" were captured from a real Rd-03 (firmware v2.0.2) on 15.12.2026.
#include "testing.h"
#include <Ai-Thinker-RD-03.h>
#include <cmath>
#include <map>
#include <new>

typedef AiThinker_RD_03 R;

// constructs T in zeroed memory, so members the constructor does not initialise are 0
template <class T> class Fresh
{
    alignas(T) unsigned char mem[sizeof(T)];
public:
    T* p;
    Fresh() { memset(mem, 0, sizeof(mem)); p = new (mem) T(); }
    ~Fresh() { p->~T(); }
    T* operator->() { return p; }
};

static Bytes text(const char* s) { return Bytes(s, s + strlen(s)); }

// hex string to bytes, spaces are ignored
static Bytes fromHex(const char* h)
{
    Bytes b;
    std::string digits;
    for (; *h; h++)
        if (*h != ' ')
            digits += *h;
    for (size_t i = 0; i + 1 < digits.size(); i += 2)
        b.push_back(static_cast<uint8_t>(std::stoul(digits.substr(i, 2), nullptr, 16)));
    return b;
}

// ---------------------------------------------------------------- frames

// module: a Report frame (someone at 10 cm)
const Bytes REPORT_MODULE = fromHex("f4f3f2f1230001" "0a00" "5d5f692b240448012800190019000d0012000a0011000a001d0011001400" "1100" "f8f7f6f5");

// Report frame with chosen values; energy of gate g = base + g
static Bytes reportFrame(uint8_t state, uint16_t dist, uint16_t base = 100, int gates = 16)
{
    Bytes f = { 0xF4, 0xF3, 0xF2, 0xF1 };
    appendLE(f, 3 + 2 * gates, 2);
    f.push_back(state);
    appendLE(f, dist, 2);
    for (int g = 0; g < gates; g++)
        appendLE(f, base + g, 2);
    f.insert(f.end(), { 0xF8, 0xF7, 0xF6, 0xF5 });
    return f;
}

// RDMap frame, value of row d, gate g = fn(d, g)
static Bytes mapFrame(std::function<uint32_t(int, int)> fn)
{
    Bytes f = { 0xAA, 0xBF, 0x10, 0x14 };
    for (int d = 0; d < 20; d++)
        for (int g = 0; g < 16; g++)
            appendLE(f, fn(d, g), 4);
    f.insert(f.end(), { 0xFD, 0xFC, 0xFB, 0xFA });
    return f;
}
static Bytes mapFrame(uint32_t base = 0) { return mapFrame([base](int d, int g) { return base + d * 100u + g; }); }

// ---------------------------------------------------------------- simulated Rd-03

struct Rd03Sim
{
    std::map<uint16_t, uint32_t> params; // parameter word -> value
    std::map<uint16_t, uint32_t> saved; // what survives a power cycle
    bool saving = false; // as tested on the module: a write with the "ABD" pair saves everything, and every later write until power-off
    uint32_t mode = 0x64; // system mode
    bool configMode = false;
    bool streaming = false; // sends data in its mode while not in command mode
    unsigned long lastStreamMs = 0;
    uint16_t percent = 100; // automatic threshold progress
    uint16_t autoTrigger = 0, autoHold = 0;
    std::string firmware = "v2.0.2", serial = "FFFFFFFF";
    int textLengthExtra = 0; // added to the text length field (a too long length)
    bool mute = false;
    uint16_t failCommand = 0xffff; // answer this command with status 1
    uint16_t shortAckOf = 0xffff; // answer this command with status success but without its data
    uint16_t silentCommand = 0x0013; // never answered (like 0x0013 on the module)
    int ignoreEnable = 0; // number of open-command-mode commands to miss
    unsigned long ackDelayMs = 0; // the ACKs arrive this much later
    Bytes beforeNextAck; // queued before the next ACK
    Bytes afterNextAck; // queued right after the next ACK
    struct Timed { unsigned long at; Bytes bytes; };
    std::vector<Timed> later;

    Rd03Sim()
    {
        // the values read from the module on 15.12.2026 (the gates not read there are made up)
        params[0x0000] = 0; params[0x0001] = 12; params[0x0002] = 1; params[0x0003] = 10; params[0x0004] = 60;
        for (int g = 0; g < 16; g++)
        {
            params[0x0010 + g] = 60000 / (g + 1);
            params[0x0020 + g] = 40000 / (g + 1);
        }
        params[0x0013] = 2000; params[0x001F] = 200; params[0x0023] = 300; params[0x002F] = 100;
        saved = params;
    }

    void powerCycle() { params = saved; saving = false; configMode = false; }

    void attach(FakeSerial& port)
    {
        port.device = [this](FakeSerial& p, const Bytes& f) { handle(p, f); };
        port.idle = [this](FakeSerial& p) { tick(p); };
    }

    Bytes dataInMode() const
    {
        if (mode == 0x04) return reportFrame(1, 10);
        if (mode == 0x00) return mapFrame(7);
        return text("ON\r\nRange 10\r\n");
    }

    void tick(FakeSerial& port)
    {
        const unsigned long now = millis();
        for (size_t i = 0; i < later.size();)
            if (now >= later[i].at)
            {
                port.feed(later[i].bytes);
                later.erase(later.begin() + i);
            }
            else
                i++;
        if (streaming && !configMode && now - lastStreamMs >= 100)
        {
            lastStreamMs = now;
            port.feed(dataInMode());
        }
    }

    void handle(FakeSerial& port, const Bytes& f)
    {
        if (mute || f.size() < 12)
            return;
        const uint16_t cmd = FakeSerial::commandOf(f);
        const uint16_t len = static_cast<uint16_t>(readLE(f, 4, 2));
        if (cmd == silentCommand)
            return;
        if (cmd == 0x00FF && ignoreEnable > 0)
        {
            ignoreEnable--;
            return;
        }
        Bytes extra;
        uint16_t status = 0;
        switch (cmd)
        {
        case 0x00FF: configMode = true; appendLE(extra, 0x0002, 2); appendLE(extra, 0x0020, 2); break;
        case 0x00FE: configMode = false; break;
        case 0x0007:
            for (unsigned at = 8; at + 6 <= 6u + len; at += 6)
            {
                const uint16_t word = static_cast<uint16_t>(readLE(f, at, 2));
                params[word] = readLE(f, at + 2, 4);
                if (at > 8 && word == 0x002F)
                    saving = true; // the appended "ABD" pair
            }
            if (saving)
                saved = params;
            break;
        case 0x0008:
        {
            const uint16_t word = static_cast<uint16_t>(readLE(f, 8, 2));
            if (params.count(word))
                appendLE(extra, params[word], 4);
            else
                status = 1;
            break;
        }
        case 0x0009:
            autoTrigger = static_cast<uint16_t>(readLE(f, 8, 2));
            autoHold = static_cast<uint16_t>(readLE(f, 10, 2));
            percent = 0;
            break;
        case 0x000A:
            appendLE(extra, percent, 2);
            if (percent < 100)
                percent = static_cast<uint16_t>(percent + 40 > 100 ? 100 : percent + 40);
            break;
        case 0x0000:
        case 0x0011:
        {
            const std::string& s = cmd == 0 ? firmware : serial;
            appendLE(extra, static_cast<uint32_t>(s.size() + textLengthExtra), 2);
            extra.insert(extra.end(), s.begin(), s.end());
            break;
        }
        case 0x0012: mode = readLE(f, 10, 4); break;
        default: return; // unknown command: no answer
        }
        if (cmd == failCommand)
            status = 1;
        if (cmd == shortAckOf)
            extra.clear();
        port.feed(beforeNextAck);
        beforeNextAck.clear();
        Bytes ack = ackFrame(cmd, extra, status);
        if (cmd == 0x00FE && streaming)
        {
            const Bytes d = dataInMode(); // it sends in its mode at once
            ack.insert(ack.end(), d.begin(), d.end());
        }
        ack.insert(ack.end(), afterNextAck.begin(), afterNextAck.end());
        afterNextAck.clear();
        if (ackDelayMs)
            later.push_back({ millis() + ackDelayMs, ack });
        else
            port.feed(ack);
    }
};

struct Rig
{
    FakeSerial port;
    Rd03Sim sim;
    Fresh<R> radar;
    explicit Rig(bool withSim = true)
    {
        if (withSim)
            sim.attach(port);
        radar->begin(port);
    }
    // bytes arriving 100 ms after the previous ones, read in one read() call
    void deliver(const Bytes& b)
    {
        fake::advanceMicros(100000);
        port.feed(b);
        radar->read();
    }
    // the bytes the library sent for one command issued while already in command mode
    Bytes commandBytes(std::function<void(R&)> issue)
    {
        radar->enableConfigMode();
        port.sent.clear();
        issue(*radar.p);
        return port.sent.empty() ? Bytes() : port.sent[0];
    }
    int countSent(uint16_t cmd) const
    {
        int n = 0;
        for (const Bytes& f : port.sent)
            if (FakeSerial::commandOf(f) == cmd)
                n++;
        return n;
    }
};

// ================================================================ parser: Normal mode lines

TEST(normal_mode_lines_from_module)
{
    Rig r(false);
    r.deliver(text("ON\r\n"));
    CHECK(!r.radar->newData()); // the "ON" line alone completes nothing
    r.deliver(text("Range 10\r\n"));
    CHECK(r.radar->newData());
    CHECK_EQ(r.radar->dataType(), R::NORMAL_DATA);
    CHECK(r.radar->presence());
    CHECK_EQ(r.radar->distance(), 10);
    CHECK(r.radar->hasTargetData());
    r.deliver(text("OFF\r\n"));
    CHECK(r.radar->newData());
    CHECK(!r.radar->presence());
    CHECK_EQ(r.radar->distance(), 0);
}

TEST(normal_mode_lines_with_lf_only_and_large_distances)
{
    Rig r(false);
    r.deliver(text("ON\nRange 65535\n"));
    CHECK_EQ(r.radar->distance(), 65535);
    r.deliver(text("Range 0\r\n"));
    CHECK_EQ(r.radar->distance(), 0);
    CHECK(r.radar->presence());
}

TEST(invalid_lines_are_rejected)
{
    const char* bad[] = { "Range 65536\r\n", "Range \r\n", "Range 123456\r\n", "Range 1a\r\n", "Ranger 5\r\n",
        "ONX\r\n", "OF\r\n", "OFFF\r\n", "Range 10 \r\n", "RANGE 10\r\n", "O\r\n" };
    for (const char* s : bad)
    {
        Rig r(false);
        r.deliver(text(s));
        if (r.radar->dataType() != R::NO_DATA)
            printf("    accepted: %s", s);
        CHECK_EQ(r.radar->dataType(), R::NO_DATA);
    }
}

TEST(line_split_one_byte_per_read)
{
    Rig r(false);
    const Bytes in = text("ON\r\nRange 345\r\nOFF\r\nON\r\nRange 70\r\n");
    int n = 0;
    for (uint8_t b : in)
    {
        r.port.feed(Bytes{ b });
        r.radar->read();
        if (r.radar->newData())
            n++;
    }
    CHECK_EQ(n, 3);
    CHECK_EQ(r.radar->distance(), 70);
}

TEST(long_text_without_line_end_is_skipped)
{
    Rig r(false);
    r.deliver(concat({ text("Range 1234567890123456789"), text("ON\r\nRange 5\r\n") }));
    CHECK_EQ(r.radar->distance(), 5);
}

// ================================================================ parser: Report frames

TEST(report_frame_from_module)
{
    Rig r(false);
    r.deliver(REPORT_MODULE);
    CHECK(r.radar->newData());
    CHECK_EQ(r.radar->dataType(), R::REPORT_DATA);
    CHECK(r.radar->hasReportData());
    CHECK(r.radar->presence());
    CHECK_EQ(r.radar->distance(), 10);
    CHECK_EQ(r.radar->reportGates(), 16);
    CHECK_EQ(r.radar->energyAtGate(0), 0x5f5d);
    CHECK_EQ(r.radar->energyAtGate(1), 0x2b69);
    CHECK_EQ(r.radar->energyAtGate(15), 0x0011);
}

TEST(report_length_field_is_used_and_checked) // audit R-7
{
    Rig r(false);
    r.deliver(reportFrame(1, 140, 100, 8)); // a shorter frame with 8 gates is valid
    CHECK_EQ(r.radar->reportGates(), 8);
    CHECK_EQ(r.radar->energyAtGate(7), 107);
    CHECK_EQ(r.radar->energyAtGate(8), 0);
    Bytes odd = reportFrame(1, 5);
    odd[4] = 0x24; // 36: not 3 + 2 x gates
    Bytes longer = reportFrame(1, 6);
    longer[4] = 0x27; // 18 gates
    r.deliver(concat({ odd, longer }));
    CHECK_EQ(r.radar->distance(), 140);
}

TEST(report_bad_footer_then_valid)
{
    Rig r(false);
    Bytes bad = reportFrame(1, 1);
    bad[bad.size() - 1] = 0;
    r.deliver(concat({ bad, reportFrame(0, 2) }));
    CHECK_EQ(r.radar->distance(), 2);
    CHECK(!r.radar->presence());
}

TEST(report_split_one_byte_per_read)
{
    Rig r(false);
    for (uint8_t b : REPORT_MODULE)
    {
        CHECK(!r.radar->newData());
        r.port.feed(Bytes{ b });
        r.radar->read();
    }
    CHECK(r.radar->newData());
    CHECK_EQ(r.radar->energyAtGate(0), 0x5f5d);
}

// ================================================================ parser: RDMap frames

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(rdmap_frame_is_parsed)
{
    Rig r(false);
    r.deliver(mapFrame());
    CHECK(r.radar->newData());
    CHECK_EQ(r.radar->dataType(), R::DEBUG_DATA);
    CHECK(r.radar->hasMapData());
    CHECK_EQ(r.radar->doppler(0, 0), 0);
    CHECK_EQ(r.radar->doppler(3, 5), 305);
    CHECK_EQ(r.radar->doppler(19, 15), 1915);
    CHECK(r.radar->dopplerTable() != nullptr);
    CHECK_EQ(r.radar->dopplerTable()[3 * R::GATES + 5], 305);
}
#endif

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(rdmap_values_may_contain_frame_markers) // audit R-8: the trailer is checked only at offset 1284
{
    Rig r(false);
    const uint32_t tricky[] = { 0xFAFBFCFD, 0xF1F2F3F4, 0x1410BFAA, 0x0A0D4E4F, 0x01020304 };
    r.deliver(mapFrame([&](int d, int g) { return tricky[(d * 16 + g) % 5]; }));
    CHECK(r.radar->newData());
    CHECK_EQ(r.radar->doppler(0, 0), 0xFAFBFCFD);
    CHECK_EQ(r.radar->doppler(0, 3), 0x0A0D4E4F);
    CHECK_EQ(r.radar->dataType(), R::DEBUG_DATA);
}
#endif

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(rdmap_bad_trailer_then_valid) // audit R-1
{
    Rig r(false);
    Bytes bad = mapFrame(1);
    bad[1284] = 0;
    r.deliver(concat({ bad, mapFrame(2) }));
    CHECK(r.radar->newData());
    CHECK_EQ(r.radar->doppler(0, 0), 2);
}
#endif

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(rdmap_with_lost_byte_then_valid) // audit R-1: the parser does not stall after a damaged frame
{
    for (size_t pos : { 0, 1, 3, 4, 500, 1283, 1284, 1287 })
    {
        Rig r(false);
        Bytes bad = mapFrame(1);
        bad.erase(bad.begin() + pos);
        r.deliver(concat({ bad, mapFrame(2), mapFrame(3) }));
        CHECK(r.radar->newData());
        CHECK_EQ(r.radar->doppler(0, 0), 3);
    }
}
#endif

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(rdmap_in_blocks)
{
    Rig r(false);
    Bytes in = concat({ mapFrame(1), mapFrame(2), mapFrame(3) });
    int n = 0;
    for (size_t at = 0; at < in.size(); at += 77)
    {
        r.port.feed(Bytes(in.begin() + at, in.begin() + std::min(in.size(), at + 77)));
        r.radar->read();
        if (r.radar->newData())
            n++;
    }
    CHECK_EQ(n, 3);
    CHECK_EQ(r.radar->doppler(19, 15), 3 + 1915);
}
#endif

// ================================================================ parser: mixed, damaged, mode changes

TEST(ack_with_bogus_length_is_rejected) // audit R-2
{
    Rig r(false);
    r.deliver(concat({ fromHex("fdfcfbfa ffff 0801 0000"), REPORT_MODULE }));
    CHECK_EQ(r.radar->distance(), 10);
    CHECK_EQ(r.radar->ackMillis(), 0);
    r.deliver(concat({ fromHex("fdfcfbfa 0200 0801 04030201"), reportFrame(1, 3) })); // shorter than reply + status
    CHECK_EQ(r.radar->distance(), 3);
    CHECK_EQ(r.radar->ackMillis(), 0);
}

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(mode_change_with_old_mode_bytes)
{
    Rig r(false);
    // a cut line, the close ACK, Normal-mode lines still in the UART, then a Report frame
    r.deliver(concat({ text("ON\r\nRange 1"), ackFrame(0x00FE), text("ON\r\nRange 20\r\n"), reportFrame(1, 30) }));
    CHECK_EQ(r.radar->dataType(), R::REPORT_DATA);
    CHECK_EQ(r.radar->distance(), 30);
    CHECK_EQ(r.radar->lastAckReply(), 0x01FE);
    r.deliver(concat({ reportFrame(1, 31), mapFrame(5) }));
    CHECK_EQ(r.radar->dataType(), R::DEBUG_DATA);
    CHECK(!r.radar->presence()); // Debug mode has no presence
    CHECK_EQ(r.radar->distance(), 0);
    r.deliver(text("OFF\r\n"));
    CHECK_EQ(r.radar->dataType(), R::NORMAL_DATA);
    CHECK(r.radar->dopplerTable() == nullptr);
}
#endif

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(garbage_between_frames)
{
    Rig r(false);
    r.deliver(concat({ fromHex("00 4f 52 61 aa bf f4 fd fc 0d 0a 52"), reportFrame(1, 9), text("xxOxRxx"), mapFrame(4) }));
    CHECK(r.radar->newData());
    CHECK_EQ(r.radar->doppler(1, 1), 4 + 101);
}
#endif

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(getters_return_0_for_other_data)
{
    Rig r(false);
    CHECK_EQ(r.radar->dataType(), R::NO_DATA);
    CHECK(!r.radar->presence());
    CHECK_EQ(r.radar->distance(), 0);
    CHECK_EQ(r.radar->energyAtGate(0), 0);
    CHECK_EQ(r.radar->doppler(0, 0), 0);
    CHECK(r.radar->dopplerTable() == nullptr);
    r.deliver(REPORT_MODULE);
    CHECK_EQ(r.radar->energyAtGate(-1), 0);
    CHECK_EQ(r.radar->energyAtGate(16), 0);
    CHECK_EQ(r.radar->doppler(0, 0), 0);
    r.deliver(mapFrame(1));
    CHECK_EQ(r.radar->energyAtGate(0), 0);
    CHECK_EQ(r.radar->reportGates(), 0);
    CHECK_EQ(r.radar->doppler(20, 0), 0);
    CHECK_EQ(r.radar->doppler(0, 16), 0);
    CHECK_EQ(r.radar->doppler(-1, 0), 0);
}
#endif

TEST(every_single_byte_error_in_a_report_stream)
{
    const Bytes f1 = reportFrame(1, 1), f2 = reportFrame(1, 2), f3 = reportFrame(1, 3);
    for (int kind = 0; kind < 3; kind++)
        for (size_t pos = 0; pos < f2.size(); pos++)
        {
            Bytes bad = f2;
            if (kind == 0) bad.erase(bad.begin() + pos);
            else if (kind == 1) bad[pos] ^= 0x5A;
            else bad.insert(bad.begin() + pos, 0xF4);
            Rig r(false);
            std::vector<uint16_t> seen;
            for (const Bytes& b : { f1, bad, f3 })
            {
                r.deliver(b);
                if (r.radar->newData())
                    seen.push_back(r.radar->distance());
            }
            const bool ok = seen.size() >= 2 && seen.front() == 1 && seen.back() == 3;
            if (!ok)
                printf("    kind %d pos %u: %u frames\n", kind, static_cast<unsigned>(pos), static_cast<unsigned>(seen.size()));
            CHECK(ok);
        }
}

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(frames_across_the_end_of_the_circular_buffer)
{
    // a stream of Report frames, lines and RDMaps; every item has a key: the distance of a Report frame (0..59),
    // 1000 + the distance of a "Range" line, 2000 + the first value of an RDMap
    Bytes in;
    std::vector<size_t> ends; // offset after the last byte of each data item
    std::vector<int> keys;
    for (int i = 0; i < 60; i++)
    {
        in = concat({ in, reportFrame(1, static_cast<uint16_t>(i)) });
        ends.push_back(in.size());
        keys.push_back(i);
        if (i % 7 == 0)
        {
            in = concat({ in, mapFrame(static_cast<uint32_t>(i)) });
            keys.push_back(2000 + i);
        }
        else
        {
            in = concat({ in, text("ON\r\nRange "), text(std::to_string(100 + i).c_str()), text("\r\n") });
            keys.push_back(1000 + 100 + i);
        }
        ends.push_back(in.size());
    }
    for (size_t block : { 1, 7, 45, 64, 100, 1000, 2047 })
    {
        Rig r(false);
        size_t next = 0; // the first item not completed yet
        bool ok = true;
        for (size_t at = 0; at < in.size(); at += block)
        {
            const size_t to = std::min(in.size(), at + block);
            r.port.feed(Bytes(in.begin() + at, in.begin() + to));
            r.radar->read();
            size_t done = next;
            while (done < ends.size() && ends[done] <= to)
                done++;
            const bool expected = done > next;
            if (r.radar->newData() != expected)
                ok = false;
            if (expected)
            {
                const int key = keys[done - 1];
                const int got = r.radar->dataType() == R::REPORT_DATA ? r.radar->distance()
                    : r.radar->dataType() == R::NORMAL_DATA ? 1000 + r.radar->distance()
                    : 2000 + static_cast<int>(r.radar->doppler(0, 0));
                if (got != key)
                    ok = false;
            }
            next = done;
        }
        if (!ok)
            printf("    block %u\n", static_cast<unsigned>(block));
        CHECK(ok);
    }
}
#endif

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(more_bytes_than_the_circular_buffer_in_one_read)
{
    Rig r(false);
    Bytes in;
    for (int i = 0; i < 5; i++)
        in = concat({ in, mapFrame(i) });
    r.deliver(in);
    CHECK(r.radar->newData());
    CHECK_EQ(r.radar->doppler(0, 0), 4);
    CHECK_EQ(r.port.rx.size(), 0);
}
#endif

TEST(new_data_once_and_times)
{
    Rig r(false);
    CHECK(!r.radar->newData());
    CHECK_EQ(r.radar->dataMillis(), 0);
    r.deliver(concat({ REPORT_MODULE, REPORT_MODULE }));
    CHECK(r.radar->newData());
    CHECK(!r.radar->newData());
    CHECK_EQ(r.radar->dataMillis(), 100);
    r.deliver(ackFrame(0x00FE));
    CHECK(!r.radar->newData()); // an ACK is not data
    CHECK_EQ(r.radar->ackMillis(), 200);
    CHECK_EQ(r.radar->dataMillis(), 100);
}

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(buffers_are_aligned_to_4_bytes)
{
    Rig r(false);
    r.deliver(mapFrame());
    CHECK_EQ(reinterpret_cast<uintptr_t>(r.radar->dopplerTable()) % 4, 0);
}
#endif

#if !RD03_DEBUG_FRAMES
TEST(rdmap_frames_are_skipped_without_the_buffer) // RD03_DEBUG_FRAMES 0, ring of 128 bytes
{
    Rig r(false);
    int n = 0;
    for (int i = 0; i < 3; i++)
    {
        r.deliver(concat({ reportFrame(1, static_cast<uint16_t>(10 + i)), mapFrame(static_cast<uint32_t>(i)) }));
        if (r.radar->newData())
            n++;
        CHECK_EQ(r.radar->dataType(), R::REPORT_DATA);
        CHECK_EQ(r.radar->distance(), 10 + i);
    }
    CHECK_EQ(n, 3);
    CHECK(r.radar->dopplerTable() == nullptr);
    r.deliver(text("ON\r\nRange 7\r\n"));
    CHECK_EQ(r.radar->distance(), 7);
}

#endif
// ================================================================ command frames (protocol examples)

TEST(frame_open_and_close_command_mode)
{
    Rig r;
    r.radar->enableConfigMode();
    CHECK_BYTES(r.port.sent[0], fromHex("FDFCFBFA 0400 FF00 0100 04030201"));
    r.port.sent.clear();
    r.radar->disableConfigMode();
    CHECK_BYTES(r.port.sent[0], fromHex("FDFCFBFA 0200 FE00 04030201"));
}

TEST(frame_set_and_read_parameter)
{
    Rig r;
    CHECK_BYTES(r.commandBytes([](R& x) { x.setMaxGate(3); }), fromHex("FDFCFBFA 0800 0700 0100 03000000 04030201"));
    CHECK_BYTES(r.commandBytes([](R& x) { uint32_t v; x.reqParameter(R::MAX_GATE, v); }), fromHex("FDFCFBFA 0400 0800 0100 04030201"));
    CHECK_BYTES(r.commandBytes([](R& x) { uint32_t v; x.reqParameter(R::ABD, v); }), fromHex("FDFCFBFA 0400 0800 2F00 04030201"));
}

TEST(frame_set_parameter_with_abd)
{
    Rig r;
    r.radar->setPersistent(true);
    CHECK(r.radar->persistent());
    CHECK_BYTES(r.commandBytes([](R& x) { x.setMaxGate(3); }), fromHex("FDFCFBFA 0E00 0700 0100 03000000 2F00 64000000 04030201"));
    // protocol: trigger threshold of the first gate 47.74 dB, saved (the document writes the word as 0x0011)
    CHECK_BYTES(r.commandBytes([](R& x) { x.setParameter(0x0011, R::dBToLinear(47.74f)); }),
        fromHex("FDFCFBFA 0E00 0700 1100 25E80000 2F00 64000000 04030201"));
}

TEST(frame_auto_threshold_system_mode_and_texts)
{
    Rig r;
    CHECK_BYTES(r.commandBytes([](R& x) { x.startAutoThreshold(40, 15); }), fromHex("FDFCFBFA 0600 0900 28000F00 04030201"));
    CHECK_BYTES(r.commandBytes([](R& x) { uint16_t p; x.reqAutoThresholdProgress(p); }), fromHex("FDFCFBFA 0200 0A00 04030201"));
    CHECK_BYTES(r.commandBytes([](R& x) { x.setSystemMode(R::DEBUG_MODE); }), fromHex("FDFCFBFA 0800 1200 0000 00000000 04030201"));
    CHECK_BYTES(r.commandBytes([](R& x) { x.setSystemMode(R::REPORT_MODE); }), fromHex("FDFCFBFA 0800 1200 0000 04000000 04030201"));
    CHECK_BYTES(r.commandBytes([](R& x) { x.setSystemMode(R::NORMAL_MODE); }), fromHex("FDFCFBFA 0800 1200 0000 64000000 04030201"));
    CHECK_BYTES(r.commandBytes([](R& x) { char t[16]; x.reqFirmwareVersion(t, sizeof(t)); }), fromHex("FDFCFBFA 0200 0000 04030201"));
    CHECK_BYTES(r.commandBytes([](R& x) { char t[16]; x.reqSerialNumber(t, sizeof(t)); }), fromHex("FDFCFBFA 0200 1100 04030201"));
}

TEST(db_conversion)
{
    CHECK_EQ(R::dBToLinear(47.74f), 59429); // protocol 2.3.3
    CHECK_EQ(R::dBToLinear(0.0f), 1);
    CHECK_EQ(R::dBToLinear(-5.0f), 1);
    CHECK_EQ(R::dBToLinear(30.0f), 1000);
    CHECK_EQ(R::dBToLinear(97.0f), 0xFFFFFFFFUL);
    CHECK(std::fabs(R::linearTodB(59429) - 47.74f) < 0.01f);
    CHECK(std::fabs(R::linearTodB(1000) - 30.0f) < 0.001f);
    CHECK_EQ(R::linearTodB(0), 0);
    CHECK_EQ(R::linearTodB(1), 0);
}

// ================================================================ commands against the simulator

TEST(open_command_mode_reads_version_and_buffer_size)
{
    Rig r;
    CHECK_EQ(r.radar->protocolVersion(), 0);
    CHECK(r.radar->enableConfigMode());
    CHECK(r.radar->isInConfigMode());
    CHECK_EQ(r.radar->protocolVersion(), 2);
    CHECK_EQ(r.radar->commandBufferSize(), 32);
    CHECK(r.radar->disableConfigMode());
    CHECK(!r.radar->isInConfigMode());
}

TEST(parameter_write_and_read_back)
{
    Rig r;
    uint32_t v = 0;
    CHECK(r.radar->reqParameter(R::MAX_GATE, v));
    CHECK_EQ(v, 12);
    CHECK(r.radar->setMaxGate(9));
    CHECK(r.radar->reqParameter(R::MAX_GATE, v));
    CHECK_EQ(v, 9);
    CHECK(r.radar->setTriggerThreshold(3, 1234));
    CHECK(r.radar->reqTriggerThreshold(3, v));
    CHECK_EQ(v, 1234);
    CHECK(r.radar->setHoldThreshold(15, 77));
    CHECK(r.radar->reqHoldThreshold(15, v));
    CHECK_EQ(v, 77);
    CHECK(r.radar->setDisappearDelay(5) && r.radar->setMinGate(1));
    CHECK(r.radar->setMinFramesForDetection(3) && r.radar->setMinFramesForDisappear(20));
    CHECK_EQ(r.sim.params[0x0004], 5);
    CHECK_EQ(r.sim.params[0x0000], 1);
    CHECK_EQ(r.sim.params[0x0002], 3);
    CHECK_EQ(r.sim.params[0x0003], 20);
    CHECK(!r.radar->isInConfigMode());
}

TEST(gate_numbers_are_checked_before_sending)
{
    Rig r;
    uint32_t v = 0;
    CHECK(!r.radar->setTriggerThreshold(16, 1)); // would be the hold threshold of gate 0
    CHECK(!r.radar->setHoldThreshold(16, 1));
    CHECK(!r.radar->setMinGate(16));
    CHECK(!r.radar->setMaxGate(200));
    CHECK(!r.radar->reqTriggerThreshold(16, v));
    CHECK(!r.radar->reqHoldThreshold(16, v));
    CHECK(r.port.sent.empty());
}

TEST(persistent_writes_append_abd)
{
    Rig r;
    r.sim.params[0x002F] = 55;
    r.radar->setPersistent(true);
    CHECK(r.radar->setMaxGate(7));
    CHECK_EQ(r.sim.params[0x0001], 7);
    CHECK_EQ(r.sim.params[0x002F], 100); // what the simulator does with the pair: it is the hold threshold of gate 15
    r.radar->setPersistent(false);
    CHECK(!r.radar->persistent());
    CHECK(r.radar->setMaxGate(8));
    const Bytes& last = r.port.sent[r.port.sent.size() - 2]; // before the close command
    CHECK_EQ(last.size(), 18);
}

TEST(plain_writes_are_lost_at_power_off) // as measured on the module (firmware v2.0.2)
{
    Rig r;
    CHECK(r.radar->setMaxGate(9));
    CHECK(r.radar->setDisappearDelay(30));
    r.sim.powerCycle();
    uint32_t v = 0;
    CHECK(r.radar->reqParameter(0x0001, v));
    CHECK_EQ(v, 12);
    CHECK(r.radar->reqParameter(0x0004, v));
    CHECK_EQ(v, 60);
}

TEST(save_parameters_keeps_the_earlier_plain_writes)
{
    Rig r;
    CHECK(r.radar->setDisappearDelay(30));
    CHECK(r.radar->setTriggerThreshold(3, 4321));
    r.sim.params[0x002F] = 55;
    CHECK(r.radar->saveParameters());
    CHECK(!r.radar->persistent()); // the setting is not changed
    // read the highest gate, then write it back with the pair: FD FC FB FA 0E 00 07 00 01 00 0C 00 00 00 2F 00 64 00 00 00 04 03 02 01
    Bytes write;
    for (const Bytes& f : r.port.sent)
        if (FakeSerial::commandOf(f) == 0x0007)
            write = f;
    CHECK(write == fromHex("FD FC FB FA 0E 00 07 00 01 00 0C 00 00 00 2F 00 64 00 00 00 04 03 02 01"));
    r.sim.powerCycle();
    CHECK_EQ(r.sim.params[0x0004], 30);
    CHECK_EQ(r.sim.params[0x0013], 4321);
    CHECK_EQ(r.sim.params[0x0001], 12);
    CHECK_EQ(r.sim.params[0x002F], 100); // saving sets the hold threshold of gate 15 to 100
}

TEST(save_parameters_fails_without_an_answer)
{
    Rig r;
    r.sim.mute = true;
    CHECK(!r.radar->saveParameters());
    CHECK_EQ(r.countSent(0x0007), 0);
}

TEST(all_parameters_in_one_session)
{
    Rig r;
    R::RadarParameters p;
    memset(&p, 0xEE, sizeof(p));
    CHECK(r.radar->reqParameters(p));
    CHECK_EQ(p.minGate, 0);
    CHECK_EQ(p.maxGate, 12);
    CHECK_EQ(p.minFramesDetect, 1);
    CHECK_EQ(p.minFramesDisappear, 10);
    CHECK_EQ(p.disappearDelay, 60);
    CHECK_EQ(p.triggerThreshold[0], 60000);
    CHECK_EQ(p.triggerThreshold[3], 2000);
    CHECK_EQ(p.holdThreshold[15], 100);
    CHECK_EQ(r.countSent(0x00FF), 1);
    CHECK_EQ(r.countSent(0x0008), 37);
    CHECK_EQ(r.countSent(0x00FE), 1);
    CHECK(!r.radar->isInConfigMode());
}

TEST(all_parameters_unchanged_when_a_read_fails)
{
    Rig r;
    r.sim.params.erase(0x0025);
    R::RadarParameters p;
    memset(&p, 0xEE, sizeof(p));
    CHECK(!r.radar->reqParameters(p));
    CHECK_EQ(p.maxGate, 0xEEEEEEEE);
    CHECK(!r.radar->isInConfigMode());
}

TEST(auto_threshold_runs_to_100)
{
    Rig r;
    CHECK(!r.radar->startAutoThreshold(9, 15));
    CHECK(!r.radar->startAutoThreshold(40, 201));
    CHECK(r.port.sent.empty());
    CHECK(r.radar->startAutoThreshold(40, 15));
    CHECK_EQ(r.sim.autoTrigger, 40);
    CHECK_EQ(r.sim.autoHold, 15);
    uint16_t pc = 999;
    std::vector<uint16_t> seen;
    for (int i = 0; i < 5 && pc != 100; i++)
    {
        CHECK(r.radar->reqAutoThresholdProgress(pc));
        seen.push_back(pc);
    }
    CHECK_EQ(seen.size(), 4);
    CHECK_EQ(seen[0], 0);
    CHECK_EQ(pc, 100);
}

TEST(firmware_version_and_serial_number) // undocumented commands, as answered by the module
{
    Rig r;
    char t[16] = "x";
    CHECK(r.radar->reqFirmwareVersion(t, sizeof(t)));
    CHECK(std::string(t) == "v2.0.2");
    CHECK(r.radar->reqSerialNumber(t, sizeof(t)));
    CHECK(std::string(t) == "FFFFFFFF");
    char small[4];
    CHECK(r.radar->reqFirmwareVersion(small, sizeof(small)));
    CHECK(std::string(small) == "v2.");
}

TEST(acks_captured_from_the_module)
{
    Rig r(false);
    r.port.device = [](FakeSerial& p, const Bytes& f) {
        const uint16_t cmd = FakeSerial::commandOf(f);
        if (cmd == 0x00FF) p.feed(fromHex("fdfcfbfa0800ff0100000200200004030201"));
        if (cmd == 0x00FE) p.feed(fromHex("fdfcfbfa0400fe01000004030201"));
        if (cmd == 0x0000) p.feed(fromHex("fdfcfbfa0c0000010000060076322e302e3204030201"));
        if (cmd == 0x0011) p.feed(fromHex("fdfcfbfa0e00110100000800464646464646464604030201"));
        if (cmd == 0x0008) p.feed(fromHex("fdfcfbfa0800080100000c00000004030201"));
        if (cmd == 0x000A) p.feed(fromHex("fdfcfbfa06000a010000640004030201"));
        if (cmd == 0x0012) p.feed(fromHex("fdfcfbfa04001201000004030201"));
    };
    char t[16];
    CHECK(r.radar->reqFirmwareVersion(t, sizeof(t)));
    CHECK(std::string(t) == "v2.0.2");
    CHECK(r.radar->reqSerialNumber(t, sizeof(t)));
    CHECK(std::string(t) == "FFFFFFFF");
    uint32_t v = 0;
    CHECK(r.radar->reqParameter(R::MAX_GATE, v));
    CHECK_EQ(v, 12);
    uint16_t pc = 0;
    CHECK(r.radar->reqAutoThresholdProgress(pc));
    CHECK_EQ(pc, 100);
    CHECK(r.radar->setSystemMode(R::REPORT_MODE));
}

TEST(text_longer_than_its_ack_is_rejected) // audit R-11
{
    Rig r;
    r.sim.textLengthExtra = 1;
    char t[16] = "x";
    CHECK(!r.radar->reqFirmwareVersion(t, sizeof(t)));
    CHECK_EQ(t[0], 0);
    CHECK(!r.radar->reqFirmwareVersion(nullptr, 5));
}

TEST(failed_status_and_short_ack)
{
    Rig r;
    r.sim.failCommand = 0x0008;
    uint32_t v = 77;
    CHECK(!r.radar->reqParameter(R::MAX_GATE, v));
    CHECK_EQ(v, 77);
    r.sim.failCommand = 0xffff;
    r.sim.shortAckOf = 0x0008;
    CHECK(!r.radar->reqParameter(R::MAX_GATE, v));
    CHECK_EQ(v, 77);
    r.sim.shortAckOf = 0x000A;
    uint16_t pc = 5;
    CHECK(!r.radar->reqAutoThresholdProgress(pc));
    CHECK_EQ(pc, 5);
    CHECK(!r.radar->isInConfigMode());
}

TEST(unanswered_command_times_out)
{
    Rig r;
    r.sim.silentCommand = 0x0007;
    CHECK(!r.radar->setMaxGate(3));
    CHECK(!r.radar->isInConfigMode()); // closed after the failure
    CHECK_EQ(r.countSent(0x00FE), 1);
}

TEST(mute_radar_time_bound)
{
    Rig r;
    r.sim.mute = true;
    const unsigned long t0 = millis();
    CHECK(!r.radar->setMaxGate(3));
    CHECK(millis() - t0 <= 3 * 300 + 10);
    CHECK_EQ(r.countSent(0x00FF), 3);
    CHECK_EQ(r.countSent(0x0007), 0); // nothing sent when the command mode cannot be opened
}

TEST(enable_config_mode_is_retried)
{
    Rig r;
    r.sim.ignoreEnable = 1;
    CHECK(r.radar->enableConfigMode());
    CHECK_EQ(r.countSent(0x00FF), 2);
}

TEST(stale_ack_of_another_command_is_skipped)
{
    Rig r;
    r.radar->enableConfigMode();
    r.sim.beforeNextAck = ackFrame(0x0012);
    uint32_t v = 0;
    CHECK(r.radar->reqParameter(R::MAX_GATE, v));
    CHECK_EQ(v, 12);
}

TEST(data_before_the_ack_is_kept)
{
    Rig r;
    r.radar->enableConfigMode();
    r.sim.beforeNextAck = concat({ reportFrame(1, 42), text("garbage") });
    uint32_t v = 0;
    CHECK(r.radar->reqParameter(R::MAX_GATE, v));
    CHECK(r.radar->newData());
    CHECK_EQ(r.radar->distance(), 42);
}

TEST(data_right_after_the_close_ack_is_not_lost)
{
    Rig r;
    r.sim.mode = 0x04;
    r.sim.streaming = true;
    CHECK(r.radar->setMaxGate(5));
    r.radar->read();
    CHECK(r.radar->newData());
    CHECK_EQ(r.radar->dataType(), R::REPORT_DATA);
}

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(late_ack_while_streaming_rdmaps)
{
    Rig r;
    r.sim.mode = 0x00;
    r.sim.streaming = true;
    for (int i = 0; i < 10; i++)
    {
        fake::advanceMicros(50000);
        r.radar->read();
    }
    CHECK(r.radar->hasMapData());
    r.sim.ackDelayMs = 110; // longer than the frame timeout: the first attempt fails
    CHECK(r.radar->enableConfigMode());
    r.sim.ackDelayMs = 0;
    uint32_t v = 0;
    CHECK(r.radar->reqParameter(R::MAX_GATE, v));
    CHECK_EQ(v, 12);
    CHECK(r.radar->disableConfigMode());
}
#endif

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(system_mode_switch_followed_by_the_parser)
{
    Rig r;
    r.sim.streaming = true;
    const R::SystemMode modes[] = { R::REPORT_MODE, R::DEBUG_MODE, R::NORMAL_MODE };
    const R::DataType types[] = { R::REPORT_DATA, R::DEBUG_DATA, R::NORMAL_DATA };
    for (int i = 0; i < 3; i++)
    {
        CHECK(r.radar->setSystemMode(modes[i]));
        for (int k = 0; k < 5; k++)
        {
            fake::advanceMicros(100000);
            r.radar->read();
        }
        CHECK_EQ(r.radar->dataType(), types[i]);
    }
    CHECK_EQ(r.radar->distance(), 10);
}
#endif

TEST(one_session_for_several_commands)
{
    Rig r;
    CHECK(r.radar->enableConfigMode());
    uint32_t v;
    CHECK(r.radar->setMaxGate(4) && r.radar->reqParameter(R::MAX_GATE, v) && r.radar->setSystemMode(R::REPORT_MODE));
    CHECK(r.radar->isInConfigMode());
    CHECK(r.radar->disableConfigMode());
    CHECK_EQ(r.countSent(0x00FF), 1);
    CHECK_EQ(r.countSent(0x00FE), 1);
}

TEST(inter_command_delay_is_applied)
{
    Rig r;
    r.radar->setInterCommandDelay(20);
    CHECK_EQ(r.radar->getInterCommandDelay(), 20);
    r.radar->setMaxGate(3);
    CHECK_EQ(r.port.sent.size(), 3);
    for (size_t i = 1; i < r.port.sentAtMs.size(); i++)
        CHECK(r.port.sentAtMs[i] - r.port.sentAtMs[i - 1] >= 20);
}

TEST(frame_timeout_setting)
{
    Rig r;
    CHECK_EQ(r.radar->getFrameTimeOut(), 300);
    r.radar->setFrameTimeOut(30);
    r.sim.mute = true;
    const unsigned long t0 = millis();
    CHECK(!r.radar->enableConfigMode(1));
    CHECK(millis() - t0 <= 31);
}

TEST(send_raw_frame_and_check_its_ack)
{
    Rig r;
    const Bytes f = fromHex("FDFCFBFA 0400 FF00 0100 04030201");
    r.radar->sendRaw(f.data(), static_cast<int>(f.size()));
    CHECK_EQ(r.radar->ackMillis(), 0);
    fake::advanceMicros(3000);
    r.radar->read();
    CHECK_EQ(r.radar->ackMillis(), 3);
    CHECK_EQ(r.radar->lastAckReply(), 0x01FF);
    CHECK_EQ(r.radar->lastAckStatus(), 0);
}

// ================================================================ dumps, logging, version

struct CapturePrint : Print
{
    std::string s;
    size_t write(uint8_t c) override { s += static_cast<char>(c); return 1; }
};

#if RD03_DEBUG_FRAMES // needs the RDMap buffer
TEST(dump_frame_and_ack_frame)
{
    Rig r(false);
    CapturePrint out;
    r.radar->dumpFrame(out);
    r.radar->dumpAckFrame(out);
    CHECK(out.s == "[]\r\n[]\r\n");
    out.s.clear();
    r.deliver(text("ON\r\nRange 10\r\n"));
    r.radar->dumpFrame(out);
    CHECK(out.s == "[52616e67652031300d0a]\r\n");
    out.s.clear();
    r.deliver(concat({ ackFrame(0x00FE), REPORT_MODULE }));
    r.radar->dumpFrame(out);
    r.radar->dumpAckFrame(out);
    CHECK(out.s == "[f4f3f2f12300010a005d5f692b240448012800190019000d0012000a0011000a001d00110014001100f8f7f6f5]\r\n"
                   "[fdfcfbfa0400fe01000004030201]\r\n");
    out.s.clear();
    r.deliver(mapFrame());
    r.radar->dumpFrame(out);
    CHECK(out.s == "[aabf101400000000010000000200000003000000040000000500000006000000...]\r\n");
}
#endif

TEST(version_macros)
{
    CHECK(std::string(AI_THINKER_RD_03_VERSION) == "1.0.0");
    CHECK_EQ(AI_THINKER_RD_03_VERSION_MAJOR * 10000 + AI_THINKER_RD_03_VERSION_MINOR * 100 + AI_THINKER_RD_03_VERSION_PATCH, 10000);
}

TEST(logging_off_by_default_off_esp)
{
    Rig r(false);
    CHECK(r.radar->logger() == nullptr);
    CHECK_EQ(r.radar->logLevelSet(), R::LOG_OFF);
}

TEST(warnings_go_to_the_logger)
{
    Rig r;
    CapturePrint log;
    r.radar->setLogger(&log, R::LOG_WARN);
    r.sim.mute = true;
    r.radar->enableConfigMode(1);
    CHECK(log.s.find("TimeOut") != std::string::npos);
    log.s.clear();
    r.radar->setLogger(&log, R::LOG_ERROR);
    r.radar->enableConfigMode(1);
    CHECK(log.s.empty());
    r.radar->setLogger(nullptr);
    r.radar->enableConfigMode(1);
    CHECK(log.s.empty());
}

TEST(frame_dumps_only_when_compiled_in_and_enabled)
{
    Rig r;
    CapturePrint log;
    r.radar->setLogger(&log, R::LOG_VERBOSE);
    r.radar->enableConfigMode();
#if RD03_LOG_LEVEL >= 7
    CHECK(log.s.find(">>[fdfcfbfa0400ff00010004030201]") != std::string::npos);
    CHECK(log.s.find("<<[fdfcfbfa0800ff0100000200200004030201]") != std::string::npos);
#else
    CHECK(log.s.empty());
#endif
}

int main()
{
    return testing::runAll();
}
