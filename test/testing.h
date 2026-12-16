// Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
// Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
// Tiny host test framework + a fake serial port that can simulate the radar.
//
// TEST(name)                 a test that must pass
// KNOWN_BUG_TEST(name, id)   a test for a known, not yet fixed bug (audit id, e.g. "H-2").
//                            It is expected to fail (XFAIL). If it passes (XPASS) the run fails,
//                            to remind you to turn it into a normal TEST.
// The runner returns 0 when there are no FAIL and no XPASS results.
#pragma once

#include "Arduino.h"
#include <cstdio>
#include <vector>

namespace testing
{
    typedef void (*TestFn)();
    struct TestCase { const char* name; TestFn fn; const char* knownBug; };

    inline std::vector<TestCase>& registry() { static std::vector<TestCase> r; return r; }
    inline bool& currentFailed() { static bool f; return f; }
    inline const char*& currentKnownBug() { static const char* k; return k; }

    struct Registrar
    {
        Registrar(const char* name, TestFn fn, const char* bug) { registry().push_back({ name, fn, bug }); }
    };

    inline void fail(const char* file, int line, const char* what)
    {
        currentFailed() = true;
        if (!currentKnownBug())
            printf("    %s:%d: CHECK failed: %s\n", file, line, what);
    }

    inline int runAll()
    {
        int pass = 0, failN = 0, xfail = 0, xpass = 0;
        for (const TestCase& t : registry())
        {
            fake::reset();
            currentFailed() = false;
            currentKnownBug() = t.knownBug;
            t.fn();
            if (!t.knownBug)
            {
                if (currentFailed()) { failN++; printf("FAIL   %s\n", t.name); }
                else { pass++; printf("pass   %s\n", t.name); }
            }
            else
            {
                if (currentFailed()) { xfail++; printf("xfail  %s  [known bug %s]\n", t.name, t.knownBug); }
                else { xpass++; printf("XPASS  %s  [known bug %s seems fixed: change KNOWN_BUG_TEST to TEST]\n", t.name, t.knownBug); }
            }
        }
        printf("\n%d passed, %d failed, %d known bugs (xfail), %d unexpectedly passed (xpass)\n", pass, failN, xfail, xpass);
        return (failN || xpass) ? 1 : 0;
    }
}

#define TEST(name) \
    static void name(); \
    static testing::Registrar reg_##name(#name, name, nullptr); \
    static void name()

#define KNOWN_BUG_TEST(name, bug) \
    static void name(); \
    static testing::Registrar reg_##name(#name, name, bug); \
    static void name()

#define CHECK(cond) do { if (!(cond)) testing::fail(__FILE__, __LINE__, #cond); } while (0)
#define CHECK_EQ(a, b) do { \
        long long va_ = (long long)(a), vb_ = (long long)(b); \
        if (va_ != vb_) { \
            std::string m_ = std::string(#a " == " #b " (") + std::to_string(va_) + " != " + std::to_string(vb_) + ")"; \
            testing::fail(__FILE__, __LINE__, m_.c_str()); } \
    } while (0)

typedef std::vector<uint8_t> Bytes;

inline Bytes concat(std::initializer_list<Bytes> parts)
{
    Bytes r;
    for (const Bytes& p : parts)
        r.insert(r.end(), p.begin(), p.end());
    return r;
}

inline void appendLE(Bytes& b, uint32_t v, int n)
{
    for (int i = 0; i < n; i++)
        b.push_back(static_cast<uint8_t>(v >> (8 * i)));
}

inline uint32_t readLE(const Bytes& b, size_t at, int n)
{
    uint32_t v = 0;
    for (int i = 0; i < n; i++)
        v |= static_cast<uint32_t>(b[at + i]) << (8 * i);
    return v;
}

inline std::string hex(const Bytes& b)
{
    std::string s;
    char t[4];
    for (size_t i = 0; i < b.size(); i++)
    {
        snprintf(t, sizeof(t), i ? " %02X" : "%02X", b[i]);
        s += t;
    }
    return s;
}

#define CHECK_BYTES(got, expected) do { \
        if ((got) != (expected)) { \
            std::string m_ = std::string(#got " == " #expected "\n      got:      ") + hex(got) + "\n      expected: " + hex(expected); \
            testing::fail(__FILE__, __LINE__, m_.c_str()); } \
    } while (0)

// Command / ACK frames: FD FC FB FA, uint16 length, payload, 04 03 02 01
inline Bytes cmdFrame(const Bytes& payload)
{
    Bytes f = { 0xFD, 0xFC, 0xFB, 0xFA };
    appendLE(f, static_cast<uint32_t>(payload.size()), 2);
    f.insert(f.end(), payload.begin(), payload.end());
    f.insert(f.end(), { 0x04, 0x03, 0x02, 0x01 });
    return f;
}

// ACK: command | 0x0100, status (0 = success), extra payload
inline Bytes ackFrame(uint16_t cmd, const Bytes& extra = Bytes(), uint16_t status = 0)
{
    Bytes p;
    appendLE(p, cmd | 0x0100, 2);
    appendLE(p, status, 2);
    p.insert(p.end(), extra.begin(), extra.end());
    return cmdFrame(p);
}

// Fake UART. Bytes queued with feed() are returned by read(). Every write() is recorded
// (with its time) and passed to the optional device simulator, which can queue a reply.
class FakeSerial : public HardwareSerial
{
public:
    std::deque<uint8_t> rx;
    std::vector<Bytes> sent;              // one entry per write(buf, n) call
    std::vector<unsigned long> sentAtMs;  // millis() of each write
    std::function<void(FakeSerial&, const Bytes&)> device;
    std::function<void(FakeSerial&)> idle; // called when the receive queue is empty (e.g. to deliver bytes over time)

    void feed(const Bytes& b) { rx.insert(rx.end(), b.begin(), b.end()); }
    int available() override
    {
        if (rx.empty() && idle)
            idle(*this);
        return static_cast<int>(rx.size());
    }
    int read() override
    {
        if (rx.empty())
            return -1;
        uint8_t c = rx.front();
        rx.pop_front();
        return c;
    }
    size_t write(uint8_t c) override { return write(&c, 1); }
    size_t write(const uint8_t* buf, size_t n) override
    {
        Bytes f(buf, buf + n);
        sent.push_back(f);
        sentAtMs.push_back(millis());
        if (device)
            device(*this, f);
        return n;
    }
    // command word of a sent command frame
    static uint16_t commandOf(const Bytes& f) { return f.size() >= 8 ? static_cast<uint16_t>(readLE(f, 6, 2)) : 0xffff; }
};
