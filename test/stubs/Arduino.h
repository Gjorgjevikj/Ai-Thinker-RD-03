// Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
// Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
// Minimal Arduino API stub for compiling the library on a PC (host unit tests).
// Only what the library uses is provided. Time is simulated: it advances only through
// delay() / delayMicroseconds() and fake::advanceMicros().
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <string>
#include <vector>

typedef uint8_t byte;
typedef bool boolean;

#define HEX 16
#define DEC 10
#define SERIAL_8N1 0x800001c

unsigned long millis();
unsigned long micros();
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);

namespace fake
{
    void reset();                       // set the simulated time to 0
    void advanceMicros(unsigned long us);
}

// by-value min/max (Arduino style) so packed struct fields can be passed
template <class T, class U> inline auto min(T a, U b) -> decltype(a < b ? a : b) { return a < b ? a : b; }
template <class T, class U> inline auto max(T a, U b) -> decltype(a < b ? a : b) { return a < b ? b : a; }

class String
{
public:
    String(const char* c = "") : s(c ? c : "") {}
    String(const std::string& str) : s(str) {}
    String operator+(const char* c) const { return String(s + (c ? c : "")); }
    String operator+(const String& o) const { return String(s + o.s); }
    const char* c_str() const { return s.c_str(); }
    size_t length() const { return s.size(); }
private:
    std::string s;
};

// flash strings: on the host F() just marks the type, as on the ARM / ESP cores
class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper*>(s))

class Print
{
public:
    virtual ~Print() {}
    virtual size_t write(uint8_t c) = 0;
    virtual size_t write(const uint8_t* buf, size_t n)
    {
        for (size_t i = 0; i < n; i++)
            write(buf[i]);
        return n;
    }
    virtual void flush() {}
    size_t print(const char* s) { return write(reinterpret_cast<const uint8_t*>(s), strlen(s)); }
    size_t print(const String& s) { return print(s.c_str()); }
    size_t print(const __FlashStringHelper* s) { return print(reinterpret_cast<const char*>(s)); }
    size_t print(char c) { return write(static_cast<uint8_t>(c)); }
    size_t print(long v, int base = DEC)
    {
        char b[24];
        snprintf(b, sizeof(b), base == HEX ? "%lX" : "%ld", v);
        return print(b);
    }
    size_t println() { return print("\r\n"); }
    size_t println(const char* s) { return print(s) + println(); }
    size_t println(const String& s) { return print(s) + println(); }
};

class Stream : public Print
{
public:
    virtual int available() = 0;
    virtual int read() = 0;
    virtual int peek() { return -1; }
    virtual size_t readBytes(uint8_t* buf, size_t len) // virtual as on ESP32 (HardwareSerial reads blocks)
    {
        size_t n = 0;
        while (n < len)
        {
            int c = read();
            if (c < 0)
                break;
            buf[n++] = static_cast<uint8_t>(c);
        }
        return n;
    }
    size_t readBytes(char* buf, size_t len) { return readBytes(reinterpret_cast<uint8_t*>(buf), len); }
};

// ESP32-style HardwareSerial (the RD-03 library uses setRxBufferSize and begin(baud, config, rx, tx))
class HardwareSerial : public Stream
{
public:
    int available() override { return 0; }
    int read() override { return -1; }
    size_t write(uint8_t) override { return 1; }
    using Print::write;
    virtual size_t setRxBufferSize(size_t n) { return n; }
    virtual void begin(unsigned long baud, uint32_t config = SERIAL_8N1, int8_t rxPin = -1, int8_t txPin = -1)
    {
        (void)baud; (void)config; (void)rxPin; (void)txPin;
    }
};

extern HardwareSerial Serial;
