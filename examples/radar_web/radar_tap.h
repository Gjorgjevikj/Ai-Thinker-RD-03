#pragma once
// Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
// Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
#include <Arduino.h>

/*
    RadarTap - sits between the library and the UART and copies all the bytes that pass in both directions

    The library works with any Stream, so it can be given this one instead of Serial1:
        RadarTap tap(Serial1);
        radar.begin(tap);

    The copies are collected as records, one after another:
        1 byte   kind: 0 = received from the radar, 1 = sent to the radar, 2 = lost (the 4 data bytes are their number)
        1 byte   number of data bytes
        4 bytes  time of the first data byte, millis(), little endian
        n bytes  data
    Use it from one task only, the one that calls the library.
*/
class RadarTap : public Stream
{
public:
    enum Kind : uint8_t { RECEIVED = 0, SENT = 1, LOST = 2 };
    static const size_t HEAD = 6;        // bytes before the data of a record
    static const size_t CAPACITY = 8192; // more than a second of Debug mode (about 6 KB/s), for the time a command blocks loop()

    explicit RadarTap(Stream& stream) : uart(stream) {}

    int available() override { return uart.available(); }
    int peek() override { return uart.peek(); }
    void flush() override { uart.flush(); }
    int read() override
    {
        const int c = uart.read();
        if (c >= 0)
            record(RECEIVED, static_cast<uint8_t>(c));
        return c;
    }
    // the library reads blocks of the bytes that are already available
    size_t readBytes(uint8_t* bytes, size_t size) override
    {
        const size_t got = uart.readBytes(bytes, size);
        for (size_t i = 0; i < got; i++)
            record(RECEIVED, bytes[i]);
        return got;
    }
    size_t readBytes(char* bytes, size_t size) override { return readBytes(reinterpret_cast<uint8_t*>(bytes), size); }
    size_t write(uint8_t c) override { return write(&c, 1); }
    size_t write(const uint8_t* bytes, size_t size) override
    {
        open = false; // every command is a record of its own
        for (size_t i = 0; i < size; i++)
            record(SENT, bytes[i]);
        open = false;
        return uart.write(bytes, size);
    }

    // the records collected since clear()
    const uint8_t* data() const { return buffer; }
    size_t size() const { return used; }
    void clear()
    {
        used = 0;
        open = false;
        if (lost)
            used = makeLost(buffer, lost);
        lost = 0;
    }

    // writes a "lost" record (HEAD + 4 bytes) and returns its size
    static size_t makeLost(uint8_t* to, uint32_t bytes)
    {
        const uint32_t now = millis();
        to[0] = LOST;
        to[1] = 4;
        memcpy(to + 2, &now, 4);
        memcpy(to + HEAD, &bytes, 4);
        return HEAD + 4;
    }

private:
    void record(Kind kind, uint8_t c)
    {
        const uint32_t now = millis();
        // a pause or the other direction starts a new record
        const bool next = !open || buffer[start] != kind || buffer[start + 1] == 255 || now - lastAt > 10;
        if (lost || used + (next ? HEAD : 0) + 1 > CAPACITY)
        {
            lost++; // full: nothing more until clear(), so that all the missing bytes are in one place
            return;
        }
        if (next)
        {
            start = used;
            buffer[start] = kind;
            buffer[start + 1] = 0;
            memcpy(buffer + start + 2, &now, 4);
            used += HEAD;
            open = true;
        }
        buffer[used++] = c;
        buffer[start + 1]++;
        lastAt = now;
    }

    Stream& uart;
    uint8_t buffer[CAPACITY];
    size_t used = 0;
    size_t start = 0;  // of the last record
    bool open = false; // the last record can be continued
    uint32_t lastAt = 0;
    uint32_t lost = 0;
};
