// Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
// Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
#include "Arduino.h"

static unsigned long long g_micros = 0;

unsigned long millis() { return static_cast<unsigned long>(g_micros / 1000ULL); }
unsigned long micros() { return static_cast<unsigned long>(g_micros); }
void delay(unsigned long ms) { g_micros += 1000ULL * ms; }
void delayMicroseconds(unsigned int us) { g_micros += us; }

namespace fake
{
    void reset() { g_micros = 0; }
    void advanceMicros(unsigned long us) { g_micros += us; }
}

HardwareSerial Serial;
