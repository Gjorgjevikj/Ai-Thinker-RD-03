/*
    debug_rdmap_dump - Ai-Thinker Rd-03 range-Doppler map (RDMap) dump (ESP32-S3)

    Switches the radar to Debug mode, in which it sends the full RDMap:
    20 Doppler bins x 16 range gates, one uint32 (square of the modulus) per point.
    Every complete map is sent to the PC either
      - as CSV (DUMP_BINARY 0): a line "RDMAP,<frame>,<millis>" followed by 20 lines of 16 values, or
      - binary (DUMP_BINARY 1): the 4 bytes "RDM1", uint32 frame number, then 1280 bytes (320 x uint32 LE).
    rdmap_viewer.py in this folder reads either format and shows a live heat map.

    The monitor runs at 921600 baud: one CSV map is about 2 KB. The radar sends about 4.7 maps (6 KB) per second,
    so the UART gets a 4 KB receive buffer and read() is called as often as possible.

    Wiring: Rd-03 TX -> RADAR_RX_PIN, Rd-03 RX -> RADAR_TX_PIN, 3.3V, GND.

    Memory: this sketch uses Debug mode (RDMaps), so it needs RD03_DEBUG_FRAMES=1, the default, and a large UART
    receive buffer (see "Memory use and Debug mode" in the README).

    For the Ai-Thinker Rd-03 only: the Rd-03D, Rd-03E and Rd-03 V2 speak other protocols and are not supported.
    Part of the Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
    Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
*/
#include <Ai-Thinker-RD-03.h>

#if !RD03_DEBUG_FRAMES
#error "debug_rdmap_dump needs RD03_DEBUG_FRAMES=1 (the default): the library was built without RDMap support"
#endif

// ESP32-S3-DevKitC-1, radar on Serial1 (any free pins can be used)
#define RADAR_RX_PIN 18 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 17 // ESP32 pin connected to the radar RX

#define MONITOR_BAUD 921600
#define DUMP_BINARY 1

const int DOPPLER_BINS = AiThinker_RD_03::DOPPLER_BINS; // 20
const int RANGE_GATES = AiThinker_RD_03::GATES;         // 16

AiThinker_RD_03 radar;
uint32_t frameNo = 0;

void setup()
{
    Serial.begin(MONITOR_BAUD);
    Serial1.setRxBufferSize(4096); // before begin(): room for the RDMap stream
    Serial1.begin(115200, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN); // the radar UART: 115200 8N1
    radar.begin(Serial1);
    delay(500);
    if (!radar.setSystemMode(AiThinker_RD_03::DEBUG_MODE))
        Serial.println("# switching to Debug mode failed - check the wiring");
}

void loop()
{
    radar.read();
    if (!radar.newData() || !radar.hasMapData())
        return; // no new RDMap frame
    frameNo++;

    const uint32_t* map = radar.dopplerTable(); // [DOPPLER_BINS][RANGE_GATES], row-major
#if DUMP_BINARY
    Serial.write((const uint8_t*)"RDM1", 4);
    Serial.write((const uint8_t*)&frameNo, sizeof(frameNo));
    Serial.write((const uint8_t*)map, DOPPLER_BINS * RANGE_GATES * sizeof(uint32_t));
#else
    Serial.print("RDMAP,"); Serial.print(frameNo); Serial.print(','); Serial.println(radar.dataMillis());
    for (int d = 0; d < DOPPLER_BINS; d++)
    {
        for (int r = 0; r < RANGE_GATES; r++)
        {
            if (r) Serial.print(',');
            Serial.print(map[d * RANGE_GATES + r]);
        }
        Serial.println();
    }
#endif
}
