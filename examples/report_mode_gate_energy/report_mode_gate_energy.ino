/*
    report_mode_gate_energy - Ai-Thinker Rd-03 per-gate energy bar graph (ESP32-S3)

    Switches the radar to Report mode and prints, once per second, the detection
    result, the target distance and a text bar graph of the energy of all 16 range gates
    (one gate is 70 cm). The energy is shown in dB (10*log10(energy)), because the
    raw values span several orders of magnitude.
    Set PLOTTER_OUTPUT to 1 to print "G0:..,G1:.." lines for the Arduino Serial Plotter instead.

    Wiring: Rd-03 TX -> RADAR_RX_PIN, Rd-03 RX -> RADAR_TX_PIN, 3.3V, GND.
*/
#include <Ai-Thinker-RD-03.h>
#include <math.h>

// ESP32-S3-DevKitC-1, radar on Serial1 (any free pins can be used)
#define RADAR_RX_PIN 18 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 17 // ESP32 pin connected to the radar RX

#define PLOTTER_OUTPUT 0
#define PRINT_INTERVAL_MS 1000
#define BAR_DB_PER_CHAR 1 // bar length: one character per dB

AiThinker_RD_03 radar;
unsigned long lastPrint = 0;

float energyDb(uint16_t e)
{
    return e > 0 ? 10.0f * log10f((float)e) : 0.0f;
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN); // the radar UART: 115200 8N1
    radar.begin(Serial1);
    delay(500);
    if (!radar.setSystemMode(AiThinker_RD_03::REPORT_MODE))
        Serial.println("# switching to Report mode failed - check the wiring");
}

void loop()
{
    radar.read();
    if (!radar.newData() || !radar.hasReportData())
        return; // no new Report frame

#if PLOTTER_OUTPUT
    Serial.print("target:"); Serial.print(radar.presence() ? 50 : 0);
    for (int g = 0; g < 16; g++)
    {
        Serial.print(",G"); Serial.print(g); Serial.print(':');
        Serial.print(energyDb(radar.energyAtGate(g)), 1);
    }
    Serial.println();
#else
    if (millis() - lastPrint < PRINT_INTERVAL_MS)
        return;
    lastPrint = millis();
    Serial.println();
    Serial.print(radar.presence() ? "Someone" : "No one");
    Serial.print(", distance: "); Serial.print(radar.distance()); Serial.println(" cm");
    for (int g = 0; g < 16; g++)
    {
        float db = energyDb(radar.energyAtGate(g));
        if (g < 10) Serial.print(' ');
        Serial.print(g); Serial.print(" |");
        int n = (int)(db / BAR_DB_PER_CHAR);
        for (int i = 0; i < n; i++) Serial.print('#');
        Serial.print(' '); Serial.print(db, 1); Serial.println(" dB");
    }
#endif
}
