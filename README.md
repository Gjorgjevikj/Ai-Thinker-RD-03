# Ai-Thinker-RD-03

[![CI](https://github.com/Gjorgjevikj/Ai-Thinker-RD-03/actions/workflows/ci.yml/badge.svg)](https://github.com/Gjorgjevikj/Ai-Thinker-RD-03/actions/workflows/ci.yml)

An Arduino library for the **Ai-Thinker Rd-03**, a 24 GHz human presence radar module. It is made for and tested on the **ESP32-S3** and the **ESP32**.

The Rd-03 is an FMCW (Frequency Modulated Continuous Wave) radar. Unlike a PIR sensor, it detects not only people who move but also people who sit or stand still, and it reports how far away they are. Its range is divided into 16 distance gates of 70 cm, and each gate has its own thresholds.

The library covers both sides of the serial protocol:

- **Reading** in all three output modes of the radar: presence and distance (Normal mode), also the energy of every gate (Report mode), and the complete range-Doppler map (Debug mode).
- **Configuring:** detection range, disappear delay, trigger and hold threshold of every gate, automatic threshold generation, system mode, and saving the parameters so that they survive a power-off.

The [`radar_web`](#web-interface) example does both in the browser: it shows the live data and changes the settings on a web page hosted on the ESP32 itself.

![Web interface of the radar_web example](extras/rd03web.png)

### A bit of history

Version 0.7 (2024) was written from the manufacturer documents, some of them in Chinese, with Google Translate. Version 1.0 is a complete rewrite with the reading design of the [HLK_LD2410](https://github.com/Gjorgjevikj/HLK_LD2410) library 1.1.0, a new API, examples and automated tests. Every example was run on a real Rd-03 (firmware v2.0.2) connected to an ESP32-S3, and the behaviours that the documents do not describe were measured on it: saving the parameters, the automatic threshold, the timing of the answers.

### Protocol documents

- [Rd-03 documents](https://docs.ai-thinker.com/en/rd-03) (Ai-Thinker): specification and the serial communication protocol V1.0.1

The library is for the Rd-03 (protocol version 2). The Rd-03 V2, Rd-03D and Rd-03E use other protocols.

*I am a hobbyist. I have no affiliation with any manufacturer developing or selling radar modules.*

<a name="contents"></a>
## Contents

- [What is new in 1.0.0](#whats-new)
- [Installation](#installation)
- [Wiring](#wiring)
- [Quick start](#quick-start)
- [How it works](#how-it-works)
- [API summary](#api-summary)
- [Tests](#tests)
- [History of changes](#history-of-changes)
- [License](#license)

<a name="whats-new"></a>
## What is new in 1.0.0

Version 1.0.0 is a **complete rewrite**. The API of 0.7.0 is removed, so sketches written for it have to be changed.

- **Reading:** the received bytes are collected in a circular buffer, and every frame is checked completely before it is used. A damaged frame is dropped and the search goes on from its next byte. The parser does not depend on the mode: it recognises the text lines of Normal mode, the Report frames and the RDMaps of Debug mode, each with its own buffer.
- **New API**, in the style of HLK_LD2410: `begin(Stream&)`, `read()`, `newData()`, `dataType()`, `presence()`, `distance()`, `energyAtGate()`, `doppler()`, `dopplerTable()`, a setter and a getter for every parameter, `reqParameters()`, `setSystemMode()`.
- **Saving the parameters:** `saveParameters()` and `setPersistent()`, based on tests on the module with power cycles. See [Saving the parameters](#saving).
- **Automatic threshold generation** (`startAutoThreshold()`, `reqAutoThresholdProgress()`), with what was found out about it on the module. See [Automatic threshold](#auto-threshold).
- **Also new:** firmware version and serial number (undocumented commands), dB conversion of the thresholds, a run-time logger, low-level functions for measuring tools, version macros.
- **Timing:** measured with the `ack_timing` example. The default ACK timeout is **300 ms**, because some answers take up to 189 ms. No pause between the commands is needed.
- **Examples and tests:** 10 examples for the ESP32-S3, among them a serial menu and a web interface; 59 automated tests on a PC with a simulated radar.

<a name="installation"></a>
## Installation

The library needs the [ESP32 board package](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html) and no other libraries. Only the `radar_web` example needs two more, see [Examples](#examples).

**Arduino IDE, Library Manager:** open *Tools > Manage Libraries...*, search for `Ai-Thinker-RD-03` and click *Install*. An installed older version is updated there too (*Update*). If it is not listed, use the ZIP file.

**Arduino IDE, ZIP file:** on the GitHub page choose *Code > Download ZIP*, then in the IDE *Sketch > Include Library > Add .ZIP Library...*

**Git:** clone it into the `libraries` folder of your sketchbook:

```
git clone https://github.com/Gjorgjevikj/Ai-Thinker-RD-03.git
```

**PlatformIO:** add it to `platformio.ini`:

```
lib_deps = https://github.com/Gjorgjevikj/Ai-Thinker-RD-03.git
```

After the installation the examples are in *File > Examples > Ai-Thinker-RD-03*.

<a name="wiring"></a>
## Wiring

The Rd-03 has 5 pins. TX and RX are crossed: the TX of the radar (`OT1`) goes to the RX pin of the ESP32 and the other way around. The examples use `Serial1` on these pins of the ESP32-S3-DevKitC-1:

| Rd-03 | ESP32-S3 | Note |
|---|---|---|
| OT1 (TX) | GPIO 18 (`RADAR_RX_PIN`) | data from the radar |
| RX | GPIO 17 (`RADAR_TX_PIN`) | commands to the radar |
| 3.3V | 3.3V | **3.3 V only** |
| GND | GND | |
| OT2 | any input pin, optional | high while someone is detected |

Any free pins can be used, also on the other ESP32 variants: change `RADAR_RX_PIN` and `RADAR_TX_PIN` at the top of the example.

The UART runs at **115200 baud, 8N1**; the Rd-03 has no command to change it. For Debug mode give the UART a large receive buffer, **before** `Serial1.begin()`:

```cpp
Serial1.setRxBufferSize(4096);
Serial1.begin(115200, SERIAL_8N1, 18, 17);
```

<a name="quick-start"></a>
## Quick start

This sketch prints when someone arrives or leaves, and the distance while someone is there (the `basic_presence` example):

```cpp
#include <Ai-Thinker-RD-03.h>

#define RADAR_RX_PIN 18 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 17 // ESP32 pin connected to the radar RX

AiThinker_RD_03 radar;
int lastPresence = -1;

void setup()
{
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(Serial1);
    delay(500);
    if (!radar.setSystemMode(AiThinker_RD_03::NORMAL_MODE)) // the factory default, set it in case it was changed
        Serial.println("The radar does not answer, check the wiring");
}

void loop()
{
    radar.read(); // call it often, it never blocks

    if (radar.newData() && (int)radar.presence() != lastPresence) // about 10 readings per second
    {
        lastPresence = radar.presence();
        Serial.printf("%s, distance %u cm\n", lastPresence ? "Someone is there" : "No one is there", radar.distance());
    }
}
```

Open the serial monitor at 115200 baud and move in front of the radar. If nothing is printed, check that TX and RX are crossed. The `radar_menu` example checks the connection and what the module supports.

### Report mode: the energy of every gate

In Report mode the radar also reports the energy in each of the 16 gates. This is the mode for choosing the thresholds:

```cpp
#include <Ai-Thinker-RD-03.h>

AiThinker_RD_03 radar;

void setup()
{
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, 18, 17);
    radar.begin(Serial1);
    delay(500);
    if (!radar.setSystemMode(AiThinker_RD_03::REPORT_MODE))
        Serial.println("The radar does not answer");
}

void loop()
{
    radar.read();
    if (!radar.newData() || !radar.hasReportData())
        return;

    Serial.printf("%lu %d %u", radar.dataMillis(), radar.presence(), radar.distance());
    for (int gate = 0; gate < radar.reportGates(); gate++)
        Serial.printf(" %.1f", AiThinker_RD_03::linearTodB(radar.energyAtGate(gate))); // in dB
    Serial.println();
}
```

### Changing and saving the settings

```cpp
#include <Ai-Thinker-RD-03.h>

AiThinker_RD_03 radar;

void setup()
{
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, 18, 17);
    radar.begin(Serial1);
    delay(500);

    if (!radar.enableConfigMode()) // one session for all the commands
    {
        Serial.println("The radar does not answer");
        return;
    }
    bool ok = radar.setMaxGate(8);                                                  // up to 8 x 70 cm = 6.3 m
    ok = radar.setDisappearDelay(10) && ok;                                         // "no one" after 10 s
    ok = radar.setTriggerThreshold(3, AiThinker_RD_03::dBToLinear(33.0)) && ok;    // gate 3
    ok = radar.saveParameters() && ok;                                              // keep them after power-off

    AiThinker_RD_03::RadarParameters p = {};
    ok = radar.reqParameters(p) && ok;                                              // read back
    radar.disableConfigMode();                                                      // the radar detects again

    Serial.printf("%s: gates %lu..%lu, delay %lu s\n", ok ? "OK" : "FAILED",
        (unsigned long)p.minGate, (unsigned long)p.maxGate, (unsigned long)p.disappearDelay);
}

void loop()
{
}
```

Without `saveParameters()` the radar forgets the changes when it is powered off. Saving writes its flash memory, so do not save at every start.

<a name="examples"></a>
### Examples

All the examples are made for the ESP32-S3 (radar on GPIO 18 / 17) and compile for the ESP32 too. Start with `radar_menu` if you have a new module, or with `radar_web` if you prefer a graphical interface.

| Example | What it does |
|---|---|
| `basic_presence` | Prints when someone arrives or leaves, and the distance (Normal mode) |
| `report_mode_gate_energy` | A text bar graph of the energy in every gate in dB on the serial monitor, or lines for the Serial Plotter (Report mode) |
| `debug_rdmap_dump` | Prints the range-Doppler maps (Debug mode), as CSV or binary; `rdmap_viewer.py` shows them as a picture on the PC |
| `radar_menu` | Menu on the serial monitor for reading and configuring the radar. Checks which commands the module supports and offers only those. Prints every library call with its result and time |
| `radar_web` | [Web interface](#web-interface) hosted on the ESP32: live data, heat map, settings and raw bytes. Needs two more libraries |
| `configure_and_persist` | Changes parameters and verifies them. By default it writes the original values back; with `SAVE_TO_FLASH 1` it keeps and saves the new ones |
| `auto_threshold` | Automatic threshold generation, with the thresholds before and after; can restore the old ones or save the new ones |
| `ack_timing` | Measures how fast your module answers and suggests values for the timing |
| `persistence_check` | Test: are the parameters kept after a power cycle |
| `soak_test` | Test: counts lost and bad data over a longer time, in all three modes |

<a name="web-interface"></a>
### Web interface

The `radar_web` example turns the ESP32 into a small web server. Its page (shown at the top of this page) shows what the radar is reporting and configures the module, on a computer or on a phone:

- **Distance gates:** in Report mode the bars are the energy in every gate, on a dB scale. Each gate has two handles, the trigger threshold (solid) and the hold threshold (dashed). Drag them or type the values, then press *Apply*. Only the changed thresholds are sent, and the page shows what the radar has stored.
- **Range-Doppler map** in Debug mode: the strength of the reflections at each gate (across) and Doppler bin (up), with the strongest point marked:

  ![Range-Doppler map in the radar_web example](extras/rd03map.png)

- **Graph** of the presence, the distance and the strongest energy of the last minutes.
- **Settings** on the right: system mode, detection range and disappear delay, frame counts, automatic threshold (with a countdown, progress, *Stop* and *Restore previous*), saving the parameters, module information.
- **Raw data** window at the bottom: every byte from and to the radar, one frame or text line per row. It can be minimized or turned off.

To use it:

1. Install the libraries **ESP Async WebServer** and **Async TCP**, both by ESP32Async, with the Library Manager.
2. Enter the name and the password of your Wi-Fi network at the top of the sketch. If you leave the name empty, the ESP32 starts its own network `RD03-Radar`.
3. Upload the sketch and open `http://rd03.local`, or the address printed on the serial monitor. On its own network the address is `http://192.168.4.1`.

As delivered, the page has no login and the own network has no password, so anyone nearby can change the settings of the radar. Set `PAGE_USER` and `PAGE_PASSWORD`, and `AP_PASSWORD` for the own network, to prevent that.

<a name="how-it-works"></a>
## How it works

### System modes

The radar sends its output in one of three modes, chosen with `setSystemMode()`. The rates were measured on the module:

| Mode | What the radar sends | Rate | Getters |
|---|---|---|---|
| `NORMAL_MODE` (factory default) | text lines `ON`, `Range 120`, `OFF` | about 9.5 per second | `presence()`, `distance()` |
| `REPORT_MODE` | 45-byte frames: presence, distance, energy of the 16 gates | about 9.3 per second | also `energyAtGate()`, `reportGates()` |
| `DEBUG_MODE` | 1288-byte RDMaps: 20 Doppler bins x 16 gates | 4.7 per second, about 6 KB/s | `doppler()`, `dopplerTable()` |

The radar cannot be asked which mode it is in: `dataType()` tells what the last data was (`NORMAL_DATA`, `REPORT_DATA` or `DEBUG_DATA`). In Normal mode the `ON` line only sets the presence; the following `Range` line (or an `OFF` line) completes the data.

### Reading

`read()` takes the bytes that have arrived into a circular buffer (2048 bytes, so that an RDMap fits), finds the frames and lines there and returns immediately. Every frame is checked: header, length, footer, and for an RDMap the trailer at its end. A damaged frame is dropped and the search goes on from its next byte, so a valid frame behind it is not lost. The last data and the last ACK frame have separate buffers, so the getters keep returning the last data while a configuration command runs.

`newData()` returns `true` once for every new data (once for several, if more came in since the last call), so call it after `read()`. `dataMillis()` is the `millis()` at which the last data was completed. Do not use the return value of `read()` to detect data: a frame can also be completed from bytes taken earlier.

In Debug mode the radar sends about 6 KB per second. Call `read()` often and give the UART a receive buffer of 4096 bytes, otherwise RDMaps are lost: they are recognised and dropped, nothing else breaks.

If you do not need Debug mode, the build flag `RD03_DEBUG_FRAMES=0` leaves out the RDMap buffer and makes the ring 128 bytes (about 0.3 KB in total). The ring size can also be set with `RD03_RING_SIZE` (a power of 2). Build flags must be the same for the sketch and the library, see [Log messages](#log-messages).

### Distance gates and thresholds

The range is divided into 16 gates of 70 cm, numbered 0 to 15: gate 3 covers 2.1 m to 2.8 m. The radar detects only between the minimum and the maximum gate (`setMinGate()`, `setMaxGate()`).

Each gate has two thresholds:

- the **trigger threshold**: someone is detected when the energy of a gate rises above it,
- the **hold threshold**: the detection is kept while the energy stays above it.

A lower value is more sensitive. The thresholds are linear values, the square of the modulus as the protocol calls it; `dBToLinear()` and `linearTodB()` convert them: 10 dB = 10, 30 dB = 1000, 48.2 dB = 65535. After the last detection the radar waits for the disappear delay (`setDisappearDelay()`, in seconds) before it reports that no one is there.

The values on the tested module, as delivered:

| Gate | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Trigger | 60000 | 30000 | 3000 | 2000 | 500 | 400 | 400 | 300 | 300 | 300 | 300 | 250 | 250 | 200 | 200 | 200 |
| Hold | 40000 | 20000 | 400 | 300 | 300 | 200 | 200 | 150 | 150 | 100 | 100 | 100 | 100 | 100 | 100 | 100 |

Minimum gate 0, maximum gate 12, disappear delay 60 s, frames to detect 1, frames to disappear 10.

### Command mode

The radar accepts commands only in command mode, and it does not detect while it is in it. It answers every command with an acknowledgement (ACK) frame.

The configuration functions do this for you: they enter command mode, send the command, wait for the ACK and leave. To send several commands, call `enableConfigMode()` before and `disableConfigMode()` after them, as in the example above. That is faster: reading all 37 parameters with `reqParameters()` takes about 260 ms.

These functions **block** until the ACK arrives or the timeout expires. Entering command mode is tried up to 3 times. In Debug mode the ACK comes only after the RDMap that is being sent; the library goes on reading the maps while it waits.

<a name="saving"></a>
### Saving the parameters

The protocol document mentions a "power-off save", with an extra pair (`0x002F`, `0x64`) appended to the set parameter command, but does not explain it. Tested on the module with power cycles (firmware v2.0.2):

- A **plain write is lost** when the radar is powered off.
- A write **with the pair saves all the current parameters**, also those written plainly before it.
- After such a write, the radar also saves every later write, until it is powered off.
- Parameter `0x002F` is also the **hold threshold of gate 15**, so every save sets it to 100.

So the library offers two ways:

- `saveParameters()` saves everything once: it writes the maximum gate back with the pair. Make your changes, check them, then call it once.
- `setPersistent(true)` appends the pair to every following write.

Saving writes the flash memory of the radar, so do not do it in every `setup()`.

<a name="auto-threshold"></a>
### Automatic threshold

`startAutoThreshold(trigger x 10, hold x 10)` makes the radar measure the empty area and set every threshold to a factor times what it measured, for example `startAutoThreshold(40, 15)` for the factors 4.0 and 1.5. What was found out on the module (firmware v2.0.2):

- The generation **advances only while its progress is queried** with `reqAutoThresholdProgress()`: about 1 % per 3 queries, nothing at all without queries. Query continuously, about 300 times; with a query every 50 ms it is finished in about 31 s.
- The thresholds change only at 100 %. Values above 65535 are limited to 65535.
- With the factors 4.0 and 1.5 the trigger thresholds came out about 2.67 times the hold thresholds.
- It was not tested whether the result is kept after a power-off without `saveParameters()`; save it to be sure.

Keep the area in front of the radar empty during the generation. The `auto_threshold` example keeps the old thresholds, so it can restore them.

<a name="timing"></a>
### Timing

Two settings control the timing of the commands:

- `setFrameTimeOut()`: how long to wait for an ACK, **300 ms** by default
- `setInterCommandDelay()`: the shortest pause between two commands, 0 by default

The `ack_timing` example measures both on your module. The results on the tested module are in [`rd03.out.txt`](https://github.com/Gjorgjevikj/Ai-Thinker-RD-03/blob/main/examples/ack_timing/rd03.out.txt):

| Situation | ACK delay |
|---|---|
| Most commands | about 6 ms |
| Entering command mode while the radar sends RDMaps (Debug mode) | up to 117 ms |
| Progress of the automatic threshold | 32 to 189 ms |

So no pause between the commands is needed, and the timeout of 300 ms covers the slowest answers with a margin. A radar that does not answer at all costs 3 x 300 ms in `enableConfigMode()`. A 30-minute `soak_test` in all three modes lost no data and had no failed command.

<a name="log-messages"></a>
### Log messages

The library prints errors and warnings to `Serial`. Change it with `setLogger()`:

```cpp
radar.setLogger(&Serial2, AiThinker_RD_03::LOG_WARN); // to another port
radar.setLogger(nullptr);                             // off
```

More detailed messages, such as a hex dump of all the frames, have to be compiled in with the build flag `RD03_LOG_LEVEL` (default 2), for example `-DRD03_LOG_LEVEL=7`:

- arduino-cli: `--build-property "compiler.cpp.extra_flags=-DRD03_LOG_LEVEL=7"`
- PlatformIO: `build_flags = -DRD03_LOG_LEVEL=7`

The levels are described at the beginning of [Ai-Thinker-RD-03.h](https://github.com/Gjorgjevikj/Ai-Thinker-RD-03/blob/main/src/Ai-Thinker-RD-03.h).

<a name="limitations"></a>
### Limitations

- Tested on the ESP32-S3 and the ESP32 only. The code does not depend on them, but it needs a little endian processor.
- The configuration functions block, up to the timeout per command.
- Only the gate numbers are range checked; other values are sent as they are.
- The firmware version (`0x0000`), the serial number (`0x0011`) and the frame counts (parameters `0x0002`, `0x0003`) are not in the protocol document. They answer on firmware v2.0.2, and `radar_menu` checks whether your module supports them.

<a name="api-summary"></a>
## API summary

All the types and constants belong to the class, for example `AiThinker_RD_03::REPORT_MODE`. The full description of every function is in [Ai-Thinker-RD-03.h](https://github.com/Gjorgjevikj/Ai-Thinker-RD-03/blob/main/src/Ai-Thinker-RD-03.h) and in the Doxygen documentation in the `docs` folder (open `docs/index.html`).

### Setup and reading

| Function | Description |
|---|---|
| `bool begin(Stream& uart)` | Connects the object to an already started UART (115200 8N1). Sends nothing, always returns `true` |
| `int read()` | Processes the received bytes, returns the number taken from the UART. Call it often |
| `bool newData()` | `true` once for every new data since the last call (call it after `read()`) |
| `DataType dataType()` | Kind of the last data: `NORMAL_DATA`, `REPORT_DATA`, `DEBUG_DATA`, or `NO_DATA` before the first |
| `bool hasTargetData()` | The last data is a Normal-mode line or a Report frame |
| `bool hasReportData()` | The last data is a Report frame |
| `bool hasMapData()` | The last data is an RDMap |
| `unsigned long dataMillis()` | `millis()` when the last data was completed, 0 before the first |
| `unsigned long ackMillis()` | `millis()` when the last ACK frame was received, 0 before the first |

### Data

| Function | Description |
|---|---|
| `bool presence()` | Someone is detected (Normal and Report mode) |
| `uint16_t distance()` | Distance in cm (Normal and Report mode), 0 if no one is there |
| `uint16_t energyAtGate(int gate)` | Energy of a gate, linear (Report mode) |
| `int reportGates()` | Number of gates in the last Report frame (16) |
| `uint32_t doppler(int d, int gate)` | One value of the RDMap: Doppler bin 0 to 19, gate 0 to 15 (Debug mode) |
| `const uint32_t* dopplerTable()` | The whole RDMap, 20 x 16 values row by row, `nullptr` if the last data is not an RDMap |
| `GATES`, `DOPPLER_BINS`, `GATE_CM` | 16 gates, 20 Doppler bins, 70 cm per gate |

### Configuration

The functions that return `bool` return `true` if the radar confirmed the command.

| Function | Description |
|---|---|
| `bool enableConfigMode(uint8_t attempts = 3)` | Enters command mode |
| `bool disableConfigMode()` | Leaves it, the radar detects and sends data again |
| `bool isInConfigMode()` | In command mode, as far as the library knows |
| `bool setSystemMode(SystemMode mode)` | `NORMAL_MODE`, `REPORT_MODE` or `DEBUG_MODE` |
| `bool reqParameters(RadarParameters& p)` | Reads all the parameters; `p` is not changed if it fails |
| `bool setMinGate(uint8_t gate)`, `bool setMaxGate(uint8_t gate)` | Detection range, gates 0 to 15 |
| `bool setDisappearDelay(uint16_t seconds)` | Delay before "no one", 0 to 65535 s |
| `bool setMinFramesForDetection(uint32_t frames)`, `bool setMinFramesForDisappear(uint32_t frames)` | Frame counts (undocumented) |
| `bool setTriggerThreshold(uint8_t gate, uint32_t value)`, `bool setHoldThreshold(uint8_t gate, uint32_t value)` | Thresholds of a gate, linear |
| `bool reqTriggerThreshold(uint8_t gate, uint32_t& value)`, `bool reqHoldThreshold(uint8_t gate, uint32_t& value)` | Read them |
| `bool reqParameter(uint16_t word, uint32_t& value)`, `bool setParameter(uint16_t word, uint32_t value)` | Any parameter by its word (`ParameterWord`) |
| `bool saveParameters()` | Saves all the current parameters, see [Saving the parameters](#saving) |
| `void setPersistent(bool on)`, `bool persistent()` | Save with every write, default off |
| `bool startAutoThreshold(uint16_t trigger10, uint16_t hold10)` | Starts the automatic threshold generation, factors x 10 (10 to 200) |
| `bool reqAutoThresholdProgress(uint16_t& percent)` | Its progress, 0 to 100; query it continuously |
| `static uint32_t dBToLinear(float dB)`, `static float linearTodB(uint32_t value)` | Convert the thresholds and energies |

### Module

| Function | Description |
|---|---|
| `bool reqFirmwareVersion(char* out, size_t size)` | Firmware version, e.g. `v2.0.2` (undocumented) |
| `bool reqSerialNumber(char* out, size_t size)` | Serial number, `FFFFFFFF` if not set (undocumented) |
| `uint16_t protocolVersion()` | Protocol version (2), known after entering command mode |
| `uint16_t commandBufferSize()` | Command buffer of the radar (32 bytes), known after entering command mode |

### Library settings

| Function | Description |
|---|---|
| `void setFrameTimeOut(unsigned long ms)`, `unsigned long getFrameTimeOut()` | Time to wait for an ACK, default 300 ms |
| `void setInterCommandDelay(unsigned long ms)`, `unsigned long getInterCommandDelay()` | Shortest pause between two commands, default 0 |
| `void setLogger(Print* out, LogLevel level = LOG_WARN)` | Where the log messages go, `nullptr` turns them off |
| `Print* logger()`, `LogLevel logLevelSet()` | Return them |
| `AI_THINKER_RD_03_VERSION` | The version of the library as text, `"1.0.0"`; also `_MAJOR`, `_MINOR`, `_PATCH` as numbers |

### Debugging and low level

| Function | Description |
|---|---|
| `void dumpFrame(Print& out)` | Prints the bytes of the last data in hexadecimal (of an RDMap the first 32), `[]` before the first |
| `void dumpAckFrame(Print& out)` | Prints the bytes of the last ACK frame in hexadecimal, `[]` before the first |
| `void sendRaw(const uint8_t* frame, int size)` | Sends a complete command frame as it is: no command mode, no wait for the ACK (for measuring tools, see `ack_timing`) |
| `uint16_t lastAckReply()` | Reply word of the last ACK (command word \| `0x0100`), 0 before the first |
| `uint16_t lastAckStatus()` | Status of the last ACK: 0 success, 1 failure |

<a name="tests"></a>
## Tests

The `test` folder has 59 automated tests that run on a PC with a simulated radar, which answers with the ACKs recorded from the real module and saves the parameters the way the module does. Run them with `make -C test` (g++ is needed). They run in three builds: the default one, with all the log messages compiled in, and without the RDMap buffer (46 tests). The CI runs them and compiles all the examples for the ESP32-S3 and the ESP32 at every push.

On the hardware, all the examples were run on an Rd-03 with firmware v2.0.2 and an ESP32-S3, except `persistence_check` (the same behaviour was tested with a separate sketch) and `radar_web`, which was tested in the browser against a simulated radar.

<a name="history-of-changes"></a>
## History of changes

| Version | Date | Changes |
|---|---|---|
| 1.0.0 | 16.12.2026 | **Complete rewrite**, see [What is new in 1.0.0](#whats-new). Reading through a circular buffer with a mode-independent parser for the Normal-mode lines, Report frames and RDMaps, each with its own buffer. New API (the old names are removed): `begin(Stream&)`, `newData()`, `dataType()`, `dataMillis()`, `ackMillis()`, `presence()`, `distance()`, `energyAtGate()`, `doppler()`, `dopplerTable()`; one path for all the commands with a check of the ACK; a setter and a getter for every parameter, `reqParameters()`, `setSystemMode()`, `saveParameters()`, `setPersistent()`, automatic threshold generation, firmware version and serial number, dB conversion; `setLogger()`, `sendRaw()`, `lastAckReply()`, `lastAckStatus()`, `dumpFrame()`, `dumpAckFrame()`; version macros, build flags `RD03_RING_SIZE`, `RD03_DEBUG_FRAMES` and `RD03_LOG_LEVEL`. Default ACK timeout 300 ms, measured with `ack_timing`. 10 examples for the ESP32-S3, among them `radar_menu` and the web interface `radar_web`; 59 host tests and a CI |
| 0.7.0 | 09.02.2024 | First version |

<a name="license"></a>
## License

Released under the [GNU General Public License v3.0](https://www.gnu.org/licenses/gpl-3.0.html), see the [LICENSE](https://github.com/Gjorgjevikj/Ai-Thinker-RD-03/blob/main/LICENSE) file.

This library is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
