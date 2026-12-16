/**
  @file
  Ai-Thinker-RD-03 library v 1.0.0
  Name: Ai-Thinker-RD-03
  Purpose: Arduino library for the Ai-Thinker Rd-03 24 GHz FMCW radar sensor

  @author Dejan Gjorgjevikj
  @version 1.0.0, 16.12.2026

  The Rd-03 is a 24 GHz Frequency Modulated Continuous Wave radar for human presence detection. Its range is divided
  into 16 distance gates of 70 cm; for every gate a trigger threshold and a hold threshold can be configured.

  Supported module: the original Ai-Thinker Rd-03 (protocol version 2, tested with firmware v2.0.2).
  The Rd-03D, Rd-03E and Rd-03 V2 are different modules with similar names: they speak other protocols
  and are NOT supported by this library at this time.

  The library talks to the sensor over a UART (any Stream, 115200 8N1) using the serial protocol V1.0.1 of the sensor.
  The sensor sends its output in one of three system modes:
    - Normal mode (factory default): text lines "ON", "OFF" and "Range <cm>", about 9.5 per second
    - Report mode: binary frames with the presence, the distance and the energy of each of the 16 gates (9.3 / s)
    - Debug mode: binary RDMap frames (1288 bytes) with 20 Doppler x 16 gate values, 4.7 per second
  The configuration commands are sent in command mode and each is answered with an ACK frame: detection gates,
  disappear delay, frame counts, trigger / hold threshold per gate, automatic threshold generation, system mode.

  The received bytes are collected in a circular buffer (RD03_RING_SIZE) and every frame is checked there completely
  (header, length, footer / trailer, the text of a line) before it is used. A damaged frame is dropped and the search
  continues from its next byte, so no valid frame behind it is lost. The parser does not depend on the mode, so the
  bytes that still arrive in the old mode after a mode change are handled. Each kind of frame has its own buffer (the
  last Report frame, the last RDMap frame, the last ACK frame), aligned to 4 bytes.

Usage:
    @code{.cpp}
    AiThinker_RD_03 radar;
    Serial1.setRxBufferSize(4096);                         // ESP32: room for the RDMap stream of Debug mode
    Serial1.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);     // the radar UART (115200 8N1)
    radar.begin(Serial1);
    @endcode
  - call radar.read() often in loop(); it processes all received bytes and never blocks
  - newData() tells when new data has arrived; presence(), distance() work in Normal and Report mode,
    energyAtGate(g) in Report mode, doppler(d, g) / dopplerTable() in Debug mode; dataType() tells which
  - the configuration functions (set...(), req...(), startAutoThreshold()) enter the command mode by themselves and
    leave it afterwards; for several commands in one session call enableConfigMode() before and disableConfigMode()
    after them. They block until the ACK frame arrives or the frame timeout expires (setFrameTimeOut(), default 300 ms)
  - the thresholds are linear values (the square of the modulus); dBToLinear() / linearTodB() convert them
  - logging: setLogger(&Serial, AiThinker_RD_03::LOG_WARN) - see "Logging" below
  - see the examples folder for complete sketches (made for the ESP32-S3)

Known limitations:
  - little endian targets only (all common Arduino platforms): the frames are mapped onto packed structs
  - the configuration functions block: up to the frame timeout per command (3 x for entering the command mode)
  - while in command mode the sensor does not detect; the getters go on returning the last data
    (check millis() - dataMillis() for its age)
  - in Debug mode the sensor sends about 6 KB per second (4.7 RDMaps of 1288 bytes, measured): call read() often
    and give the UART a large receive buffer, otherwise RDMap frames are lost (they are recognised and dropped,
    nothing else breaks)
  - the system mode cannot be read from the sensor, dataType() tells what it sends
  - parameter values are checked only where a wrong value would change another parameter (gate numbers)
  - parameters are lost at power-off unless a write with the "ABD" pair saves them (tested on firmware v2.0.2):
    use saveParameters() or setPersistent(); saving always sets the hold threshold of gate 15 to 100
  - undocumented commands (they answered on firmware v2.0.2, they are not in the protocol document):
    reqFirmwareVersion() (0x0000), reqSerialNumber() (0x0011), the parameters 0x0002 / 0x0003 (frame counts)
  - for the Rd-03 only (protocol version 2, 32-byte command buffer); the Rd-03 V2, Rd-03D and Rd-03E use other protocols
  - library.properties lists esp32 only: the code is portable, but it has been tested on ESP32-S3 / ESP32 only

Resources:
  The code in this library was developed from scratch based on the manufacturer documents:
  Rd-03 serial communication protocol V1.0.1 (2024.11.28) and the Rd-03 specification,
  https://docs.ai-thinker.com/en/rd-03

History of changes:
    09.02.2024 - v0.7.0 initial
    16.12.2026 - v1.0.0 rewritten with the reading design of HLK_LD2410 1.1.0, new API (the old names are removed):
                        - frames are read in blocks through a circular buffer and checked completely before use;
                          Normal-mode text lines are parsed; separate buffers for Report, RDMap and ACK frames
                        - begin(Stream&); newData(), dataMillis(), ackMillis(), dataType(), presence(), distance(),
                          energyAtGate(), doppler(), dopplerTable()
                        - one path for all commands with an ACK length check; reqParameter() / setParameter() with a
                          result flag, reqParameters(p), setter per parameter, dB helpers, saveParameters(), setPersistent(),
                          automatic threshold generation (0x0009 / 0x000A), reqFirmwareVersion(), reqSerialNumber()
                        - setLogger(), sendRaw(), lastAckReply(), lastAckStatus(), dumpFrame(), dumpAckFrame()
                        - version macros, build flags RD03_RING_SIZE and RD03_DEBUG_FRAMES

License:
  @copyright Copyright (C) 2024-2026 Dejan Gjorgjevikj.
  Released under the GNU General Public License v3.0 (GPL-3.0),
  see the LICENSE file and https://www.gnu.org/licenses/gpl-3.0.html for the full license.
  This library is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
  the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.

https://github.com/Gjorgjevikj/Ai-Thinker-RD-03.git
*/

#pragma once

#ifndef _AI_THINKER_RD_03_H
#define _AI_THINKER_RD_03_H
#include <Arduino.h>

#define AI_THINKER_RD_03_VERSION "1.0.0" ///< the version of the library as text
#define AI_THINKER_RD_03_VERSION_MAJOR 1
#define AI_THINKER_RD_03_VERSION_MINOR 0
#define AI_THINKER_RD_03_VERSION_PATCH 0

// Logging
// The library logs through a Print object set at run time with setLogger() (Serial, Serial2, a display, a buffer...)
// using print() only, so it works on every platform. Two settings:
//
//   RD03_LOG_LEVEL (build flag)  the most detail compiled in (messages above it cost no flash):
//                                0 none, 1 errors, 2 + warnings (default), 4 + info, 6 + debug, 7 + frame dumps, 8 + verbose
//                                (if not set, _LOG_LEVEL is used when it is defined, as in HLK_LD2410)
//   setLogger(&out, level)       where the messages go and how much of the compiled-in detail is printed (run time)
//
//   RD03_DEBUG_STREAM            the default destination on ESP32 / ESP8266 (default Serial); on other platforms
//                                logging is off until setLogger() is called
//
// Build flags must be the same for the sketch and for the library source (Ai-Thinker-RD-03.cpp), so set them as
// build flags, e.g. arduino-cli: --build-property "compiler.cpp.extra_flags=-DRD03_LOG_LEVEL=7"
//                   PlatformIO:  build_flags = -DRD03_LOG_LEVEL=7
#ifndef RD03_LOG_LEVEL
#ifdef _LOG_LEVEL
#define RD03_LOG_LEVEL _LOG_LEVEL
#else
#define RD03_LOG_LEVEL 2
#endif
#endif
#ifndef RD03_DEBUG_STREAM
#define RD03_DEBUG_STREAM Serial
#endif

// the messages are string literals; F() keeps them in flash on AVR (no cost on the other platforms)
#if RD03_LOG_LEVEL >= 1
#define RD03_LOG_ERROR(msg) logMsg(LOG_ERROR, F(msg))
#else
#define RD03_LOG_ERROR(msg) { }
#endif
#if RD03_LOG_LEVEL >= 2
#define RD03_LOG_WARN(msg) logMsg(LOG_WARN, F(msg))
#else
#define RD03_LOG_WARN(msg) { }
#endif
#if RD03_LOG_LEVEL >= 4
#define RD03_LOG_INFO(msg) logMsg(LOG_INFO, F(msg))
#else
#define RD03_LOG_INFO(msg) { }
#endif
#if RD03_LOG_LEVEL >= 6
#define RD03_LOG_DEBUG(msg) logMsg(LOG_DEBUG, F(msg))
#else
#define RD03_LOG_DEBUG(msg) { }
#endif
#if RD03_LOG_LEVEL >= 7
#define RD03_DUMP_FRAME(buf, len, pre, post) { if (logOut && logLevel >= LOG_FRAMES) dumpBytes(buf, len, pre, post, *logOut); }
#else
#define RD03_DUMP_FRAME(buf, len, pre, post) { }
#endif

// This library is made for little endian systems only!
// The radar protocol is little endian and the frames are mapped directly onto packed structs, so the CPU must be
// little endian too. GCC / Clang (all Arduino toolchains) report the byte order in __BYTE_ORDER__.
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "Ai-Thinker-RD-03: this library supports little endian systems only, and it is being compiled for a big endian system!"
#endif
#elif !defined(_MSC_VER) // all MSVC targets are little endian
#error "Ai-Thinker-RD-03: cannot determine the byte order of the target - this library supports little endian systems only."
#endif

// Receive buffers. Only Debug mode needs large buffers (an RDMap is 1288 bytes); see "Memory use and Debug mode"
// in the README.md.
//   RD03_DEBUG_FRAMES   1 (default): all three modes are received; RDMap buffer 1288 bytes + a ring of 2048 bytes,
//                          one radar object takes 3516 bytes. Needed only if Debug mode (RDMaps) is used.
//                       0: Normal and Report mode only, RDMaps are skipped; no RDMap buffer, a ring of 128 bytes,
//                          one radar object takes 308 bytes (about 3.2 KB less RAM).
//   RD03_RING_SIZE      the circular buffer for the received bytes: a power of 2, at least 128, and at least 2048
//                       when RDMaps are received. Against lost RDMaps a larger UART receive buffer helps, not this.
// These are build flags: set them for the whole build (arduino-cli --build-property, PlatformIO build_flags, or
// change the defaults below). Do NOT #define them in the sketch: the library source is compiled without that
// #define, the radar object would have a different size in the sketch and in the library, and memory is overwritten.
#ifndef RD03_DEBUG_FRAMES
#define RD03_DEBUG_FRAMES 1
#endif
#ifndef RD03_RING_SIZE
#if RD03_DEBUG_FRAMES
#define RD03_RING_SIZE 2048
#else
#define RD03_RING_SIZE 128
#endif
#endif

/// <summary>
/// The Rd-03 radar sensor, connected to a UART. One object per sensor, see begin() and read()
/// </summary>
class AiThinker_RD_03
{
public:
    /// <summary>
    /// Kind of the last received data (see dataType())
    /// </summary>
    enum DataType : uint8_t
    {
        NO_DATA     = 0, ///< nothing received yet (after begin())
        NORMAL_DATA = 1, ///< a text line of Normal mode ("OFF" or "Range <cm>"): presence() and distance()
        REPORT_DATA = 2, ///< a Report frame: presence(), distance() and energyAtGate()
        DEBUG_DATA  = 3  ///< an RDMap frame of Debug mode: doppler() and dopplerTable()
    };
    /// <summary>
    /// System mode of the sensor for setSystemMode() (protocol 2.3.7, the value of the system parameter 0x0000)
    /// </summary>
    enum SystemMode : uint32_t
    {
        DEBUG_MODE  = 0x0000, ///< RDMap frames (20 Doppler x 16 gates)
        REPORT_MODE = 0x0004, ///< Report frames: presence, distance and the energy of each gate
        NORMAL_MODE = 0x0064  ///< text lines "ON", "OFF", "Range <cm>" (factory default)
    };
    /// <summary>
    /// Command words (the ACK frame echoes the command word | 0x0100)
    /// </summary>
    enum RadarCommand : uint16_t
    {
        READ_FIRMWARE_VERSION = 0x0000, ///< read the firmware version (undocumented, answers on v2.0.2)
        SET_PARAMETER         = 0x0007, ///< set a parameter: 2-byte parameter word + 4-byte value
        READ_PARAMETER        = 0x0008, ///< read a parameter: 2-byte parameter word, answer 4-byte value
        START_AUTO_THRESHOLD  = 0x0009, ///< start the automatic threshold generation
        QUERY_AUTO_THRESHOLD  = 0x000A, ///< query the progress of the automatic threshold generation (percent)
        READ_SERIAL_NUMBER    = 0x0011, ///< read the serial number (undocumented, answers on v2.0.2)
        SET_SYSTEM_PARAMETER  = 0x0012, ///< set a system parameter (0x0000 = system mode)
        DISABLE_CONFIG_MODE   = 0x00FE, ///< close the command mode
        ENABLE_CONFIG_MODE    = 0x00FF  ///< open the command mode
    };
    /// <summary>
    /// Parameter words of the set / read parameter commands (protocol 2.3.3, Table 7)
    /// </summary>
    enum ParameterWord : uint16_t
    {
        MIN_GATE              = 0x0000, ///< minimum detection distance gate (0-15, 70 cm per gate)
        MAX_GATE              = 0x0001, ///< maximum detection distance gate (0-15)
        MIN_FRAMES_DETECT     = 0x0002, ///< frames needed for "someone" (undocumented, answers on v2.0.2)
        MIN_FRAMES_DISAPPEAR  = 0x0003, ///< frames needed for "no one" (undocumented, answers on v2.0.2)
        DISAPPEAR_DELAY       = 0x0004, ///< delay before "no one" in seconds (0-65535)
        TRIGGER_THRESHOLD     = 0x0010, ///< trigger threshold of gate 0; gate g is 0x0010 + g (linear, 0-(2^32)-1)
        HOLD_THRESHOLD        = 0x0020, ///< hold threshold of gate 0; gate g is 0x0020 + g (linear, 0-(2^32)-1)
        ABD                   = 0x002F  ///< the "ABD" word of the protocol's power-off save examples (= hold threshold of gate 15)
    };
    /// <summary>
    /// Log levels for setLogger() - only the levels compiled in (RD03_LOG_LEVEL build flag, default 2) can be printed
    /// </summary>
    enum LogLevel : uint8_t
    {
        LOG_OFF     = 0,  ///< nothing
        LOG_ERROR   = 1,  ///< errors
        LOG_WARN    = 2,  ///< also warnings
        LOG_INFO    = 4,  ///< also information
        LOG_DEBUG   = 6,  ///< also debug messages
        LOG_FRAMES  = 7,  ///< also hex dumps of the sent and received frames
        LOG_VERBOSE = 8   ///< everything
    };

    static const int GATES = 16;          ///< number of distance gates (70 cm each)
    static const int DOPPLER_BINS = 20;   ///< number of Doppler rows of an RDMap
    static const uint16_t GATE_CM = 70;   ///< length of a distance gate in cm

    // Frame markers in the order the bytes arrive - used by the frame parser
    static constexpr uint8_t ACK_HEAD[4] = { 0xFD, 0xFC, 0xFB, 0xFA }; ///< command and ACK frame header (also the RDMap trailer)
    static constexpr uint8_t ACK_FOOT[4] = { 0x04, 0x03, 0x02, 0x01 }; ///< command and ACK frame footer
    static constexpr uint8_t REP_HEAD[4] = { 0xF4, 0xF3, 0xF2, 0xF1 }; ///< Report frame header
    static constexpr uint8_t REP_FOOT[4] = { 0xF8, 0xF7, 0xF6, 0xF5 }; ///< Report frame footer
    static constexpr uint8_t MAP_HEAD[4] = { 0xAA, 0xBF, 0x10, 0x14 }; ///< RDMap frame header (Debug mode)

#pragma pack (1)
    // The structs below are mapped directly onto the frames as they are sent / received (packed, little endian).

    /// <summary>
    /// Command frame without a value (FD FC FB FA, length 2, command word, 04 03 02 01)
    /// </summary>
    struct REQframeCommand
    {
        uint8_t header[4];
        uint16_t ifDataLength;   // 02 00
        uint16_t commandWord;
        uint8_t trailer[4];
    };
    /// <summary>
    /// Command frame with a 2-byte value (length 4): open command mode, read parameter
    /// </summary>
    struct REQframeCommandWithValue
    {
        uint8_t header[4];
        uint16_t ifDataLength;   // 04 00
        uint16_t commandWord;
        uint16_t commandValue;
        uint8_t trailer[4];
    };
    /// <summary>
    /// Command frame with a parameter word and a 4-byte value (length 8): set parameter, set system parameter
    /// </summary>
    struct REQframeSetParameter
    {
        uint8_t header[4];
        uint16_t ifDataLength;   // 08 00
        uint16_t commandWord;
        uint16_t parameterWord;
        uint32_t value;
        uint8_t trailer[4];
    };
    /// <summary>
    /// Set parameter command frame with the "ABD" pair appended (length 14), protocol 2.3.3 "power-off save"
    /// </summary>
    struct REQframeSetParameterSaved
    {
        uint8_t header[4];
        uint16_t ifDataLength;   // 0E 00
        uint16_t commandWord;    // 07 00
        uint16_t parameterWord;
        uint32_t value;
        uint16_t abdWord;        // 2F 00
        uint32_t abdValue;       // 64 00 00 00
        uint8_t trailer[4];
    };
    /// <summary>
    /// Command frame of the automatic threshold generation (0x0009): two factors x 10 (length 6)
    /// </summary>
    struct REQframeAutoThreshold
    {
        uint8_t header[4];
        uint16_t ifDataLength;   // 06 00
        uint16_t commandWord;    // 09 00
        uint16_t triggerFactor;  // 10..200 (1.0 .. 20.0)
        uint16_t holdFactor;     // 10..200
        uint8_t trailer[4];
    };
    /// <summary>
    /// The start of an ACK frame: header, length, reply word (command | 0x0100) and status (0 success, 1 failure)
    /// </summary>
    struct ACKframeStart
    {
        uint8_t header[4];
        uint16_t ifDataLength;
        uint16_t commandReply;
        uint16_t ackStatus;
    };
    /// <summary>
    /// ACK frame of the open command mode command: status, protocol version and command buffer size
    /// </summary>
    struct ACKframeEnableConfig
    {
        ACKframeStart start;     // length 08 00, reply FF 01
        uint16_t protocolVer;    // 0x0002
        uint16_t bufferSize;     // 0x0020
        uint8_t trailer[4];
    };
    /// <summary>
    /// ACK frame of the read parameter command: the 4-byte value
    /// </summary>
    struct ACKframeParameter
    {
        ACKframeStart start;     // length 08 00, reply 08 01
        uint32_t value;
        uint8_t trailer[4];
    };
    /// <summary>
    /// ACK frame of the automatic threshold progress query: the percentage
    /// </summary>
    struct ACKframeAutoThreshold
    {
        ACKframeStart start;     // length 06 00, reply 0A 01
        uint16_t percent;        // 0..100
        uint8_t trailer[4];
    };
    /// <summary>
    /// The start of an ACK frame that carries a text (firmware version, serial number): 2-byte text length,
    /// then the characters (not terminated) and the trailer
    /// </summary>
    struct ACKframeText
    {
        ACKframeStart start;     // e.g. length 0C 00, reply 00 01
        uint16_t textLength;     // e.g. 06 00, then "v2.0.2"
    };
    /// <summary>
    /// Report frame (Report mode, 45 bytes): presence, distance and the energy of each gate
    /// </summary>
    struct ReportFrame
    {
        uint8_t header[4];       // F4 F3 F2 F1
        uint16_t ifDataLength;   // 23 00 (35)
        uint8_t targetState;     // 0 no one, 1 someone
        uint16_t distance;       // cm
        uint16_t energy[GATES];  // energy of each gate
        uint8_t trailer[4];      // F8 F7 F6 F5
    };
    /// <summary>
    /// RDMap frame (Debug mode, 1288 bytes): 20 Doppler x 16 gate values (square of the modulus)
    /// </summary>
    struct MapFrame
    {
        uint8_t header[4];       // AA BF 10 14
        uint32_t doppler[DOPPLER_BINS][GATES];
        uint8_t trailer[4];      // FD FC FB FA
    };
#pragma pack (0)

    /// <summary>
    /// All the parameters of the sensor (see reqParameters())
    /// </summary>
    struct RadarParameters
    {
        uint32_t minGate;                   ///< minimum detection distance gate (0-15)
        uint32_t maxGate;                   ///< maximum detection distance gate (0-15)
        uint32_t minFramesDetect;           ///< frames needed for "someone" (undocumented)
        uint32_t minFramesDisappear;        ///< frames needed for "no one" (undocumented)
        uint32_t disappearDelay;            ///< seconds before "no one"
        uint32_t triggerThreshold[GATES];   ///< trigger threshold per gate (linear)
        uint32_t holdThreshold[GATES];      ///< hold threshold per gate (linear)
    };

public:
    /// <summary>
    /// Creates the object, nothing is sent to the sensor. Call begin() before using the other functions
    /// </summary>
    AiThinker_RD_03();

    /// <summary>
    /// Associates the sensor with its UART
    /// </summary>
    /// <param name="rStream">Stream object representing the UART</param>
    /// <remarks>The UART has to be initialized to 115200 8N1 before calling begin() (on ESP32 with a receive buffer
    /// of 4096 bytes for Debug mode). Nothing is sent to the sensor, so this does not check that it is connected
    /// (use enableConfigMode() for that)</remarks>
    /// <returns>always true</returns>
    bool begin(Stream& rStream);

    /// <summary>
    /// Sets the timeout for waiting for an acknowledgement frame
    /// </summary>
    /// <remarks>Measured with the example ack_timing on firmware v2.0.2: most commands answer in about 6 ms, "open command
    /// mode" in Debug mode in up to 117 ms (after the RDMap being sent) and the automatic threshold progress query in up
    /// to 189 ms. The default of 300 ms covers both; a radar that does not answer at all costs 3 x 300 ms in
    /// enableConfigMode().</remarks>
    /// <param name="timeout">time in ms to wait for an ACK frame, default 300 ms</param>
    void setFrameTimeOut(unsigned long timeout) { frameTimeOut = timeout; }

    /// <summary>
    /// Returns the timeout for waiting for an acknowledgement frame in milliseconds
    /// </summary>
    unsigned long getFrameTimeOut() const { return frameTimeOut; }

    /// <summary>
    /// Sets the minimum time between issuing two successive commands to the radar
    /// </summary>
    /// <param name="interComDelay">time in milliseconds between two successive commands, default 0</param>
    void setInterCommandDelay(unsigned long interComDelay) { interCommandDelay = interComDelay; }

    /// <summary>
    /// Returns the minimum time between issuing two successive commands to the radar
    /// </summary>
    unsigned long getInterCommandDelay() const { return interCommandDelay; }

    /// <summary>
    /// Sets where the library's log messages go and how much is printed
    /// </summary>
    /// <remarks>Only the messages compiled in (RD03_LOG_LEVEL build flag, default 2 = errors and warnings) can be
    /// printed. Default: RD03_DEBUG_STREAM (Serial) with LOG_WARN on ESP32 / ESP8266, no logging on other platforms.</remarks>
    /// <param name="out">any Print or nullptr to turn logging off</param>
    /// <param name="level">the most detailed level to print (LOG_OFF ... LOG_VERBOSE)</param>
    void setLogger(Print* out, LogLevel level = LOG_WARN) { logOut = out; logLevel = level; }

    /// <summary>
    /// Returns the current log destination (nullptr if logging is off)
    /// </summary>
    Print* logger() const { return logOut; }

    /// <summary>
    /// Returns the current log level
    /// </summary>
    LogLevel logLevelSet() const { return logLevel; }

    // ------------------------------------------------------------------------------------------------ reading

    /// <summary>
    /// Reads the data coming from the radar sensor
    /// </summary>
    /// <remarks>Takes the bytes received from the radar and processes all the complete frames and lines, never
    /// blocks. To be called repeatedly in the loop() - very often in Debug mode.</remarks>
    /// <remarks>A frame can also be completed from bytes taken earlier (e.g. by a configuration function), so use
    /// newData() and not the return value to detect new data</remarks>
    /// <returns>number of bytes taken from the UART</returns>
    int read();

    /// <summary>
    /// Tells whether new data has been received since the last call
    /// </summary>
    /// <remarks>Call it after read(): true once for every new data (if several came in between, once for all of them;
    /// the getters return the last). Normal mode: an "OFF" line or a "Range" line (the "ON" line before it only sets
    /// presence()). Also counts the data received while a configuration function was waiting for its ACK.</remarks>
    /// <returns>true if there is data that was not reported yet</returns>
    bool newData() { const bool n = newDataFlag; newDataFlag = false; return n; }

    /// <summary>
    /// Returns the kind of the last received data
    /// </summary>
    /// <returns>NORMAL_DATA, REPORT_DATA, DEBUG_DATA, or NO_DATA before the first data</returns>
    DataType dataType() const { return lastType; }

    /// <summary>
    /// Returns the time (millis) when the last data was received (completed)
    /// </summary>
    /// <returns>time in milliseconds, 0 before the first data</returns>
    unsigned long dataMillis() const { return dataFrameTS; }

    /// <summary>
    /// Returns the time (millis) when the last ACK frame was received
    /// </summary>
    /// <returns>time in milliseconds, 0 before the first ACK frame</returns>
    unsigned long ackMillis() const { return ackFrameTS; }

    /// <summary>
    /// Are presence() and distance() valid (the last data is a Normal-mode line or a Report frame)
    /// </summary>
    bool hasTargetData() const { return lastType == NORMAL_DATA || lastType == REPORT_DATA; }

    /// <summary>
    /// Is the last data a Report frame (energyAtGate() valid)
    /// </summary>
    bool hasReportData() const { return lastType == REPORT_DATA; }

    /// <summary>
    /// Is the last data an RDMap frame (doppler() and dopplerTable() valid)
    /// </summary>
    bool hasMapData() const { return lastType == DEBUG_DATA; }

    /// <summary>
    /// Is someone present (Normal and Report mode)
    /// </summary>
    /// <returns>true if the sensor reports a target, false also in Debug mode and before the first data</returns>
    bool presence() const;

    /// <summary>
    /// Distance of the target in cm (Normal and Report mode)
    /// </summary>
    /// <returns>the distance in cm, 0 if no one is present (Normal mode), in Debug mode and before the first data</returns>
    uint16_t distance() const;

    /// <summary>
    /// Energy of a distance gate (Report mode)
    /// </summary>
    /// <param name="gate">the gate 0..reportGates()-1 (70 cm per gate)</param>
    /// <returns>the energy, 0 if the last data is not a Report frame or the gate is out of range</returns>
    uint16_t energyAtGate(int gate) const;

    /// <summary>
    /// Number of gates in the last Report frame (16 on the Rd-03)
    /// </summary>
    /// <returns>number of energies, 0 if the last data is not a Report frame</returns>
    int reportGates() const;

    /// <summary>
    /// One value of the RDMap (Debug mode)
    /// </summary>
    /// <param name="d">Doppler row 0..DOPPLER_BINS-1</param>
    /// <param name="gate">distance gate 0..GATES-1</param>
    /// <returns>the value (square of the modulus), 0 if the last data is not an RDMap or out of range</returns>
    uint32_t doppler(int d, int gate) const;

    /// <summary>
    /// The whole RDMap of the last Debug frame (Debug mode)
    /// </summary>
    /// <returns>DOPPLER_BINS x GATES values, row by row (row d, gate g at [d * GATES + g]);
    /// nullptr if the last data is not an RDMap (or RD03_DEBUG_FRAMES is 0)</returns>
    const uint32_t* dopplerTable() const;

    // ------------------------------------------------------------------------------------------------ command mode

    /// <summary>
    /// Opens the command mode of the sensor
    /// </summary>
    /// <remarks>As in protocol 2.1.2: the received bytes are dropped and the command is sent; if no ACK arrives
    /// within the frame timeout (the sensor may still be sending data) it is sent again, up to attempts times.
    /// The sensor does not detect while in command mode.</remarks>
    /// <param name="attempts">how many times to send the command before giving up (default 3)</param>
    /// <returns>true on success</returns>
    bool enableConfigMode(uint8_t attempts = 3);

    /// <summary>
    /// Closes the command mode, the sensor detects and sends its data again
    /// </summary>
    /// <returns>true on success</returns>
    bool disableConfigMode();

    /// <summary>
    /// Is the sensor in command mode (as far as the library knows)
    /// </summary>
    bool isInConfigMode() const { return inConfigMode; }

    /// <summary>
    /// Protocol version reported when the command mode was last opened (sends nothing)
    /// </summary>
    /// <returns>2 for the Rd-03 (protocol V1.0.1), 0 if the command mode has not been opened yet</returns>
    uint16_t protocolVersion() const { return protocolVer; }

    /// <summary>
    /// Command buffer size reported when the command mode was last opened (sends nothing)
    /// </summary>
    /// <returns>32 for the Rd-03, 0 if the command mode has not been opened yet</returns>
    uint16_t commandBufferSize() const { return bufferSize; }

    // ------------------------------------------------------------------------------------------------ configuration

    /// <summary>
    /// Sets the system mode: what the sensor sends (protocol 2.3.7)
    /// </summary>
    /// <remarks>The sensor sends in the new mode as soon as the command mode is closed</remarks>
    /// <param name="mode">NORMAL_MODE, REPORT_MODE or DEBUG_MODE</param>
    /// <returns>true on success</returns>
    bool setSystemMode(SystemMode mode);

    /// <summary>
    /// Reads one parameter (protocol 2.3.4)
    /// </summary>
    /// <param name="word">the parameter word (ParameterWord, e.g. TRIGGER_THRESHOLD + gate)</param>
    /// <param name="value">receives the value, unchanged if reading failed</param>
    /// <returns>true on success</returns>
    bool reqParameter(uint16_t word, uint32_t& value);

    /// <summary>
    /// Sets one parameter (protocol 2.3.3); with setPersistent(true) the "ABD" pair is appended
    /// </summary>
    /// <param name="word">the parameter word (ParameterWord)</param>
    /// <param name="value">the value</param>
    /// <returns>true on success</returns>
    bool setParameter(uint16_t word, uint32_t value);

    /// <summary>
    /// Reads all the parameters in one command mode session (37 reads)
    /// </summary>
    /// <param name="parameters">receives the parameters; unchanged if a read failed</param>
    /// <returns>true if all reads succeeded</returns>
    bool reqParameters(RadarParameters& parameters);

    /// <summary>
    /// Sets the minimum detection distance gate
    /// </summary>
    /// <param name="gate">0..15 (70 cm per gate)</param>
    /// <returns>true on success, false without sending anything if the gate is out of range</returns>
    bool setMinGate(uint8_t gate) { return gate < GATES && setParameter(MIN_GATE, gate); }

    /// <summary>
    /// Sets the maximum detection distance gate
    /// </summary>
    /// <param name="gate">0..15 (70 cm per gate)</param>
    /// <returns>true on success, false without sending anything if the gate is out of range</returns>
    bool setMaxGate(uint8_t gate) { return gate < GATES && setParameter(MAX_GATE, gate); }

    /// <summary>
    /// Sets the delay before the sensor reports "no one"
    /// </summary>
    /// <param name="seconds">0..65535 seconds</param>
    /// <returns>true on success</returns>
    bool setDisappearDelay(uint16_t seconds) { return setParameter(DISAPPEAR_DELAY, seconds); }

    /// <summary>
    /// Sets the number of frames needed for "someone" (undocumented parameter 0x0002)
    /// </summary>
    /// <returns>true on success</returns>
    bool setMinFramesForDetection(uint32_t frames) { return setParameter(MIN_FRAMES_DETECT, frames); }

    /// <summary>
    /// Sets the number of frames needed for "no one" (undocumented parameter 0x0003)
    /// </summary>
    /// <returns>true on success</returns>
    bool setMinFramesForDisappear(uint32_t frames) { return setParameter(MIN_FRAMES_DISAPPEAR, frames); }

    /// <summary>
    /// Sets the trigger threshold of a gate (the energy needed to report "someone")
    /// </summary>
    /// <param name="gate">0..15</param>
    /// <param name="value">linear threshold (the square of the modulus), e.g. dBToLinear(40.0)</param>
    /// <returns>true on success, false without sending anything if the gate is out of range</returns>
    bool setTriggerThreshold(uint8_t gate, uint32_t value) { return gate < GATES && setParameter(TRIGGER_THRESHOLD + gate, value); }

    /// <summary>
    /// Sets the hold threshold of a gate (the energy needed to keep "someone")
    /// </summary>
    /// <param name="gate">0..15</param>
    /// <param name="value">linear threshold (the square of the modulus), e.g. dBToLinear(25.0)</param>
    /// <returns>true on success, false without sending anything if the gate is out of range</returns>
    bool setHoldThreshold(uint8_t gate, uint32_t value) { return gate < GATES && setParameter(HOLD_THRESHOLD + gate, value); }

    /// <summary>
    /// Reads the trigger threshold of a gate
    /// </summary>
    /// <returns>true on success, false if the gate is out of range or the read failed</returns>
    bool reqTriggerThreshold(uint8_t gate, uint32_t& value) { return gate < GATES && reqParameter(TRIGGER_THRESHOLD + gate, value); }

    /// <summary>
    /// Reads the hold threshold of a gate
    /// </summary>
    /// <returns>true on success, false if the gate is out of range or the read failed</returns>
    bool reqHoldThreshold(uint8_t gate, uint32_t& value) { return gate < GATES && reqParameter(HOLD_THRESHOLD + gate, value); }

    /// <summary>
    /// Appends the "ABD" pair (0x002F = 0x64) of protocol 2.3.3 to every following set parameter command
    /// </summary>
    /// <remarks>Tested with power cycles on firmware v2.0.2: plain writes are lost at power-off; a write with the pair
    /// saves all the current parameters (also ones written plain before it), and after it the sensor saves the plain
    /// writes too, until it is powered off. One saveParameters() after the plain writes is therefore enough and
    /// writes the flash only once. 0x002F is also the hold threshold of gate 15 (Table 7): every write with the pair
    /// sets it to 100. Default off.</remarks>
    /// <param name="on">true: append the pair, false: plain set parameter commands</param>
    void setPersistent(bool on) { persistentWrites = on; }

    /// <summary>
    /// Is the "ABD" pair appended to the set parameter commands (see setPersistent())
    /// </summary>
    bool persistent() const { return persistentWrites; }

    /// <summary>
    /// Saves all the current parameters, so that they are kept after power-off
    /// </summary>
    /// <remarks>Reads the highest gate and writes it back with the "ABD" pair (see setPersistent()). Sets the hold
    /// threshold of gate 15 to 100. Until the sensor is powered off, it then also saves every later write.</remarks>
    /// <returns>true on success</returns>
    bool saveParameters();

    /// <summary>
    /// Starts the automatic threshold generation (protocol 2.3.5)
    /// </summary>
    /// <remarks>The sensor measures the empty area and sets the thresholds of all gates from it: keep the area empty
    /// and call reqAutoThresholdProgress() until it reports 100 %. On firmware v2.0.2 the generation advances only while
    /// the progress is being queried (about 1 % per 3 queries, nothing without queries): query continuously, about 300
    /// times. The thresholds change only at 100 %; values above 65535 are limited to 65535. Call saveParameters() to be
    /// sure that the result is kept after power-off.</remarks>
    /// <param name="triggerFactor10">trigger threshold factor x 10 (10..200, e.g. 40 = 4.0)</param>
    /// <param name="holdFactor10">hold threshold factor x 10 (10..200, e.g. 15 = 1.5)</param>
    /// <returns>true on success, false without sending anything if a factor is out of range</returns>
    bool startAutoThreshold(uint16_t triggerFactor10, uint16_t holdFactor10);

    /// <summary>
    /// Reads the progress of the automatic threshold generation (protocol 2.3.6)
    /// </summary>
    /// <param name="percent">receives the progress 0..100 (100 = done, also when it has not been started)</param>
    /// <returns>true on success</returns>
    bool reqAutoThresholdProgress(uint16_t& percent);

    /// <summary>
    /// Reads the firmware version text, e.g. "v2.0.2" (undocumented command 0x0000)
    /// </summary>
    /// <param name="out">receives the text, always terminated (empty if reading failed)</param>
    /// <param name="size">size of out in bytes (16 is enough)</param>
    /// <returns>true on success</returns>
    bool reqFirmwareVersion(char* out, size_t size);

    /// <summary>
    /// Reads the serial number text, e.g. "FFFFFFFF" when not set (undocumented command 0x0011)
    /// </summary>
    /// <param name="out">receives the text, always terminated (empty if reading failed)</param>
    /// <param name="size">size of out in bytes (16 is enough)</param>
    /// <returns>true on success</returns>
    bool reqSerialNumber(char* out, size_t size);

    /// <summary>
    /// Converts a threshold in dB to the linear value of the sensor: 10^(dB / 10), as in protocol 2.3.3
    /// </summary>
    /// <param name="dB">0..96.3 dB (out of range values are clamped)</param>
    /// <returns>the linear value, e.g. 59429 for 47.74 dB</returns>
    static uint32_t dBToLinear(float dB);

    /// <summary>
    /// Converts a linear threshold of the sensor to dB: 10 lg(value)
    /// </summary>
    /// <returns>the value in dB, 0 for the values 0 and 1</returns>
    static float linearTodB(uint32_t value);

    // ------------------------------------------------------------------------------------------------ low level

    /// <summary>
    /// LOW LEVEL: sends a raw command frame to the sensor
    /// </summary>
    /// <remarks>For measuring and testing tools: the bytes are sent as they are, the command mode is not entered and
    /// the ACK is not awaited. Call read() and compare ackMillis() to see the ACK arrive, then check it with
    /// lastAckReply() and lastAckStatus(). Waits until the inter-command delay since the previous command has passed.</remarks>
    /// <param name="data">the complete frame</param>
    /// <param name="size">number of bytes to send</param>
    void sendRaw(const uint8_t* data, int size);

    /// <summary>
    /// LOW LEVEL: the reply word of the last ACK frame (the command word | 0x0100)
    /// </summary>
    /// <returns>e.g. 0x0108 for the ACK of READ_PARAMETER, 0 before the first ACK</returns>
    uint16_t lastAckReply() const { return lastAck[6] | (lastAck[7] << 8); }

    /// <summary>
    /// LOW LEVEL: the status word of the last ACK frame
    /// </summary>
    /// <returns>0 success, 1 failure (0 also before the first ACK, check lastAckReply())</returns>
    uint16_t lastAckStatus() const { return lastAck[8] | (lastAck[9] << 8); }

    /// <summary>
    /// Prints the bytes of the last data in hexadecimal, e.g. [f4f3f2f12300...f8f7f6f5] or [52616e67652031300d0a]
    /// </summary>
    /// <remarks>Always prints (not affected by RD03_LOG_LEVEL or setLogger()); prints [] before the first data.
    /// For an RDMap only the first 32 bytes are printed, followed by "...".</remarks>
    /// <param name="out">where to print, e.g. Serial</param>
    void dumpFrame(Print& out) const;

    /// <summary>
    /// Prints the bytes of the last ACK frame in hexadecimal, e.g. [fdfcfbfa0800ff01...04030201]
    /// </summary>
    /// <remarks>Always prints; prints [] before the first ACK frame</remarks>
    /// <param name="out">where to print, e.g. Serial</param>
    void dumpAckFrame(Print& out) const;

private:
    // result of nextFrame()
    enum FrameReady : uint8_t { NO_FRAME_READY, DATA_FRAME_READY, ACK_FRAME_READY, LINE_READY };
    // the longest ACK frame accepted (the sensor reports a 32-byte command buffer)
    static const int MAX_ACK = 64;
    // the longest Normal-mode line ("Range 65535\r\n" is 13 bytes)
    static const int MAX_LINE = 16;
    // the longest frame the ring must hold
    static const int MAX_FRAME = RD03_DEBUG_FRAMES ? static_cast<int>(sizeof(MapFrame)) : MAX_ACK;
    static_assert(RD03_RING_SIZE > 0 && (RD03_RING_SIZE & (RD03_RING_SIZE - 1)) == 0, "RD03_RING_SIZE must be a power of 2");
    static_assert(RD03_RING_SIZE <= 32768, "RD03_RING_SIZE must be at most 32768");
    static_assert(RD03_RING_SIZE >= 2 * MAX_ACK, "RD03_RING_SIZE must be at least 128");
    static_assert(RD03_RING_SIZE >= MAX_FRAME, "RD03_RING_SIZE must hold an RDMap frame (2048 with RD03_DEBUG_FRAMES 1)");
    static_assert(sizeof(ReportFrame) == 45, "the Report frame is 45 bytes");
    static_assert(sizeof(MapFrame) == 1288, "the RDMap frame is 1288 bytes");

    // empties the circular buffer
    void clearRing() { ringHead = ringTail = 0; }
    // number of received bytes in the circular buffer that have not been processed yet
    uint16_t ringCount() const { return static_cast<uint16_t>(ringHead - ringTail); }
    // a byte of the circular buffer, i positions after the oldest unprocessed byte
    uint8_t ringAt(unsigned i) const { return ring[(ringTail + i) & (RD03_RING_SIZE - 1)]; }
    // copies len bytes from the tail of the circular buffer
    void ringCopy(uint8_t* to, unsigned len) const;
    // takes the available bytes from the UART into the circular buffer (as many as fit), never waits
    int fillRing();
    // checks the possible binary frame at the tail: 1 valid (len = its length), 0 more bytes are needed,
    // -1 not a frame, -2 a complete frame that is not valid
    int8_t checkFrame(uint16_t& len) const;
    // checks and parses a Normal-mode line at the tail (results as checkFrame()); kind 'N' ON, 'F' OFF, 'R' Range
    int8_t checkLine(uint16_t& len, char& kind, uint16_t& value) const;
    // processes the circular buffer until a valid frame / line is found or more bytes are needed
    FrameReady nextFrame();
    // processes the bytes (circular buffer, then the UART) until one valid frame / line is found
    FrameReady pollFrame();
    // waits for the ACK frame of a command, at most the frame timeout; ACKs of other commands are skipped
    bool waitForAck(RadarCommand cmd);
    // the intra-frame data length of the last ACK
    uint16_t ackDataLength() const { return lastAck[4] | (lastAck[5] << 8); }
    // the common path of all commands, see Ai-Thinker-RD-03.cpp
    bool transact(const void* frame, size_t size, RadarCommand cmd, uint16_t minLength = 4,
        void* out = nullptr, size_t outSize = 0, size_t outOffset = 0);
    // transact() with a command without a value
    bool query(RadarCommand cmd, uint16_t minLength = 4, void* out = nullptr, size_t outSize = 0, size_t outOffset = 0);
    // closes the command mode unless the radar was in it before the command
    void leaveConfigMode(bool wasInConfigMode);
    // reads a text answer (firmware version, serial number)
    bool reqText(RadarCommand cmd, char* out, size_t size);
    bool writeParameter(uint16_t word, uint32_t value, bool save);
    // prints len bytes in hexadecimal between pre and post, ends the line
    static void dumpBytes(const uint8_t* buff, int len, const char* pre, const char* post, Print& out);
    // prints a message to the log if its level is enabled
    void logMsg(LogLevel level, const __FlashStringHelper* msg) const
    {
        if (logOut && level <= logLevel)
            logOut->print(msg);
    }
    const ReportFrame* rep() const { return reinterpret_cast<const ReportFrame*>(lastReport); }

    Stream* radarUART; ///< the UART of the sensor
    alignas(4) uint8_t lastAck[MAX_ACK]; ///< the last valid ACK frame
    alignas(4) uint8_t lastReport[48]; ///< the last valid Report frame
#if RD03_DEBUG_FRAMES
    alignas(4) uint8_t lastMap[sizeof(MapFrame)]; ///< the last valid RDMap frame
#endif
    uint8_t lastLine[MAX_LINE]; ///< the last Normal-mode line (for dumpFrame())
    uint8_t lastLineLen; ///< its length
    uint8_t ring[RD03_RING_SIZE]; ///< circular buffer for the received bytes, the frames are checked here
    uint16_t ringHead; ///< free running write position (masked when used)
    uint16_t ringTail; ///< free running position of the oldest unprocessed byte
    unsigned long dataFrameTS; ///< millis() when the last data was received (completed)
    unsigned long ackFrameTS; ///< millis() when the last ACK frame was received (completed)
    unsigned long frameTimeOut; ///< timeout in milliseconds to wait for an ACK frame
    unsigned long interCommandDelay; ///< minimum time between commands (default 0)
    unsigned long lastCommandIssuedAt; ///< millis() when the last command was sent
    Print* logOut; ///< where the log messages go (nullptr = no logging)
    LogLevel logLevel; ///< the most detailed level printed
    uint16_t protocolVer; ///< protocol version from the last open command mode ACK
    uint16_t bufferSize; ///< command buffer size from the last open command mode ACK
    uint16_t textDistance; ///< distance of the last "Range" line (0 after "OFF")
    DataType lastType; ///< kind of the last data
    bool textPresence; ///< presence from the last "ON" / "OFF" line
    bool inConfigMode; ///< is the radar in command mode
    bool newDataFlag; ///< data was received that newData() has not reported yet
    bool persistentWrites; ///< append the ABD pair to set parameter commands
};

#endif // _AI_THINKER_RD_03_H
