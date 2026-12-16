# Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
# Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
# For the Ai-Thinker Rd-03 only: the Rd-03D, Rd-03E and Rd-03 V2 speak other protocols and are not supported.
"""Live heat-map viewer for the debug_rdmap_dump example (Ai-Thinker Rd-03 range-Doppler map).

Usage:
    python rdmap_viewer.py COM5                  # binary or CSV output, recognised automatically
    python rdmap_viewer.py COM5 --linear         # raw values instead of dB
    python rdmap_viewer.py COM5 --range 20 70    # fixed colour scale in dB (or raw with --linear)
    python rdmap_viewer.py --demo                # simulated maps, no radar needed

Requires: pip install pyserial numpy matplotlib

The radar sends about 4.7 maps per second. A separate thread reads the serial port all the
time and keeps only the newest map; the window draws it on a timer. If drawing is slower than
the radar (a slow PC, the window being moved), the maps in between are skipped instead of
piling up, so the picture never lags behind and the window stays responsive. The title shows
how many maps were received, drawn, skipped and rejected.
"""
import argparse
import re
import struct
import threading
import time

import numpy as np

DOPPLER_BINS = 20
RANGE_GATES = 16
MAP_BYTES = DOPPLER_BINS * RANGE_GATES * 4
BIN_MARKER = b"RDM1"
CSV_MARKER = b"RDMAP,"
CSV_ROW = re.compile(rb"^\d+(,\d+){%d}$" % (RANGE_GATES - 1))


class MapParser:
    """Finds the maps in a byte stream, in the binary or the CSV format of debug_rdmap_dump.

    feed() takes any number of bytes, in pieces of any size, and returns the complete maps
    found as (frame_no, array[DOPPLER_BINS][RANGE_GATES]). Bytes that belong to no map
    (boot messages, '#' lines, a map cut off by a reset) are skipped and counted.
    """

    def __init__(self):
        self.buf = bytearray()
        self.last_frame = None
        self.rejected = 0     # maps found but not accepted (damaged)
        self.skipped_bytes = 0

    def feed(self, data):
        self.buf += data
        maps = []
        while True:
            result = self._next()
            if result is None:
                break
            if result is not False:
                maps.append(result)
        return maps

    def _drop(self, n):
        del self.buf[:n]

    def _next(self):
        """One step: a map, False (something was consumed, go on) or None (more bytes needed)."""
        b = self.buf
        i_bin = b.find(BIN_MARKER)
        i_csv = b.find(CSV_MARKER)
        starts = [i for i in (i_bin, i_csv) if i >= 0]
        if not starts:
            keep = len(CSV_MARKER) - 1 # a marker may be cut at the end
            if len(b) > keep:
                self.skipped_bytes += len(b) - keep
                self._drop(len(b) - keep)
            return None
        start = min(starts)
        if start:
            self.skipped_bytes += start
            self._drop(start)
        if start == i_bin:
            return self._binary()
        return self._csv()

    def _binary(self):
        b = self.buf
        need = 4 + 4 + MAP_BYTES
        if len(b) < need:
            return None
        frame_no = struct.unpack_from("<I", b, 4)[0]
        # in sync the frame numbers follow each other and the data holds no other map. Otherwise
        # (the first map, a map cut off by a reset of the ESP32 with the next one inside it,
        # "RDM1" found inside the data) the next map must start right after this one
        if (self.last_frame is None or frame_no != self.last_frame + 1
                or b.find(BIN_MARKER, 8, need) >= 0):
            if len(b) < need + 4:
                return None
            nxt = bytes(b[need:need + 4])
            if nxt != BIN_MARKER and not nxt.startswith(b"#") and not nxt.startswith(b"RD"):
                self.rejected += 1
                self.skipped_bytes += 1
                self._drop(1) # search again from the next byte
                return False
        values = np.frombuffer(bytes(b[8:need]), dtype="<u4").reshape(DOPPLER_BINS, RANGE_GATES)
        self._drop(need)
        self.last_frame = frame_no
        return frame_no, values.astype(np.float64)

    def _csv(self):
        b = self.buf
        lines = []
        pos = 0
        while len(lines) < 1 + DOPPLER_BINS:
            end = b.find(b"\n", pos)
            if end < 0:
                if len(b) > 8192: # no line end in a long stretch: not CSV after all
                    self.rejected += 1
                    self._drop(1)
                    return False
                return None
            lines.append(bytes(b[pos:end]).strip())
            pos = end + 1
        head = lines[0].split(b",")
        rows = lines[1:]
        if len(head) < 2 or not head[1].isdigit() or not all(CSV_ROW.match(r) for r in rows):
            self.rejected += 1
            self._drop(len(CSV_MARKER)) # skip this header, look for the next one
            return False
        self._drop(pos)
        frame_no = int(head[1])
        self.last_frame = frame_no
        values = np.array([[int(v) for v in r.split(b",")] for r in rows], dtype=np.float64)
        return frame_no, values


class Reader(threading.Thread):
    """Reads the source all the time and keeps only the newest map."""

    def __init__(self, source):
        super().__init__(daemon=True)
        self.source = source
        self.parser = MapParser()
        self.lock = threading.Lock()
        self.latest = None     # (frame_no, map, time received)
        self.received = 0
        self.error = None
        self.running = True

    def run(self):
        try:
            while self.running:
                data = self.source.read(max(1, self.source.in_waiting))
                if not data:
                    continue
                maps = self.parser.feed(data)
                if maps:
                    with self.lock:
                        self.latest = maps[-1] + (time.monotonic(),)
                        self.received += len(maps)
        except Exception as exc: # the port was unplugged, etc.
            self.error = exc

    def take(self):
        with self.lock:
            latest, self.latest = self.latest, None
            return latest, self.received


class DemoSource:
    """Simulated binary output of the sketch: a person walking to and fro, 4.7 maps per second."""

    def __init__(self, rate=4.7):
        self.period = 1.0 / rate
        self.next_time = time.monotonic()
        self.frame = 0
        self.rng = np.random.default_rng(1)

    @property
    def in_waiting(self):
        return 0

    def read(self, _n):
        delay = self.next_time - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        self.next_time += self.period
        self.frame += 1
        t = self.frame * self.period
        gate = 6 + 5 * np.sin(t / 3)
        speed = 10 + 6 * np.cos(t / 3) # Doppler bin, 10 = standing still
        d, g = np.mgrid[0:DOPPLER_BINS, 0:RANGE_GATES]
        m = 300 * self.rng.random((DOPPLER_BINS, RANGE_GATES)) + 100
        m += 3e6 * np.exp(-((g - gate) ** 2) / 0.8 - ((d - speed) ** 2) / 2.0)
        m[10, :] += 2e5 * np.exp(-np.arange(RANGE_GATES) / 2.0) # static reflections, zero speed
        return BIN_MARKER + struct.pack("<I", self.frame) + m.astype("<u4").tobytes()


def open_port(name, baud):
    import serial # pyserial

    port = serial.Serial()
    port.port = name
    port.baudrate = baud
    port.timeout = 0.5
    port.dtr = False # do not hold the ESP32 in reset or in the boot loader
    port.rts = False
    port.open()
    return port


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=921600, help="MONITOR_BAUD of the sketch (default 921600)")
    ap.add_argument("--linear", action="store_true", help="show raw values instead of 10*log10")
    ap.add_argument("--range", nargs=2, type=float, metavar=("LOW", "HIGH"), help="fixed colour scale")
    ap.add_argument("--fps", type=float, default=10, help="highest redraw rate (default 10)")
    ap.add_argument("--demo", action="store_true", help="simulated maps, no radar needed")
    ap.add_argument("--binary", action="store_true", help=argparse.SUPPRESS) # old option, no longer needed
    args = ap.parse_args()
    if not args.port and not args.demo:
        ap.error("give the serial port, or --demo")

    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    source = DemoSource() if args.demo else open_port(args.port, args.baud)
    reader = Reader(source)
    reader.start()

    fig, ax = plt.subplots(figsize=(8, 6))
    fig.canvas.manager.set_window_title("Rd-03 RDMap")
    image = ax.imshow(np.zeros((DOPPLER_BINS, RANGE_GATES)), aspect="auto", origin="lower",
                      cmap="viridis", interpolation="nearest")
    fig.colorbar(image, ax=ax, label="raw" if args.linear else "dB")
    ax.set_xticks(range(RANGE_GATES))
    ax.set_yticks(range(0, DOPPLER_BINS, 2))
    ax.set_xlabel("distance gate (70 cm each)")
    ax.set_ylabel("Doppler bin")
    title = ax.set_title("waiting for data from %s" % ("the demo" if args.demo else args.port))
    if args.range:
        image.set_clim(*args.range)

    state = {"drawn": 0, "low": None, "high": None, "rate_t": time.monotonic(), "rate_n": 0, "rate": 0.0}

    def update(_):
        if reader.error:
            title.set_text("serial port error: %s" % reader.error)
            return
        latest, received = reader.take()
        if latest is None:
            return
        frame_no, rdmap, _t = latest
        data = rdmap if args.linear else 10.0 * np.log10(np.maximum(rdmap, 1.0))
        image.set_data(data)
        if not args.range: # follow the data, but smoothly, so the colours do not flicker
            low, high = float(data.min()), float(data.max())
            if state["low"] is None:
                state["low"], state["high"] = low, high
            else:
                state["low"] += 0.2 * (low - state["low"])
                state["high"] += 0.2 * (high - state["high"])
            image.set_clim(state["low"], max(state["high"], state["low"] + 1))
        state["drawn"] += 1
        now = time.monotonic()
        if now - state["rate_t"] >= 2:
            state["rate"] = (received - state["rate_n"]) / (now - state["rate_t"])
            state["rate_t"], state["rate_n"] = now, received
        p = reader.parser
        title.set_text("frame %d   %.1f maps/s   received %d, drawn %d, skipped %d, rejected %d"
                       % (frame_no, state["rate"], received, state["drawn"],
                          received - state["drawn"], p.rejected))

    # keep a reference to the animation, otherwise it is garbage collected and stops
    anim = FuncAnimation(fig, update, interval=1000.0 / args.fps, cache_frame_data=False)
    try:
        plt.show()
    finally:
        reader.running = False
        del anim
        if hasattr(source, "close"):
            source.close()


if __name__ == "__main__":
    main()
