"""Live heat-map viewer for the debug_rdmap_dump example (Ai-Thinker Rd-03 RDMap).

Usage:
    python rdmap_viewer.py COM5            # CSV output (DUMP_BINARY 0)
    python rdmap_viewer.py COM5 --binary   # binary output (DUMP_BINARY 1)
    python rdmap_viewer.py COM5 --linear   # plot raw values instead of dB

Requires: pip install pyserial numpy matplotlib
"""
import argparse
import struct

import matplotlib.pyplot as plt
import numpy as np
import serial

DOPPLER_BINS = 20
RANGE_GATES = 16


def read_csv_map(port):
    """Return (frame_no, map) from the CSV stream, or None on a malformed block."""
    while True:
        line = port.readline().decode("ascii", "replace").strip()
        if line.startswith("RDMAP,"):
            break
    frame_no = int(line.split(",")[1])
    rows = []
    for _ in range(DOPPLER_BINS):
        values = port.readline().decode("ascii", "replace").strip().split(",")
        if len(values) != RANGE_GATES:
            return None
        rows.append([int(v) for v in values])
    return frame_no, np.array(rows, dtype=np.float64)


def read_binary_map(port):
    """Return (frame_no, map) from the binary stream (resyncs on the 'RDM1' marker)."""
    window = b""
    while window != b"RDM1":
        window = (window + port.read(1))[-4:]
    frame_no = struct.unpack("<I", port.read(4))[0]
    payload = port.read(DOPPLER_BINS * RANGE_GATES * 4)
    if len(payload) != DOPPLER_BINS * RANGE_GATES * 4:
        return None
    values = struct.unpack("<%dI" % (DOPPLER_BINS * RANGE_GATES), payload)
    return frame_no, np.array(values, dtype=np.float64).reshape(DOPPLER_BINS, RANGE_GATES)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--binary", action="store_true", help="the sketch was built with DUMP_BINARY 1")
    ap.add_argument("--linear", action="store_true", help="show raw values instead of 10*log10")
    args = ap.parse_args()

    reader = read_binary_map if args.binary else read_csv_map
    with serial.Serial(args.port, args.baud, timeout=2) as port:
        plt.ion()
        fig, ax = plt.subplots()
        image = ax.imshow(np.zeros((DOPPLER_BINS, RANGE_GATES)), aspect="auto", origin="lower", cmap="viridis")
        fig.colorbar(image, ax=ax, label="raw" if args.linear else "dB")
        ax.set_xlabel("range gate (~70 cm)")
        ax.set_ylabel("Doppler bin")
        while plt.fignum_exists(fig.number):
            result = reader(port)
            if result is None:
                continue
            frame_no, rdmap = result
            data = rdmap if args.linear else 10.0 * np.log10(np.maximum(rdmap, 1.0))
            image.set_data(data)
            image.set_clim(data.min(), data.max())
            ax.set_title("Rd-03 RDMap, frame %d" % frame_no)
            plt.pause(0.001)


if __name__ == "__main__":
    main()
