#!/usr/bin/env python3
"""Save the current camera frame from the board as a PNG.

    ~/.platformio/penv/bin/python tools/get_image.py [frame.png] [serial port]

Close the serial monitor first: only one program can use the port.
"""
import re
import struct
import sys
import time
import zlib
from pathlib import Path

CONFIG = Path(__file__).resolve().parent.parent / "src/common/config.h"


def find_port():
    from serial.tools import list_ports
    ports = [p.device for p in list_ports.comports() if p.vid == 0x303A]  # Espressif
    if len(ports) != 1:
        sys.exit(f"Expected one ESP32 board, found {ports or 'none'}. Pass the port as the second argument.")
    return ports[0]


def read_frame(port, timeout=20):
    """Ask for a frame and return (width, height, pixels). Log lines in between are skipped."""
    width = height = 0
    rows = []
    asked = float("-inf")
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if not height and time.monotonic() - asked > 2:  # ask again if the board was still booting
            port.write(b"p")
            asked = time.monotonic()
        line = port.readline().decode("ascii", "ignore").strip()
        if header := re.fullmatch(r"IMG (\d+) (\d+)", line):
            width, height = map(int, header.groups())
            rows = []
        elif height and re.fullmatch(r"[0-9a-f]{%d}" % (2 * width), line):
            rows.append(bytes.fromhex(line))
        elif height and line == "IMG END":
            if len(rows) == height:
                return width, height, b"".join(rows)
            height = 0  # a row was lost: request a new frame
    sys.exit("No complete frame received. Is the current firmware uploaded and running?")


def to_png(width, height, pixels):
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    raw = b"".join(b"\0" + pixels[y * width:(y + 1) * width] for y in range(height))
    header = struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)  # 8-bit grayscale
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b"")


def report(width, height, pixels):
    threshold = int(re.search(r"#define BALL_MIN_BRIGHTNESS\s+(\d+)", CONFIG.read_text())[1])
    bright = sum(p >= threshold for p in pixels)
    border = pixels[:width] + pixels[-width:] + pixels[::width] + pixels[width - 1::width]
    border_bright = sum(p >= threshold for p in border)
    print(f"Brightness: median {sorted(pixels)[len(pixels) // 2]} (platform), max {max(pixels)} (ball)")
    print(f"Pixels >= BALL_MIN_BRIGHTNESS ({threshold}): {bright}")
    if border_bright:
        print(f"WARNING: {border_bright} bright pixels on the image border. If that is not the ball, "
              "the background is being counted as ball: move the camera or darken the surroundings.")


def main():
    import serial
    output = sys.argv[1] if len(sys.argv) > 1 else "frame.png"
    with serial.Serial(sys.argv[2] if len(sys.argv) > 2 else find_port(), 115200, timeout=1) as port:
        frame = read_frame(port)
    Path(output).write_bytes(to_png(*frame))
    print(f"Saved {output} ({frame[0]} x {frame[1]})")
    report(*frame)


if __name__ == "__main__":
    main()
