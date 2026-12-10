#!/usr/bin/env python3
"""Drive the vumeter sketch with synthetic music-like data, without a Pi.

Usage: python3 test_sender.py /dev/cu.usbmodemXXXX [seconds] [mode 0=VU 1=spectrum]

Uses raw termios instead of pyserial so it runs on a stock Python.
"""
import errno, math, os, random, sys, termios, time

MAX_VALUE = 253  # 0xFE/0xFF are protocol markers and must not appear in payload

port = sys.argv[1]
duration = float(sys.argv[2]) if len(sys.argv) > 2 else 15
mode = int(sys.argv[3]) if len(sys.argv) > 3 else 1

# Non-blocking: once the board stops reading, a blocking write hangs, and so
# does close() while it waits for output to drain. On macOS that left the
# process unkillable in the kernel until the board was unplugged.
fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)
a[0] = a[1] = a[3] = 0
a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
a[4] = a[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, a)

sent = dropped = 0
rxbuf = b""


def clamp(x):
    return max(0, min(MAX_VALUE, int(x)))


def send(data):
    global sent, dropped
    try:
        sent += os.write(fd, data)
    except OSError as e:
        if e.errno != errno.EAGAIN:
            raise
        dropped += 1


def print_sketch_output():
    """The current sketch is silent; this shows output from debug builds and drains
    the buffer so the board's USB bridge never stalls on a full host buffer."""
    global rxbuf
    try:
        rxbuf += os.read(fd, 4096)
    except OSError as e:
        if e.errno != errno.EAGAIN:
            raise
    while b"\n" in rxbuf:
        line, rxbuf = rxbuf.split(b"\n", 1)
        print("arduino:", line.decode(errors="replace").strip(), flush=True)


try:
    time.sleep(2)
    send(bytes([0xFE, mode]))
    t0 = last_report = time.time()
    while time.time() - t0 < duration:
        t = time.time() - t0
        beat = max(0.0, math.sin(t * 2 * math.pi * 2)) ** 4  # 2 Hz = 120 BPM kick
        l = MAX_VALUE * min(1, 0.35 + 0.55 * beat + random.uniform(-.05, .05))
        r = MAX_VALUE * min(1, 0.30 + 0.60 * beat + random.uniform(-.05, .05))
        bands = []
        for b in range(12):
            # Lower bands louder and locked to the kick, like typical pop/rock.
            base = 0.85 - b * 0.05
            v = base * (0.4 + 0.6 * (beat if b < 4 else abs(math.sin(t * (1 + b * .7)))))
            bands.append(clamp(MAX_VALUE * v + random.uniform(-15, 15)))
        send(bytes([0xFF, clamp(l), clamp(r)] + bands))
        print_sketch_output()
        if time.time() - last_report >= 2:
            last_report = time.time()
            print(f"mac: sent={sent} B, dropped={dropped} frames", flush=True)
        time.sleep(1 / 30)
finally:
    # Discard unsent output so close() cannot block (see the open() above).
    termios.tcflush(fd, termios.TCOFLUSH)
    os.close(fd)
    print(f"done: sent={sent} B, dropped={dropped} frames")
