#!/bin/sh
# Flash a compiled sketch (.bin from `arduino-cli compile --output-dir`) to the
# UNO R4 WiFi attached to this Pi, so the board never has to be replugged.
#
# Usage: flash-arduino.sh sketch.bin
# bossac: the arm-linux-gnueabihf build of bossac 1.9.1-arduino5 from the Arduino
# package index (pCP has no arduino-cli and may have no internet to fetch it).
set -e
BIN=${1:?usage: flash-arduino.sh sketch.bin}
BOSSAC=${BOSSAC:-/home/tc/bossac}

# Same lookup as vis2serial: by USB id, because a replugged board may not come
# back as ttyACM0.
find_board() {
  for t in /sys/class/tty/ttyACM*; do
    [ "$(cat "$t/device/../idVendor" 2>/dev/null):$(cat "$t/device/../idProduct" 2>/dev/null)" = "2341:1002" ] \
      && { echo "/dev/${t##*/}"; return; }
  done
}
PORT=${PORT:-$(find_board)}
[ -n "$PORT" ] || { echo "UNO R4 WiFi (2341:1002) not found" >&2; exit 1; }

# A cron watchdog may restart vis2serial if it isn't running; the hold file tells
# it to stay away until flashing is over.
HOLD=/tmp/vis2serial.hold
touch "$HOLD"
trap 'rm -f "$HOLD"' EXIT

# bossac needs the port to itself, and the 1200-bps touch below only drops DTR
# on the last close. (busybox `pkill -x` silently fails to match here; killall works.)
sudo killall vis2serial 2>/dev/null || true
while pidof vis2serial >/dev/null; do sleep 0.2; done

# Arduino's "1200-bps touch": the USB bridge reboots the MCU into its bootloader
# when the port is closed at 1200 bps. It only fires if closing drops DTR, and
# vis2serial clears HUPCL (termios settings persist across opens on Linux), so
# set it back explicitly.
stty -F "$PORT" 1200 hupcl
sleep 2

"$BOSSAC" --port="$(basename "$PORT")" -U -e -w "$BIN" -R

sudo sh -c 'nohup /home/tc/vis2serial >/dev/null 2>&1 </dev/null &'
