#!/bin/sh
# Restarts long-running helpers that died. Run from cron as root, e.g. via pCP's
# CRON_COMMAND: */5 * * * * /home/tc/watchdog.sh
#
# Helpers are started exactly as pCP's USER_COMMANDs start them at boot. Optional
# ones (gwwatch.sh) are skipped when not installed.

# flash-arduino.sh stops vis2serial on purpose and needs the serial port to itself.
if [ ! -e /tmp/vis2serial.hold ] && ! pidof vis2serial >/dev/null; then
  /home/tc/vis2serial </dev/null >/dev/null 2>&1 &
fi

# gwwatch.sh holds a flock and exits at once if another copy runs, so starting it
# unconditionally is safe (pidof cannot see shell scripts by name).
[ -x /home/tc/gwwatch.sh ] && /home/tc/gwwatch.sh </dev/null >/dev/null 2>&1 &

exit 0
