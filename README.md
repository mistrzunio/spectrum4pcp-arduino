# spectrum4pcp-arduino

A spectrum analyzer for [piCorePlayer](https://www.picoreplayer.org/), shown on the
12×8 LED matrix of an **Arduino UNO R4 WiFi** connected to the Raspberry Pi over USB.

```
squeezelite (-v)  ──shm──▶  vis2serial (Pi, C, FFT)  ──USB serial──▶  vumeter.ino (UNO R4 WiFi)
```

## Contents

| Path | Description |
|---|---|
| `vumeter/vumeter.ino` | Arduino sketch: receives levels over serial and draws 12 spectrum bands (or a stereo VU meter) |
| `vumeter/pi/vis2serial.c` | Pi program: reads samples from squeezelite's shared memory, runs an FFT, sends 12 bands ~30 times/s |
| `vumeter/pi/watchdog.sh` | Cron job that restarts `vis2serial` if it died |
| `vumeter/pi/flash-arduino.sh` | Flashes a compiled sketch to the board from the Pi, no replugging |
| `vumeter/test_sender.py` | Synthetic data generator for testing the sketch from a computer (no Pi needed) |

## Arduino

Requires `arduino-cli` with the `arduino:renesas_uno` core and the ArduinoGraphics library
(used only for its 5×7 font):

```sh
arduino-cli core install arduino:renesas_uno
arduino-cli lib install ArduinoGraphics
arduino-cli compile -b arduino:renesas_uno:unor4wifi vumeter
arduino-cli upload  -b arduino:renesas_uno:unor4wifi -p /dev/cu.usbmodemXXXX vumeter
```

Test without the Pi (from macOS/Linux):

```sh
python3 vumeter/test_sender.py /dev/cu.usbmodemXXXX 20 1   # 20 s, spectrum mode
```

> If uploading fails with `No device found`, update the USB bridge (ESP32-S3) firmware
> using the tool from [arduino/uno-r4-wifi-usb-bridge](https://github.com/arduino/uno-r4-wifi-usb-bridge/releases).

## piCorePlayer

1. Enable the squeezelite visualizer in pCP (`VISUALISER="yes"` in `pcp.cfg`, or in the web UI:
   *Squeezelite Settings → Visualiser support*) and restart squeezelite.
2. Build the program on the Pi (requires the `compiletc` extension):
   ```sh
   gcc -O2 -o /home/tc/vis2serial vis2serial.c -lm
   ```
3. Set it to start automatically as a pCP *User command* (`USER_COMMAND_1="/home/tc/vis2serial"`)
   and save the configuration: `pcp bu`.
4. Optional: restart it automatically if it dies. Copy `vumeter/pi/watchdog.sh` to `/home/tc/`
   and set it as the pCP custom cron job (*Tweaks → Schedule cronjobs*:
   `*/5 * * * * /home/tc/watchdog.sh`), which also enables `crond` at boot.

The program attaches to squeezelite and finds the board by its USB id (`2341:1002`), since a
replugged board may come back as `ttyACM1` instead of `ttyACM0`; a fixed path can be given as
an argument instead. It notices an unplug even while idle and retries every 2 s until the
board is back. When nothing is
playing it sends no data and the Arduino blanks the matrix (only a corner dot blinks).

### Track titles

After 5 s of each new track the matrix scrolls "Artist - Title" once, then returns to the
spectrum. `vis2serial` gets the titles from LMS's CLI on `localhost:9090` (enabled by
default), so they work for local files, streaming services, radio and AirPlay via
ShairTunes2W. If LMS is unreachable the spectrum keeps running without titles. Options:

| Option | Default | Meaning |
|---|---|---|
| `-r N` | `1` | passes per track, `0` turns titles off |
| `-d N` | `5` | seconds of spectrum before the title |
| `-s N` | `37` | scroll speed in pixels per second |
| `-t TEXT` | | scroll `TEXT` at start-up (after the delay), for testing |

e.g. `USER_COMMAND_1="/home/tc/vis2serial -r 1 -s 45"`. Text is shown in ISO-8859-1 (the
font's character set) plus the Polish letters, drawn by the sketch; other characters are
folded to ASCII or shown as `?`.

### Volume scaling

Bar height adapts automatically to the playback volume (AGC): the top row is the loudest
level of the last 5 s, so only peaks reach it and quieter passages visibly drop until the
window catches up. Tunables (AGC window, band range, dynamic range, fall speed) are
constants at the top of `vis2serial.c`.

### Updating the sketch remotely

Compile on any machine, copy the `.bin` and run the flasher on the Pi. It needs the
`arm-linux-gnueabihf` build of bossac 1.9.1-arduino5 from the
[Arduino package index](https://downloads.arduino.cc/packages/package_index.json)
saved as `/home/tc/bossac`.

```sh
arduino-cli compile -b arduino:renesas_uno:unor4wifi --output-dir build vumeter
scp build/vumeter.ino.bin vumeter/pi/flash-arduino.sh tc@<pcp-host>:/home/tc/
ssh tc@<pcp-host> ./flash-arduino.sh vumeter.ino.bin
```

The script stops `vis2serial`, reboots the board into its bootloader (1200-bps
touch), flashes it, and starts `vis2serial` again.

### AirPlay

pCP's own AirPlay receiver, shairport-sync, plays straight to the DAC and bypasses
squeezelite, so nothing would be visualized. Instead, receive AirPlay in LMS/Lyrion
with the **ShairTunes2W** plugin: it makes every LMS player an AirPlay target and streams
the audio through squeezelite like any other source, so the existing visualizer export
just works. No extra code, and nothing of ours in the audio path.

1. LMS → *Settings → Manage Plugins*: install **ShairTunes2W** (by philippe44, listed in
   the default plugin repository) and restart LMS.
2. pCP → *Shairport-sync*: set it to **No**, otherwise the player shows up twice in the
   AirPlay list.
3. On the iPhone/Mac, pick the player name from the AirPlay menu.

Trade-offs vs shairport-sync: AirPlay 1 only (same as pCP's `ap1` mode, no AirPlay 2
multi-room or Siri), extra latency from LMS/squeezelite buffering, and AirPlay depends
on LMS being up. To undo, re-enable shairport-sync in pCP and uninstall the plugin.

Alternative considered: tapping shairport-sync's ALSA output with an ALSA `meter` PCM and
a custom scope plugin. It works without LMS, but puts our code inside the audio process
and needs a boot-time guard so a broken plugin can't stop playback — more risk for the
same result.

### Limitations

- Visualizes playback through **squeezelite** only (LMS/Lyrion, including AirPlay via
  ShairTunes2W). Bluetooth and shairport-sync bypass squeezelite.
- Shared-memory offsets match 32-bit pCP (armv7); the header layout differs on a 64-bit system.

## Serial protocol (115200 bps)

| Frame | Bytes |
|---|---|
| Data | `0xFF`, L, R, b0…b11 — values 0…253 |
| Mode | `0xFE`, `0` = stereo VU / `1` = spectrum (default) |
| Text | `0xFE`, `2`, repeats, speed (px/s), length (1…160), text bytes |

Payload values stop at 253 so the `0xFE`/`0xFF` markers never appear inside a frame. Text
bytes are ISO-8859-1, except that `0x80`…`0x8F` carry the Polish letters
`ĄĆĘŁŃŚŹŻąćęłńśźż` and the sender never emits `0xFE` (þ is folded to `t`).

The sketch never writes back. If the host stops reading, the R4 WiFi USB bridge
appears to stall in both directions until the board is power-cycled.
