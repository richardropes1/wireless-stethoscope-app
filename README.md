# Wireless Stethoscope — laptop app + USB bridge

A Windows 11 laptop app for a four-channel wireless automotive stethoscope
(ChassisEAR-style), branded **Revolution Remaps**. Four piezo pods stick
to the suspect components, send their audio to a USB bridge over ESP-NOW,
and the app lets you **see and hear** the noise on your laptop: a live
spectrum per channel, a scrolling waveform for the selected channel with
automatic peak marking, and WAV recording of all four channels. The bridge
is also an OBD hub: plug a Bluetooth ELM327 dongle into the car's OBD
port and engine speed, road speed, temperatures and more appear on the
same dashboard, on the same clock as the audio — so a noise can be
matched to revs, speed and temperature.

## What you need

- The four pods (ESP32 + piezo disc + preamp — see the build plan).
  The pod firmware is unchanged: it broadcasts ESP-NOW packets of 200
  8-bit samples at 16 kHz, one packet per pod, with `POD_ID` 1–4.
- The bridge: an ESP32-WROOM-32U board (the one with the external
  antenna) flashed with `firmware/bridge/bridge.ino`, plugged into the
  laptop by USB.
- A Windows 11 laptop and a pair of wired headphones.
- (Optional, for OBD) a Bluetooth ELM327 dongle — tested with the
  Vgate iCar2. Plug it into the car's OBD port, ignition on, and the
  bridge finds it by name and pairs itself (PIN 1234).

## Install

1. Download `WirelessStethoscope.exe` from the
   [latest release](../../releases/latest). No install — just run it.
2. If Windows asks for a driver when you plug the bridge in, install
   the USB serial driver for the ESP32 board (CH340 or CP210x — the
   driver matches the small USB chip on your board).
3. Plug the bridge in, run the app, press **Detect bridge** (or pick
   the COM port) and press **Connect**.

## Dashboard

The dashboard is a flexible tile grid — add, close and expand panels
to suit the job. Up to 6 panels at once; a single panel alone works
too. The layout is saved automatically and restored next time.

- **Pod tiles** — one per pod (CH1–CH4). Live spectrum, level meter,
  packet rate and dropout count, peak frequency. Click a tile to
  listen to it and to show it on the big waveform. The label (e.g.
  `FL hub`, `Alternator`) is editable and saved automatically.
- **OBD gauges** — engine speed (rpm), vehicle speed (mph), coolant
  temp, intake air temp, throttle position, engine load, fuel pressure,
  manifold pressure, MAF. Add them from **+ Add panel → OBD gauge**.
  With no dongle around they show "No OBD data yet" and the app works
  fine without them.
- **Expand** — any tile's **Expand** button fills the dashboard with
  just that panel (e.g. just Pod 1 and engine rpm side by side);
  **Restore** goes back to the full grid.
- **Scrolling** — on a smaller laptop screen (e.g. 1366x768) the
  dashboard scrolls: the header and controls bar stay fixed at the
  top, and the mouse wheel or the scrollbar on the right reaches the
  waveform and peak-event list at the bottom. Each tile has a coloured
  top edge in its channel/gauge colour, and the waveform trace follows
  the selected channel's colour.

## Using it

- **Spectrum** — live frequency display per channel. A bearing whine
  shows as a peak that rises with speed; the peak frequency is shown
  under each spectrum.
- **Waveform** — the selected channel, scrolling, last 10 seconds,
  time along the bottom (0 = now). Peaks above the threshold slider
  are marked with a vertical red line and logged in the peak-event list
  with the wall-clock time and peak level.
- **Peak events** — e.g. `21:14:32 — CH2 (Alternator) peak 87% @ 2,400 rpm, 92°C, 62 mph`.
  The OBD values at that moment are quoted on every event. While
  recording, each event also shows its offset into the recording
  (`rec +00:42`), so you can find the same knock in the WAV.
- **Record** — records all four channels to timestamped WAV files in
  `recordings/<date_time>/`, plus an `events.txt` with the recording
  start time and every peak event, and — when the dongle is connected —
  an `obd.csv` with the same readings on the same clock. Recording
  start is also logged in the app's event list.
- **Volume** — laptop headphone volume for the selected channel.
- **OBD pill** (top right) — `OBD connected` (green) while readings
  are arriving, `OBD searching…` while the bridge looks for the
  dongle, `No OBD` when there is no dongle around.

## Bridge serial protocol

921600 baud, 8-N-1. The bridge forwards each ESP-NOW packet as:

```
0xAA 0x55 | podId (1-4) | seq (0-255, wraps) | 200 x 8-bit samples
```

Samples are unsigned, centred at 128, sampled at 16 kHz. The bridge
prints `BRIDGE READY` on startup. The pods' own packets carry no
sequence number — the bridge adds one per pod so the app can count
dropouts.

Between audio frames the bridge sends short text lines the app's
parser skips past, so they never disturb the audio stream:

```
#OBD RPM=2400 SPD=62 CLT=92 IAT=21 TPS=34 LOAD=45 FP=380 MAP=98 MAF=12.3
#OBDSTAT CONNECTED | SEARCHING | NO_DONGLE | ERROR
```

Values are the raw ELM327 units: RPM rev/min, SPD km/h, CLT/IAT °C,
TPS/LOAD %, FP/MAP kPa, MAF g/s. The app converts km/h to mph for
display; the recording CSV keeps the raw units. The same readings go
out on the bridge's Wi-Fi WebSocket as JSON (`{"obd":{...}}` /
`{"obdstat":"..."}`) for the tablet UI.

## Flashing the bridge

First flash (or any update): open `firmware/bridge/bridge.ino` in the
Arduino IDE, board **ESP32 Dev Module**, ESP32 board package **2.x, 3.x
or 4.x**, then Upload with the board plugged in over USB. The OBD code
handles the BluetoothSerial API change in core 4.0 as well as the older
API in 2.x/3.x, so any of those cores compiles it. **Partition scheme:
pick Tools > Partition Scheme > "Huge APP (3MB No OTA/1MB SPIFFS)"** —
the firmware is ~1.7 MB (Wi-Fi + Bluetooth + web server + embedded web
UI) and does not fit the default 1.25 MB app partition. Extra libraries
(Library Manager): **ESPAsyncWebServer** and **AsyncTCP** (both by
me-no-dev — match the major version to your ESP32 core: core 3.x →
3.x libraries, core 2.x → 1.2.x / 1.1.x). `BluetoothSerial` is part of
the ESP32 core — no extra library needed.

The bridge is also a Wi-Fi access point ("Stethoscope") serving the
tablet web UI at http://192.168.4.1/ — see `web/` in the repo history
(tablet build currently paused; the laptop app is the live one).

**Pairing the Vgate iCar2 dongle:** plug the dongle into the car's
OBD port and switch the ignition on. The bridge scans for it by
Bluetooth name ("Vgate" / "OBDII"), pairs with PIN 1234, sends the AT
init (ATE0, ATL0, ATSP0) and polls Mode 01 PIDs in rotation: RPM 0x0C,
speed 0x0D, coolant 0x05, intake 0x0F, throttle 0x11, load 0x04, fuel
pressure 0x0A, manifold 0x0B, MAF 0x10. PIDs the car doesn't support
are dropped from the rotation automatically. If the dongle isn't
there, the bridge reports `NO_DONGLE` and retries every 10 seconds —
the stethoscope side keeps working.

## Project layout

```
app/app.py                     The laptop app (PyQt6, branded dashboard)
app/logo_b64.py                Revolution Remaps logo, embedded (base64)
app/protocol.py                Serial frame + OBD parsing, channel data (Qt-free)
app/recorder.py                WAV + OBD CSV recording, event log (Qt-free)
requirements.txt               Python dependencies (pyqt6, pyqtgraph, pyaudio, numpy, pyserial)
firmware/bridge/bridge.ino     USB bridge firmware (Arduino, ESP32) — audio + Wi-Fi + OBD hub
tools/simulate_bridge.py       Fake bridge: run the app with no hardware (--no-obd to test without OBD)
tools/mock_elm327.py           Fake ELM327 dongle on a virtual serial port (OBD testing)
tests/test_protocol.py         Headless protocol/recorder tests (audio + OBD)
tests/test_obd.py              Mock-ELM327 end-to-end test (AT init + PID polling)
tests/test_gui.py              Offscreen GUI test (tiles, OBD tiles, recording, screenshot)
.github/workflows/             Windows .exe build (PyInstaller)
```

## Try it with no hardware

```bash
pip install pyqt6 pyqtgraph numpy pyserial
python tools/simulate_bridge.py --pty   # prints a virtual port, e.g. /dev/pts/3
python app/app.py                       # pick that port, press Connect
```

The simulator also emits OBD lines (RPM, speed, temps…) so the OBD
tiles and peak-event suffixes work with no car attached; use
`--no-obd` to test the no-dongle path. `tools/mock_elm327.py` is a
fake dongle for testing the OBD parsing end to end — see
`tests/test_obd.py`.

## Build from source / build the .exe

```bash
pip install -r requirements.txt
python app/app.py                       # run from source
pyinstaller --onefile --windowed --name WirelessStethoscope app/app.py
```

Pushing to `main` also builds the .exe automatically (GitHub Actions,
`windows-latest`, Python 3.11) and publishes it as a release.

## Troubleshooting

- **No bridge found** — check the USB lead, check Windows installed the
  CH340/CP210x driver (Device Manager → Ports), and make sure no other
  program (Arduino IDE serial monitor) has the port open.
- **No sound** — the app needs working laptop speakers/headphones. If
  PyAudio cannot open the output it says so in the status bar; spectra,
  waveform and recording still work.
- **Choppy audio / dropouts** — keep the bridge high on the dash, not
  in the footwell; the ESP-NOW link is 2.4 GHz and a car body attenuates
  it. Dropouts are counted per channel in the app.
- **One pod much louder than the others** — match the pod gain presets
  with the coin-drop test from the build plan.
- **OBD tiles say "No OBD data yet"** — check the dongle is plugged
  in with the ignition on (the Vgate's light should be on), and that
  the bridge is within a few metres of it. The pill top-right shows
  what the bridge is doing: `OBD searching…` means it hasn't found
  the dongle yet; `OBD error` means it found it but the link dropped —
  it retries on its own. Cheap clone dongles can be flaky; the Vgate
  iCar2 is a proper ELM327.
- **OBD values look wrong** — oil pressure is generally not available
  over OBD on most cars (usually just a warning switch), and OBD
  updates a few times a second — plenty for matching a noise to revs
  or temperature, not for split-second signals.
