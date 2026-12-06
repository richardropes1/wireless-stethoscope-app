# Wireless Stethoscope — laptop app + USB bridge

A Windows 11 laptop app for a four-channel wireless automotive stethoscope
(ChassisEAR-style). Four piezo pods stick to the suspect components, send
their audio to a USB bridge over ESP-NOW, and the app lets you **see and
hear** the noise on your laptop: a live spectrum per channel, a scrolling
waveform for the selected channel with automatic peak marking, and WAV
recording of all four channels.

## What you need

- The four pods (ESP32 + piezo disc + preamp — see the build plan).
  The pod firmware is unchanged: it broadcasts ESP-NOW packets of 200
  8-bit samples at 16 kHz, one packet per pod, with `POD_ID` 1–4.
- The bridge: an ESP32-WROOM-32U board (the one with the external
  antenna) flashed with `firmware/bridge/bridge.ino`, plugged into the
  laptop by USB.
- A Windows 11 laptop and a pair of wired headphones.

## Install

1. Download `WirelessStethoscope.exe` from the
   [latest release](../../releases/latest). No install — just run it.
2. If Windows asks for a driver when you plug the bridge in, install
   the USB serial driver for the ESP32 board (CH340 or CP210x — the
   driver matches the small USB chip on your board).
3. Plug the bridge in, run the app, press **Detect bridge** (or pick
   the COM port) and press **Connect**.

## Using it

- **Channel panels** — one per pod. Click a panel to listen to it and
  to show it on the big waveform. The label (e.g. `FL hub`,
  `Alternator`) is editable and saved automatically.
- **Spectrum** — live frequency display per channel. A bearing whine
  shows as a peak that rises with speed; the peak frequency is shown
  under each spectrum.
- **Waveform** — the selected channel, scrolling, last 10 seconds,
  time along the bottom (0 = now). Peaks above the threshold slider
  are marked with a vertical line and logged in the peak-event list
  with the wall-clock time and peak level.
- **Peak events** — e.g. `21:14:32 — CH2 (Alternator) peak 87%`.
  While recording, each event also shows its offset into the
  recording (`rec +00:42`), so you can find the same knock in the WAV.
- **Record** — records all four channels to timestamped WAV files in
  `recordings/<date_time>/`, plus an `events.txt` with the recording
  start time and every peak event. Recording start is also logged in
  the app's event list.
- **Volume** — laptop headphone volume for the selected channel.

## Bridge serial protocol

921600 baud, 8-N-1. The bridge forwards each ESP-NOW packet as:

```
0xAA 0x55 | podId (1-4) | seq (0-255, wraps) | 200 x 8-bit samples
```

Samples are unsigned, centred at 128, sampled at 16 kHz. The bridge
prints `BRIDGE READY` on startup. The pods' own packets carry no
sequence number — the bridge adds one per pod so the app can count
dropouts.

## Project layout

```
app/app.py                     The laptop app (PyQt6)
app/protocol.py                Serial frame parsing + channel data (Qt-free)
app/recorder.py                WAV recording + event log (Qt-free)
requirements.txt               Python dependencies (pyqt6, pyqtgraph, pyaudio, numpy, pyserial)
firmware/bridge/bridge.ino     USB bridge firmware (Arduino, ESP32)
tools/simulate_bridge.py       Fake bridge: run the app with no hardware
.github/workflows/             Windows .exe build (PyInstaller)
```

## Try it with no hardware

```bash
pip install pyqt6 pyqtgraph numpy pyserial
python tools/simulate_bridge.py --pty   # prints a virtual port, e.g. /dev/pts/3
python app/app.py                       # pick that port, press Connect
```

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
