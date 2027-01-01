# Exercise bike controller (ESP32)

An open replacement controller for an Echelon Connect exercise bike, and possibly other spin bikes with the same connectors and sensors.

## Goal

Replace the bike's original controller with an inexpensive ESP32 board that you can build, repair and change yourself, while keeping the bike's own motor, sensors, knob, power adapter and plugs.

It gives you:

- **Motorised resistance**, set with the bike's knob or by a phone or tablet app.
- **Bluetooth (FTMS indoor bike)**: speed, cadence, distance, resistance and estimated power for apps such as QZ. Apps can also set the resistance, directly or from a road grade.
- **A web page on your home Wi-Fi** (`http://bike.local`) for live values, settings, calibration and a log.

## Companion app: QZ (qdomyos-zwift)

This firmware is designed to work together with **[QZ (qdomyos-zwift)](https://github.com/cagnulein/qdomyos-zwift)**, a companion project. The bike sends its numbers to QZ over Bluetooth, and QZ can show them, change the resistance, and pass everything on to Zwift and other training apps.

QZ is a separate project by cagnulein, with its own licence and support. For downloads and help, see its page: <https://github.com/cagnulein/qdomyos-zwift>

## Project status: read this first

- This is a **hobby prototype**. The firmware has been developed with one Echelon Connect bike and a bench rig. **The circuit board has not yet been built or tested.**
- Other bikes, including other Echelon models, may use different wiring. **Check yours with a meter before plugging in.**
- **Power figures are estimates.** The bike has no power meter.
- Expect to lose the original console's functions. Fitting this may void your warranty.
- Not affiliated with or endorsed by Echelon. Use at your own risk.

## Check that your bike is compatible

Unplug the bike and disconnect the original controller. You should find:

**Main connector: 9-pin Molex SL** (the board uses header 0705430008)

| Pin | Signal |
|---|---|
| 1, 2 | 9 V AC from the bike's power adapter |
| 3 | Speed sensor |
| 4 | Ground |
| 5 | 3.3 V to the position sensor (potentiometer) |
| 6 | Position sensor wiper |
| 7 | Position sensor ground |
| 8, 9 | Resistance motor |

**Knob: 3-pin JST-XH** (signal, ground, signal)

Before connecting anything:

1. Find the pin 1 end by locating the 9 V AC pair. Do not rely on wire colours.
2. With the adapter unplugged, check there is **no continuity between the AC pins (1, 2) and the ground pins (4, 7)**. If there is, do not use this board.
3. Measure the motor, between pins 8 and 9. The reference bike measures 18 ohms. A much lower value may overload the motor driver.
4. Check the speed sensor: the reference bike has one magnet on the crank.

## What you need

| Item | Notes |
|---|---|
| ESP32 WROOM development board, **30 pins**, 4 MB | ESP32-C3, S2 and S3 boards do not fit and are not supported |
| Controller board | Zip the files in `hardware/gerbers/` and order from a PCB maker, or hand-wire it using `hardware/bike_perfboard_wiring.pdf` |
| Components | See `hardware/bike_parts_list.pdf` |
| Box | ABS, about 125 x 100 x 60 mm, with a button and LED on the lid |
| Computer and USB **data** cable | For installing the firmware |

![Board layout](docs/images/board.png)

On the board:

- **J1**: the bike's 9-pin plug. **J2**: the knob.
- **J3**: lid button. You need it if the board is in a closed box: the button confirms changes, starts calibration, clears faults and opens the Wi-Fi setup. **J4**: lid LED (optional; pin 1 is +). Leave D6 off if you use J4.
- **JP1**: jumper **off** puts a 12 ohm resistor (R9) in series with the motor, limiting its current. Jumper **on** bypasses it. Start with it off.

**Motor power must match this jumper.** The firmware starts at 40 %, which is likely too low to move the motor on this board, especially with JP1 off. After first start, press **Recalibrate** on the web page: it asks for the motor power first. As untested starting points: about **80 %** with JP1 off, or **55 %** with JP1 on. Do not use the JP1-off figure with JP1 on.

**Before ordering boards,** do the fit checks in `hardware/kicad/README.txt` (ESP32 row spacing, connector, fuse, capacitor and 5 V converter sizes).

## 1. Install the firmware

Do this before connecting the board to the bike.

**Web installer:** open **[the install page](https://dilbert66.github.io/exercise-bike-controller/)** in Chrome or Edge on a computer, plug in the ESP32 and click **Install**. Choose to erase on a new board; do not erase when updating.

If it says **"Failed to initialize"**:

- Hold the board's **BOOT** button, click **Install**, and let go once the progress starts.
- Close any other program that uses the port, such as a serial monitor.
- Try another USB port, directly on the computer rather than through a hub, and another **data** cable.

To publish your own copy of the install page, see `docs/web-installer.md`.

**Or Arduino IDE:** first install the Bluetooth library: **Tools > Manage Libraries**, search for **NimBLE-Arduino** (by h2zero) and install it (tested version: 2.6.1). The web installer does not need this step.

Then open `exercise_bike_controller/exercise_bike_controller.ino` and select:

- Arduino-ESP32 core 3.x (tested build: 3.3.13)
- Board: **ESP32 Dev Module**
- Partition scheme: **Huge APP**
- Flash mode: **DIO** (some boards restart endlessly with QIO, the default)

## 2. Fit it to the bike

1. Unplug the bike's power.
2. Remove the original controller. Keep it, so you can go back.
3. Plug the 9-pin and 3-pin connectors into the board.
4. Mount the box where sweat cannot drip into it, with the cable entries protected.
5. Get off the bike and keep hands clear of the resistance mechanism, then plug in the power.

## 3. First start

1. The light blinks fast for **10 seconds**. Press the button (or turn the knob) to cancel.
2. **The resistance motor then calibrates itself.** Watch it, and unplug the power if it strains against a stop.
3. The bike creates a Wi-Fi network called **Bike-Setup** (password `bikesetup`).
4. Join it with your phone. If the setup page does not open by itself, browse to `http://192.168.4.1`.
5. Choose your home network (2.4 GHz only), enter the password, press **Connect and save**, then **Finish and restart the bike**.
6. Back on your home Wi-Fi, open **http://bike.local** (or the address the setup page showed).
7. **Change both passwords** under *Button and passwords*.
8. Press **Recalibrate** at the top of the page, **set the motor power** it asks for (see the JP1 note above) and press the button on the bike **once**. It is normal for the first calibration (step 2) to fail if the motor could not move.

No Wi-Fi? Choose **Bluetooth only, do not ask again**.

<img src="docs/images/wifi-setup.png" width="360" alt="Wi-Fi setup page">

## Everyday use

| Action | Result |
|---|---|
| Turn the knob | Resistance up or down. While an app sets the hills: the whole ride harder or easier (see [Apps and Bluetooth](#apps-and-bluetooth)) |
| Press the button once | Go to mid-range, clear a fault, or confirm a change asked for on the web page |
| Hold the button while switching on | Open the Wi-Fi setup |
| Hold it for 10 seconds while switching on | Also reset the passwords |

**Apps:** in QZ (or another app that supports FTMS bikes), search for a bike called **ESP32 Bike**. You do not need to pair it in the phone's Bluetooth settings first.

## The web page

*The screenshots show the real pages with sample values.*

Anything that could move the motor unexpectedly or change the safety limits has to be **confirmed with the button on the bike**. Messages appear in a bar at the bottom of the screen, wherever you have scrolled to.

<img src="docs/images/web-confirm.png" width="360" alt="Confirmation request">

### Right now

Live speed, cadence, resistance, estimated power, sensor position, Bluetooth and Wi-Fi status.

<img src="docs/images/web-status.png" width="360" alt="Live values">

### Safety limits

How far the motor may travel. The sensor reading is in "counts" from 0 to 4095. Change these only if you know your sensor's safe range, then recalibrate.

<img src="docs/images/web-limits.png" width="360" alt="Safety limits">

### Calibration

At the top of the page: whether the bike is calibrated, its low and high end, and the last result.

Recalibrate after changing limits or repairing the resistance mechanism. The page asks for the motor power, then you press the button on the bike **once**. The page counts down 10 seconds (pressing again or turning the knob cancels), then the motor moves for up to a minute. Keep off the bike. The bike does not restart.

**Fine tune** sets the low or the high end by hand, also past what the calibration found, but never past the [safety limits](#safety-limits). Choose the end and press the button on the bike. The motor goes there: move it with the page buttons, the arrow keys or the knob, and press the button again to save it. The other end stays as it is. Recalibrating keeps an end you set this way, unless you untick that on the page.

The calibration cannot feel where the resistance starts to change. On the reference bike the motor can move past the lightest point, where nothing changes any more. If the lowest settings all feel the same, use **Fine tune** to set the low end where it starts to get heavier.

<img src="docs/images/web-recalibrate.png" width="360" alt="Recalibrate">

### Apps and Bluetooth

What the bike reports to apps. The defaults are a good start. Saved without confirmation.

**Keep knob turns while an app sets the hills** (on by default): when an app sends the road grade, a turn of the knob is added to it, until you turn it back or the app disconnects. Switch it off if the app should always decide.

During such a ride the page shows both parts, for example *app 22 % + knob 5 % = 27 %*. **Make this my normal** saves the knob part, so every later app ride starts from there. You can also type it in as **My normal for app hills** (0 = standard). It is only used while knob turns are kept.

<img src="docs/images/web-apps.png" width="360" alt="App settings">

### Button, passwords and motor tuning

<img src="docs/images/web-options.png" width="360" alt="Options and motor tuning">

### First-time setup and factory reset

At the bottom of the page. **Factory reset** erases the setup, the limits and the calibration. It keeps the Wi-Fi details and the motor power.

First-time setup is only for a different bike: a bike like the reference one does not need it. Use it if your motor, sensor, knob or magnets differ.

<img src="docs/images/web-wizard.png" width="360" alt="Setup wizard">

### Live log

Shows what the bike is doing and accepts commands (type `help`). Use **Download** when asking for help.

<img src="docs/images/web-log.png" width="360" alt="Live log">

## Troubleshooting

| Problem | Try |
|---|---|
| Motor hums or does not move | Check JP1 and the wiring. Press **Recalibrate** and raise the motor power it asks for by 5 to 10 at a time. With JP1 off the motor gets less power. |
| Motor is fast, hot or overshoots | Lower **Motor power**, or raise **Braking** |
| Calibration stops short | Read the message under *Calibration*. See *Travel range* and *Highest safe position*. |
| Motor stopped with a fault | Press the button once. Check the log before riding. |
| No speed or cadence | Check the magnet position and the gap to the sensor |
| `bike.local` does not open | Use the IP address (your router lists it) |
| Forgot Wi-Fi or password | Hold the button while switching on (10 seconds also resets passwords) |

## Project layout

| Path | Contents |
|---|---|
| `exercise_bike_controller/` | Firmware (Arduino sketch) |
| `web/` | Install page and compiled firmware |
| `tools/build.sh` | Rebuilds `web/` from the sketch (needs `arduino-cli`, the ESP32 core and the NimBLE-Arduino library) |
| `.github/workflows/` | Builds and publishes the install page on GitHub |
| `hardware/` | KiCad project, Gerbers, schematics, parts list, perfboard wiring, enclosure sketches |
| `tests/` | Compile check and simulation against stand-in libraries |
| `docs/` | Notes for developers (start with [NOTES.md](docs/NOTES.md)), history, installer notes and pictures |
| `COPYING.LESSER`, `COPYING` | Licence texts |

## How this was made

Dilbert66 designed and tested this project with the help of [Claude](https://claude.com), an AI assistant made by Anthropic. Claude helped write the firmware, the board design and this documentation.

The firmware has been tried on one Echelon Connect bike and a bench rig. The circuit board has not been built yet, and no independent engineer has reviewed the design. Check the schematic and the safety limits yourself before you build it.

## Licence

Copyright (C) 2026 Dilbert66

This project, including the firmware, the hardware design files and the documentation, is free: you can redistribute it and/or modify it under the terms of the GNU Lesser General Public License, version 3 of the License, or (at your option) any later version, as published by the Free Software Foundation.

It is distributed in the hope that it will be useful, but **without any warranty**; without even the implied warranty of merchantability or fitness for a particular purpose. See [COPYING.LESSER](COPYING.LESSER) for the details. It adds permissions to the GNU General Public License, which is in [COPYING](COPYING).

The compiled firmware in `web/firmware/` also contains the Arduino-ESP32 core and its libraries, and [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) (Apache License 2.0). They have their own licences.
