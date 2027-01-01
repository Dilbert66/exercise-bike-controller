# Project notes

Read this file (rules, current state, open issues) and [HISTORY.md](HISTORY.md) (how it got here) before changing anything. Paths are from the
top folder of the project.

## Build and test

- Firmware: `exercise_bike_controller/exercise_bike_controller.ino` (the only source). Raise `FIRMWARE_TAG` in it on every release.
- Compile check without hardware: `tests/check.sh`
- Installer: `tools/build.sh` compiles the firmware into `web/firmware` (needs arduino-cli, Arduino-ESP32 core 3.3.13 and the library
  NimBLE-Arduino 2.6.1; the versions are also in `.github/workflows/build.yml`). GitHub runs it on every push to `main`, so the copy in the
  repository can be older than the published one.

## Keep these behaviors

- Safety limits, recalibration, options/password changes, setup start and factory reset need confirmation at the bike.
- The motor is never left running while a web request blocks.
- The motor only calibrates after a cancelable 10 s warning. On a new bike this happens at the start, before the radios; a recalibration
  runs in the same session, without answering web requests while the motor moves.
- Fine tune may move the ends past the calibrated ones, but never past the hard limits minus their allowances. It starts only after a
  press at the bike.
- Wi-Fi setup never interrupts a ride.

## Goal

Others can build this and install it on the same bike model (Echelon Connect, EX-4S style), using the bike's
existing connectors and sensors, with a one-click web installer and a custom board.

## Setup

- ESP32 WROOM 30-pin devkit, 4 MB, Arduino-ESP32 core 3.x, "Huge APP" partition.
- Test rig: 9 V battery (about 7.5 V on the L293D), motor power 92, Arduino IDE on Linux, nRF Connect and QZ Fitness.
- PCBs ordered through JLCPCB; the builder is in Canada.
- Plan: hand-wired perfboard prototype first (`hardware/bike_perfboard_wiring.pdf`, at least 40 x 32 holes).

## Pins

MOTOR_A 32, MOTOR_B 33, ENABLE 22, POT 34, ENC_A 18, ENC_B 19, ENC_SW 23, speed sensor 4, LED 2.

## Connectors

- J1 (Molex SL 9-pin 0705430008): 1,2 9 V AC; 3 speed; 4 GND; 5 3V3; 6 pot wiper; 7 pot GND; 8 motor OUT2; 9 motor OUT1
- J2 (JST-XH 3-pin, knob): 1 GPIO19; 2 GND; 3 GPIO18. Its grooves face the board edge, so pin 1 is the end nearest J1
- J3 lid button (parallel to SW1; needed in a closed box); J4 lid LED (parallel to D6; pin 1 +)
- JP1: on = bypass R9; off = 12 ohm in series with the motor
- Test points (rev E): TP1 position signal at GPIO34, TP2 ground next to it, TP3 3.3 V, TP4 motor supply (VMOT)
- R10, R11 (rev E): 10k from the two knob signals to 3.3 V, on the connector side of R6 and R7

## Power and motor

- Bike supply 9 V AC (rated 3 A), bridge rectified. Motor supply estimated at 10-12 V DC; not measured.
- Motor measures 18 ohm. The original console put about 3.1 V on it.
- Rig readings at 7.59 V supply: 90 % power gave 2.8-3.0 V at the motor; 75 % did not move it at the low end.
- Firmware default motor power is 40 %, probably too low for the new board. Untested starting points:
  about 80 % with JP1 off, 55 % with JP1 on.

## Calibration and firmware defaults

- Finds the low end, then adds the travel range (2430 counts; 0 = find both ends). Counts are 12-bit ADC, 0-4095.
- Safe limits 30 to 3400; stopping allowance 170 low, 80 high.
- PWM mode. Apps see and send resistance 0-100. Power is estimated from a measured Echelon table
  (its levels 1-32 are assumed to spread evenly over 0-100 %).
- Settings saved from the web page override compiled defaults.

## Open items

1. Moving down, the pot reads about 40-75 counts low while driven. r35 helps; a stop-then-continue remains.
   Untested ideas: down braking 150 -> 80; a separate wire for pot ground; per-direction correction.
2. One "moving the wrong way" fault at target 200, cause unknown. Watch the shaft if it recurs.
3. Echelon level mapping: needs the wiper voltage at the original console's levels.
4. r36 (supported ranges and training status over Bluetooth) not yet checked in nRF Connect.
5. README wants a photo of a finished install.
6. The setup wizard's pulse counting still uses the short 30 ms filter (the r39 speed fix does not apply there).
7. Motor erratic while settling on downward moves: corrected for in r41, but the cause is still open. Seen in
   the logs of 31 December (r39, and the r36 copy before it), with the pedals still and turning.
   - The position reads low while the motor is powered, in both directions: on 3 of 3 upward starts it first fell by
     about 40-95 counts. So downward moves stop early, the reading rises again, and they end about 35-60 counts short.
   - An error left near DEADBAND_START (80) lets noise or drift start another move. Worst case: target 1200 hunted for
     about 5 s between 1171 and 1290. Upward moves are one smooth run, ending about 35-45 counts too high.
   - Cause not found. The owner measured that neither the sensor's 3.3 V supply nor the ground difference changes much
     while driving (a meter can miss short dips). Battery 7.5 V, motor power 92 %.
   - r40 learns, per direction, how far from the target a move ends, and cuts the next move earlier or later by that much.
     Kept in RAM, so the first two moves or so each way after a restart are less exact. A settled bike now goes by an
     averaged error, so single noisy readings do not start a move. On the bike, 31 December: downward moves are one
     smooth run ending within about 5 counts (correction steady at 62-69), no hunting. Upward moves ended 22-46 off.
   - r39 ended upward moves 23-44 too high almost every time, whatever the speed, so a steady correction should do. r40
     judged a stop before the bike stood still and corrected too much after each one. r41 waits for standstill and
     corrects gently after the first two moves (fast again if two moves in a row miss the same way).
   - r41 on the bike, 31 December: after the first two moves each way, upward moves ended 2-20 off (one 44 short at the
     high limit) and downward moves 6-22 too high, without hunting or faults. Upward moves need less correction near the
     high end. Good enough.
   - r42 saves the learned corrections in flash 5 s after a move, if they changed by 5 or more, and loads them at start.
     They are forgotten when motor power, minimum power, braking or motor direction change, by `lagreset` and by a factory
     reset. A new battery is not noticed as such: it relearns while moving. On the
     bike, 31 December: after a power cycle it loaded up +57, down +74; the first moves were single runs ending 25 too low
     (up) and 6 too high (down), and the new values were saved.

## Before ordering or plugging in

- Fit checks in `hardware/kicad/README.txt`; run the electrical rules check.
- On the bike harness: no continuity between J1 ground pins (4, 7) and AC pins (1, 2).

## Verification status

- Board rev E (1 January 2027: R10, R11, TP1 to TP4): electrical rules 0 errors; design rules 0 unconnected pads, 0 differences from the
  schematic, and only 30 warnings that footprints differ from the KiCad 10 library copies. Never built. The perfboard drawing is still the
  rev D circuit, without these parts; it works without them.
- Firmware: `tests/check.sh` passes its 7 option combinations against stand-in libraries. This is not a real
  ESP32 build. The simulation scenarios in `tests/` were not re-run for this hand-off, and one `jerk` case is
  expected to fail (its target is beyond the 3400 limit). Run them from inside `tests/` with `build.sh`.
- Web installer: the GitHub workflow publishes it, and it installed r36 on a real board, which then restarted
  endlessly (flash mode QIO). r37 is built with DIO to fix that: on 29 December 2026 it started normally on
  that board (checked up to the Wi-Fi setup screen) and installed from the web page. The board's USB
  connection had been dropping; the install worked after changing the USB port and holding BOOT.
- r38 (the "Find networks" search on the setup page) passes the simulated setup tests, and the owner reported on
  29 December 2026 that it works well on a real board, installed from the updated
  [install page](https://dilbert66.github.io/exercise-bike-controller/).
- r39 (r38 plus the speed fix) passes `tests/check.sh` and all simulation scenarios except the expected `jerk` case.
  Run the scenarios one at a time: they share `/tmp/bike_flash.dat`.
- r39 on the bike, 31 December 2026: a ride mostly at 76-93 rpm (123 pulses, 615 m) had no speed drop-outs or jumps,
  also while the motor moved. The motor still settles badly on downward moves (open item 7).
- r42 with an app sending road grades, 31 December 2026: 86-94 rpm without drop-outs, all logged requests answered with
  success, resistance followed the grade (small upward steps ended up to 45 counts too high). Each knob turn was undone by
  the app's next grade; r43 keeps it as a difference on top of the grade (web page option, on by default). The option
  passes the simulation (`tests/knobgrade.inc`) and worked on the bike in the r45 ride below.
- r44 shows the app and knob parts on the web page and can save the knob part as the owner's normal (`grdAdj`, added to every
  grade, only while the knob option is on). Passes the simulation and a check of the page with made-up data; for the bike see the r45 ride below.
- r44 on the bike, 31 December 2026, app connected and several browsers open: the web page showed no settings. About 14 kB was
  free; the settings list was built in one growing String, which silently lost its end (1899 of about 4200 bytes arrived).
  r45 sends the list, the live values and the log from one fixed buffer (`webBuf`), and the page asks one thing at a time,
  retries, and rests while hidden. Web requests also timed out for 9 s and more; r45 is better on the bike, but checked only
  with the app disconnected and one page open: 4 of 4 settings lists complete, answers in 0.02-0.2 s, 24.5 kB free, largest
  block 13.3 kB. With the app connected and sending
  grades, and the page opened from two devices: 24 of 24 requests answered in 0.02-0.9 s, 4 of 4 settings lists complete,
  16.2-20.6 kB free, largest block 9.2 kB. This is the figure to compare the NimBLE trial with.
- App ride on r45, 31 December 2026 (log from 785 to 1475 m): up to 96 rpm, all 89 logged app requests answered with success, no
  faults. The knob part (+20, then +15, +17, +22 %) stayed on top of the grade through several hills. "Make this my normal" was
  tried afterwards: -2 % saved, target unchanged.
- Do not build long answers in a String: use `WebText`.
- NimBLE-Arduino 2.6.1 is the Bluetooth library since r48 (`BLE_USE_NIMBLE` 0 = the old one). Tried on the bike on 31 December 2026:
  86-90 kB free with the app connected (r45: 16-21 kB), largest block 78 kB, firmware 1.37 MB instead of 1.87 MB. Speed,
  cadence, hills and reconnecting worked. Stretches without app messages: the main app had lost its pairing with QZ (owner);
  the bike had confirmed its replies. The log now shows such gaps and replies that fail ("BLE check").
- On the next ride all 71 logged grades were refused with "control not permitted": the app had not asked for control (again).
  r47 takes a grade or resistance as the request. Passes the simulation; not needed on the ride after it, so NOT YET SEEN working on the bike.
- r48 on the bike, 31 December 2026: 90 kB free with the app connected, settings and calibration kept. Recalibrating failed: a
  second button press during the 10 s warning cancelled it, and a factory reset had put the motor power back to 40 %, which did
  not move the motor (1725 to 1725).
- r49 recalibrates without a restart, with the radios on. It asks for the motor power first, counts down on the page, and a factory
  reset keeps the motor power. Two samples in a row must now show a preset limit before a sweep ends, as the radio can make
  one reading dip. Passes the simulation (`tests/recal.inc`) and a check of the page with a made-up bike. On the bike,
  31 December: motor power 92 was taken over, no restart, no faults, 89 kB free. Result 225 to 2655: the reading fell smoothly to the
  preset limit (200) at a steady speed, so neither a bad reading nor a mechanical stop ended it. An earlier web calibration gave
  200 to 2630; the 379 to 2809 in between must have ended on a stall near 299 (379 minus the margin of 80), cause unknown.
- r50 adds "Fine tune" (`/api/tune`, `tests/tune.inc`): both ends set by hand, up to 200 and 3320 with the standard limits. Steps are 75
  counts, because the motor ignores less than 50 (`DEADBAND`). On the bike, 1 January 2027: started, moved and saved with
  the button (500 to 2655), no faults. The limit flipped between two values up to about 20 times within 0.2 s: the knob rests at the edge of
  a click, so one flickering contact counted as a click forward and back.
- The low end has no mechanical stop (owner, 1 January 2027): the pinion runs on a round gear, so the motor can move past the
  lightest point. The resistance stays light there and no longer changes. On this bike that starts near 500, so with the 225 found by
  the calibration about the lowest 11 % of the range did nothing.
  The calibration cannot see this: it only looks for a stall or the preset limit (200). Open: a better default for new bikes.
- r52: fine tune sets one end at a time, chosen on the page (owner's wish). Recalibrating keeps a fine-tuned end and finds the other one. With
  both set by hand, the sweep only goes down to the chosen low end, as a check of motor and sensor. An end is found again after unticking that on
  the page, the setup wizard or a factory reset (the high end also after a changed travel range). On the bike, 1 January 2027: low end set to 425 and saved,
  kept by a recalibration, high end found at 2652, no faults. Ends saved by r50 are not marked as fine-tuned: save them once more.
- r51 counts a click only when the knob is more than half way to the next one. On the bike (with r52), 1 January 2027: no flicker in the log
  while the knob was turned back and forth. The log samples the target five times a second, so a shorter flip could be missed.
- r53 improves small moves (`tests/small.inc`). On the bike r52 ended moves of two to six clicks up to 32 off after going up, and one
  downward move 66 too high. Causes, from the code: in the first 350 ms the braking distance was not used, a short move got at most half
  of its learned correction, and the dip in the reading could look like "past the target" and reverse the motor (in the simulation, rarely, until
  the stall fault). Now: full correction once learned, cut 40 before the aim (`STOP_EARLY_CUT`), at least 120 ms of
  running (`STOP_MIN_RUN_MS`, longer after a try that did not move), no reversing on a dip, and the limit guard ends the move. Simulated with
  a spring that pulls upward and pushes back after downward moves: misses over 40 fell from 19 % to 6 % of small moves, no faults. On the
  bike, 1 January 2027 (pedals still): about 30 small moves in the low, middle and high part of the range, each one a single run,
  27 off at worst (r52: 66), no faults. The stop correction is per direction, not per position: upward moves ended 12 to 27 too high in the low
  and middle part, but mostly 10 to 20 too low near the high end. That is well inside `DEADBAND` (50), so not worth correcting.
- r53 app ride (grades through Bluetooth, 1 January 2027): the log only kept about the last 90 seconds (735 m at 28 km/h). In it, nine moves for
  hills and knob turns, each a single run, 16 off on average and 41 at worst (the largest upward knob turn), no faults and no hunting. Knob turns
  were kept on top of the app's grade. Every logged app request was answered, and no reply failed.
- After the r49 calibration, 14 moves between 10 and 90 % ended 9.5 counts off on average, 27 at worst (pedals still).
- r53 passes `tests/check.sh`, the simulations (except the expected `jerk` case) and a real ESP32 compile. The new
  `tests/stops.inc` and `tests/stopsave.inc` run in PWM mode, as on the bike; r39 fails the first in the
  way the bike's log shows. The other tests run in full-speed mode, because `tests/build.sh` selects it. Built for PWM, r39 to r53 share three failures in `boot`,
  `web` and `opts`, not studied; they look like checks written for full-speed mode.
- Not compiled for ESP32-C3 (and the board does not fit it).

## Not in this folder

Board generator scripts (they contain paths from the cloud workspace) and early experiment sketches.
Edit the board in KiCad from `hardware/kicad/`.
After a change, regenerate `hardware/gerbers/` and then `hardware/gerbers.zip` (the same files, without the .gbrjob).

## Ideas, not done

Grade-to-resistance settings on the web page (flat = 20 % now); automatic motor tuning; millivolt-based travel;
ESP32-C3 port; printable 1:1 layout. Enclosure plan: ABS box about 125 x 100 x 60 mm strapped to the handlebar
post (no 3D printer), connectors facing up under cover from sweat.
