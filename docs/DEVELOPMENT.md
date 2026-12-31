# Notes for developers

Read [NOTES.md](NOTES.md) (current state, rules, open issues) and [HISTORY.md](HISTORY.md) (how it got here) before changing anything. Paths below are from the top folder of the project.

- Firmware: `exercise_bike_controller/exercise_bike_controller.ino` (the only source), currently r48 (`web/firmware` still holds r38; `tools/build.sh` updates it). Raise `FIRMWARE_TAG` on every release.
- Compile check without hardware: `tests/check.sh`
- Installer: `tools/build.sh` (needs arduino-cli, Arduino-ESP32 core 3.3.13 and the library NimBLE-Arduino 2.6.1; the versions are also in `.github/workflows/build.yml`)

## Keep these behaviors
- Safety limits, recalibration, options/password changes, setup start and factory reset need confirmation at the bike.
- The motor is never left running while a web request blocks.
- Calibration after a restart runs before the radios start, after a cancelable 10 s warning.
- Wi-Fi setup never interrupts a ride.
