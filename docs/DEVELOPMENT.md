# Notes for developers

Read [NOTES.md](NOTES.md) (current state, rules, open issues) and [HISTORY.md](HISTORY.md) (how it got here) before changing anything. Paths below are from the top folder of the project.

- Firmware: `exercise_bike_controller/exercise_bike_controller.ino` (the only source), currently r53 (`web/firmware` still holds r38; `tools/build.sh` updates it). Raise `FIRMWARE_TAG` on every release.
- Compile check without hardware: `tests/check.sh`
- Installer: `tools/build.sh` (needs arduino-cli, Arduino-ESP32 core 3.3.13 and the library NimBLE-Arduino 2.6.1; the versions are also in `.github/workflows/build.yml`)

## Keep these behaviors
- Safety limits, recalibration, options/password changes, setup start and factory reset need confirmation at the bike.
- The motor is never left running while a web request blocks.
- The motor only calibrates after a cancelable 10 s warning. On a new bike this happens at the start, before the radios; a recalibration
  runs in the same session, without answering web requests while the motor moves.
- Fine tune may move the ends past the calibrated ones, but never past the hard limits minus their allowances. It starts only after a
  press at the bike.
- Wi-Fi setup never interrupts a ride.
