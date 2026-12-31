# Exercise bike controller: one-click installer

The published install page: https://dilbert66.github.io/exercise-bike-controller/

- `exercise_bike_controller/` the Arduino sketch
- `web/` the install page, with the firmware already compiled in `web/firmware/`
- `tools/build.sh` compiles the sketch into `web/`
- `.github/workflows/build.yml` does that and publishes the page on every change

## Publish your own copy with GitHub Pages
1. Create a repository (public, unless your GitHub plan allows Pages for private ones).
2. Put the **contents** of the project folder in it, on the `main` branch, including the hidden `.github` folder.
3. In the repository: **Settings > Pages > Source: GitHub Actions**.
4. **Actions** tab: run "Build and publish installer" (or push any change). The page address appears when it finishes.

To release an update, edit the sketch, raise `FIRMWARE_TAG`, and push.

Without GitHub: upload the `web` folder to any https web host.

Builds use Arduino-ESP32 core 3.3.13, the library NimBLE-Arduino 2.6.1, board "ESP32 Dev Module", partition scheme "Huge APP", flash mode "DIO".
