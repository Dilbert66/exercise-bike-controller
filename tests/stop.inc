static void firePulse() { g_us += 1; g_isr[SENSOR_PIN](); }
static void scenarioRun() {
  if (g_scenario != "stop") return;
  flashSet("noWifi", "1"); calibratedFlash(); boot(); run(30);
  for (double iv : {1.0, 0.75, 1.5}) {
    for (int i = 0; i < 8; i++) { firePulse(); run(iv); }
    firePulse(); run(0.001);
    float v0 = speedMs * 3.6f;
    printf("   interval %.2f s: riding %.1f km/h (%.0f rpm)\n", iv, v0, speedMs / WHEEL_CIRCUMFERENCE_M * 60);
    double t = 0; float vAt[7] = {0}; 
    double marks[] = {0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.6};
    for (int m = 0; m < 7; m++) { run(marks[m] - t); t = marks[m]; vAt[m] = speedMs * 3.6f; printf("     %.1f s after the last pulse: %.1f km/h\n", marks[m], vAt[m]); }
    check(v0 > 3.0f, "riding speed read");
    check(vAt[iv > 1.2 ? 6 : 5] == 0.0f, "speed reads 0 about 2.2 intervals after the last pulse");
    check(vAt[4] == 0.0f || iv > 1.2, "...and already 0 at 2.5 s when riding fast");
    check(vAt[3] < v0 * 0.5f || iv > 1.2, "after 2 s it is below half the riding speed (interval " + std::to_string(iv) + ")");
    run(5);
  }
  // slow, steady pedalling: speed must stay up between pulses
  for (double iv : {3.0, 4.0}) {
    for (int i = 0; i < 4; i++) { firePulse(); run(iv - 0.05); }
    float lo = 99; for (int i = 0; i < 4; i++) { firePulse(); for (int k = 0; k < 10; k++) { run((iv - 0.05) / 10); lo = std::min(lo, speedMs * 3.6f); } }
    check(lo > 1.0f, "pedalling every " + std::to_string(iv) + " s (" + std::to_string(60 / iv) + " rpm): speed never drops out, lowest " + std::to_string(lo));
    run(8);
  }
  // slow, steady pedalling is not cut short
  for (int i = 0; i < 6; i++) { firePulse(); run(2.0); }
  check(speedMs * 3.6f > 1.0f, "pedalling at 30 rpm still reads a speed: " + std::to_string(speedMs * 3.6f));
}
