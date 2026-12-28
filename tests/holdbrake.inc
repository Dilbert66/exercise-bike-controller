static void firePulse() { g_us += 1; g_isr[SENSOR_PIN](); }
static void scenarioRun() {
  if (g_scenario != "hb") return;
  flashSet("noWifi", "1"); calibratedFlash(); boot(); run(30);
  target = 2600; run(12);                        // at least one move has ended (brake held)
  run(8);
  for (int i = 0; i < 6; i++) { firePulse(); run(1.0); }
  check(speedMs > 1.0f, "HOLD_BRAKE on: pedalling from standstill after a motor move is counted, speed=" + std::to_string(speedMs));
}
