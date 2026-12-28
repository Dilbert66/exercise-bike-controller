static void scenarioRun() {
  if (g_scenario != "chatter") return;
  flashSet("noWifi", "1"); calibratedFlash(); boot(); run(30);
  // a steady 60 rpm ride, but each contact closing chatters: 6 extra edges within 20 ms
  for (int i = 0; i < 10; i++) {
    g_us += 1; g_isr[SENSOR_PIN]();
    for (int k = 1; k <= 6; k++) { g_us += 3000; g_isr[SENSOR_PIN](); }
    run(1.0);
  }
  check(pulseCount == 10, "10 pedal turns with chatter count as 10 pulses (got " + std::to_string(pulseCount) + ")");
  check(fabs(speedMs * 3.6f - 18.0f) < 1.0f, "speed is the true 18 km/h: " + std::to_string(speedMs * 3.6f));
}
