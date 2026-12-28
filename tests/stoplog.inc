static void firePulse() { g_us += 1; g_isr[SENSOR_PIN](); }
static void scenarioRun() {
  if (g_scenario != "stoplog") return;
  flashSet("noWifi", "1"); calibratedFlash(); boot(); run(30);
  for (int i = 0; i < 6; i++) { firePulse(); run(1.0); }
  g_serialOut.clear(); run(6);
  check(logHas("(stopped)") && logHas("SPD kmh=0.00"), "a final 'SPD kmh=0.00 (stopped)' line appears when pedalling stops");
  size_t a = g_serialOut.find("(stopped)"); size_t b = g_serialOut.find("(stopped)", a + 1);
  check(a != std::string::npos && b == std::string::npos, "only once");
  g_serialOut.clear(); run(5);
  check(!logHas("SPD"), "then silent while stopped");
}
