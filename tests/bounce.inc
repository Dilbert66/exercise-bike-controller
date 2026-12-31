// A steady 65 rpm ride in which some pulses are followed by a second, false one 100 ms later.
static void scenarioRun() {
  motorOn = false; motorOffAtUs = 0;
  int pulses = 0, zeros = 0;
  g_us = 10000000;
  uint32_t nextReal = g_us, falseAt = 0;
  for (int ms = 0; ms < 40000; ms++) {
    g_us += 1000;
    if (g_us >= nextReal) { onPulse(); pulses++; nextReal += 920000; if (pulses % 4 == 0) falseAt = g_us + 100000; }
    if (falseAt && g_us >= falseAt) { onPulse(); falseAt = 0; }
    updateSpeed();
    if (ms > 5000 && speedMs < 0.1f) zeros++;
  }
  check(zeros == 0, "speed never drops to zero (" + std::to_string(zeros) + " ms at zero)");
  check(pulseCount == (uint32_t)pulses, "false pulses not counted (" + std::to_string(pulseCount) + " for " + std::to_string(pulses) + ")");
}
