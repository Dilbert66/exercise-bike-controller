#if CONTROL_MODE == CONTROL_FULLSPEED
#define IDLE_NOW (state == ST_IDLE)
#else
#define IDLE_NOW (holding)
#endif
static void firePulse() { if (g_isr[SENSOR_PIN]) { g_us += 1; g_isr[SENSOR_PIN](); } }
static void scenarioRun() {
  if (g_scenario != "noise") return;
  flashSet("noWifi", "1"); calibratedFlash();
  boot(); run(30);
  check(calibrated && IDLE_NOW, "calibrated and idle");
  // --- wheel stopped; the motor moves; noise fires pulses ---
  uint32_t before = pulseCount; bool everSpeed = false;
  target = 3000; 
  for (int i = 0; i < 400 && (!IDLE_NOW || i < 10); i++) {          // ~8 s of motor activity
    run(0.02); if (i % 3 == 0) firePulse(); if (i % 7 == 0) { g_us += 5000; firePulse(); }
    if (speedMs > 0.01f) everSpeed = true;
  }
  run(1);
  check(motorEverMoved, "the motor moved");
  check(!everSpeed && speedMs == 0.0f, "wheel stopped + motor noise: speed stays 0");
  check(pulseCount == before, "no pulse counted from the noise (" + std::to_string(noiseRejected) + " rejected)");
  check(logHas("ignored") && logHas("electrical noise"), "the log reports the ignored pulses");
  // --- real riding after the motor is quiet ---
  run(1);
  for (int i = 0; i < 4; i++) { firePulse(); run(0.75); }
  check(speedMs > 1.0f, "real pedalling after the motor stopped is counted, speed=" + std::to_string(speedMs));
  // --- riding while the motor moves: must not be lost ---
  motorEverMoved = false; target = 1500;
  float minSpeed = 99; int fired = 0;
  for (int i = 0; i < 12; i++) { firePulse(); fired++; run(0.75); if (motorEverMoved) minSpeed = std::min(minSpeed, speedMs); }
  check(motorEverMoved, "the motor moved while pedalling");
  check(minSpeed > 1.0f, "riding while the motor moves: speed keeps going (min " + std::to_string(minSpeed) + ")");
  // a noise pulse 20 ms after a real one, while the motor is on, is thrown out
  uint32_t pc = pulseCount; target = 3000; run(0.3);
  firePulse(); run(0.02); firePulse();
  check(pulseCount == pc + 1 || pulseCount == pc, "a pulse right after another is not double counted");
}
