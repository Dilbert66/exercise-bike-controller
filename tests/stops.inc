// The owner's bike (logs of 31 December 2026): the position reads low while the motor is powered, in both directions.
// Moves must end near the target without stopping short, waiting and starting again.
static void scenarioRun() {
  if (g_scenario != "stops") return;
  flashSet("noWifi", "1"); flashSet("ctrl", "2"); flashSet("pwr", "92"); calibratedFlash(); boot(); run(30);
  check(controlMode == CONTROL_PWM, "PWM mode, as on the bike");
  inertial = true; plantSpeed = 250;
  for (int shift : {-70, -40, 0}) {
    driveShift = driveShiftUp = shift;
    const int learn = shift == -70 ? 4 : 6;                        // fresh start: 4 moves; a sudden change without a restart: 6
    double moves[] = {1500, 900, 1500, 1200, 1800, 1100, 1650, 1325, 1700, 1000};
    potPos = 1690; plantV = 0; target = 1690; run(2);
    int late = 0, worstStarts = 0; double worst = 0;
    for (int m = 0; m < 10; m++) {
      double from = potPos; target = moves[m];
      int starts = 0; bool was = false;
      for (int i = 0; i < 900; i++) { run(0.01); bool on = curDir != 0; if (on && !was) starts++; was = on; }
      double e = potPos - target;
      printf("   shift %d: %4.0f -> %4.0f: ends %+.0f, motor started %d time(s)\n", shift, from, (double)target, e, starts);
      if (m >= learn) { worst = std::max(worst, fabs(e)); worstStarts = std::max(worstStarts, starts); late += starts; }   // the first moves are for learning
    }
    check(!fault, "no fault");
    check(worst <= 25, "after learning: ends within 25 (worst " + std::to_string((int)worst) + ")");
    check(worstStarts <= 1, "after learning: one smooth run each (worst " + std::to_string(worstStarts) + " starts)");
  }
  // moves of varying speed that run on for longer going up (harsher than the bike): the correction must not chase single stops
  driveShift = driveShiftUp = -70; srand(2);
  double sumUp = 0, sumDown = 0, worstUp = 0, corrLow = 999, corrHigh = -999; int nUp = 0, nDown = 0;
  for (int m = 0; m < 80; m++) {
    bool up = potPos < 1700; plantCoast = up ? 0.20 : 0.09;
    plantSpeed = up ? 260 + rand() % 160 : 240 + rand() % 20;
    target = up ? 2100 + rand() % 500 : 700 + rand() % 500; run(12);
    double e = potPos - target;
    if (m < 8) continue;                                           // still learning
    if (up) { sumUp += e * e; nUp++; worstUp = std::max(worstUp, fabs(e)); corrLow = std::min(corrLow, (double)stopCorr[1]); corrHigh = std::max(corrHigh, (double)stopCorr[1]); }
    else { sumDown += e * e; nDown++; }
  }
  plantSpeed = 250; plantCoast = 0.09;
  double rmsUp = sqrt(sumUp / nUp), rmsDown = sqrt(sumDown / nDown);
  printf("   varying speed: typical error up %.1f (worst %.0f), down %.1f; up correction %.0f..%.0f\n", rmsUp, worstUp, rmsDown, corrLow, corrHigh);
  check(!fault && rmsUp <= 20 && rmsDown <= 10, "varying speed: typical error up <= 20, down <= 10");
  check(corrHigh - corrLow <= 35, "varying speed: the correction stays steady (range " + std::to_string((int)(corrHigh - corrLow)) + ")");   // 13 to 32 over 12 random series, r52 and r53 alike
  // the knob or an app changes the target in the middle of moves, also turning round, and goes to both ends
  driveShift = driveShiftUp = -70; double lowest = 9999, highest = 0; int worstStarts = 0; double worst = 0;
  srand(1);
  for (int m = 0; m < 60; m++) {
    int changes = 1 + rand() % 4;
    for (int c = 0; c < changes; c++) { target = m % 10 == 0 ? potMin : m % 10 == 5 ? potMax : potMin + rand() % (potMax - potMin); if (c < changes - 1) run(0.05 + (rand() % 150) / 100.0); }
    int starts = 0; bool was = curDir != 0;
    for (int i = 0; i < 1500; i++) { run(0.01); bool on = curDir != 0; if (on && !was) starts++; was = on; lowest = std::min(lowest, potPos); highest = std::max(highest, potPos); }
    worst = std::max(worst, fabs(potPos - target)); worstStarts = std::max(worstStarts, starts);
  }
  check(!fault, "changing targets: no fault");
  check(worst <= 80, "changing targets: always ends within 80 (worst " + std::to_string((int)worst) + ")");
  check(worstStarts <= 3, "changing targets: no hunting (worst " + std::to_string(worstStarts) + " starts)");
  check(lowest > potMin - 80 && highest < potMax + 80, "stays near the working range: " + std::to_string((int)lowest) + ".." + std::to_string((int)highest) + " (" + std::to_string(potMin) + ".." + std::to_string(potMax) + ")");
  // a reading that sits just inside the restart limit, with single readings beyond it, must not start the motor
  driveShift = driveShiftUp = 0; target = potPos; run(3); double p0 = potPos; target = p0; run(1); motorEverMoved = false;
  potPos = p0 + 72;
  for (int i = 0; i < 100; i++) { spikeOff = 15; run(0.01); spikeOff = 0; run(0.09); }
  check(!motorEverMoved, "single noisy readings past the limit do not start the motor");
  driveShift = driveShiftUp = -70;                                 // the shift the corrections were learned with
  potPos = p0 + 110; run(6);
  check(fabs(potPos - target) <= 60, "a real displacement is still corrected: " + std::to_string((int)(potPos - target)));
}
