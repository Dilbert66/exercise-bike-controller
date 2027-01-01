// Small moves (two to six clicks) with a motor like the owner's: quick start, reading low while powered, and a spring that pulls upward,
// harder at one end than at the other, and pushes back a little after a downward move.
static void scenarioRun() {
  if (g_scenario != "small") return;
  flashSet("noWifi", "1"); flashSet("ctrl", "2"); flashSet("pwr", "92"); calibratedFlash(); boot(); run(30);
  check(controlMode == CONTROL_PWM, "PWM mode, as on the bike");
  inertial = true;
  struct G { double dead, tau, cup; int sp, sh; double spring, back; bool high; const char* n; } gs[] = {
    {20, 0.05, 0.15, 360, -25, 0,    0,  true,  "no spring, quick"},
    {80, 0.10, 0.15, 300, -50, 0,    0,  true,  "no spring, slow start"},
    {40, 0.07, 0.15, 340, -25, 0.15, 10, true,  "spring, strongest high"},
    {40, 0.07, 0.15, 340, -25, 0.15, 10, false, "spring, strongest low"},
    {20, 0.05, 0.15, 360, -25, 0.30, 25, true,  "strong spring, high"},
    {20, 0.05, 0.15, 360, -25, 0.30, 25, false, "strong spring, low"}};
  int allBig = 0, allFaults = 0, allMax = 0, allFlips = 0, n = 0, wrongWay = 0; double allSum = 0, allWorst = 0;
  for (const G& g : gs) {
    srand(3); driveShift = -50; driveShiftUp = g.sh; plantSpring = g.spring; plantBack = g.back; plantSpringHigh = g.high;
    forgetStops(); potPos = 1500; plantV = 0; target = 1500; run(3);
    auto motor = [&](bool up) { plantDead = up ? g.dead : 80; plantTau = up ? g.tau : 0.10; plantSpeed = up ? g.sp : 300; plantCoast = up ? g.cup : 0.09; };
    for (int m = 0; m < 12; m++) { motor(m % 2 == 0); target = m % 2 ? 1300 : 1900; run(6); }          // learn on long moves
    double s[2] = {0, 0}, b[2] = {0, 0}, w = 0; int c[2] = {0, 0}, big = 0, faults = 0, mx = 0, flips = 0;
    for (int m = 0; m < 300; m++) {
      if (m % 100 == 0) { const double at[] = {700, 1600, 2600}; for (double go : {at[m / 100] - 200, at[m / 100]}) { motor(go > potPos); target = go; run(10); } }   // low, middle and high part of the range
      const double mid = m < 100 ? 700 : m < 200 ? 1600 : 2600;
      int d = rand() % 3 ? 52 + rand() % 25 : 80 + rand() % 70; bool up = potPos < mid - 250 ? true : potPos > mid + 250 ? false : rand() % 2;
      motor(up); plantDead += rand() % 40 - 20; plantSpeed += rand() % 100 - 50; driveShift = -40 - rand() % 40; driveShiftUp = g.sh - 20 + rand() % 40;
      target = constrain(lround(potPos) + (up ? d : -d), (long)potMin, (long)potMax);      // as the bike does
      int starts = 0, pd = 0; bool was = false;
      for (int i = 0; i < 400; i++) { run(0.01); bool on = curDir != 0; if (on && !was) starts++; was = on; if (on) { if (pd && pd != curDir) flips++; pd = curDir; } }
      if (fault) { faults++; fault = false; controlReset(); stopMotor(); run(1); }
      double e = potPos - target; s[up] += e * e; b[up] += e; c[up]++; w = std::max(w, fabs(e)); mx = std::max(mx, starts); big += fabs(e) > 40;
    }
    printf("   %-23s up %+3.0f typical %2.0f | down %+3.0f typical %2.0f | worst %3.0f, over 40: %2d, direction changes %3d, most starts %3d, faults %d, correction %+.0f/%+.0f\n",
           g.n, b[1] / c[1], sqrt(s[1] / c[1]), b[0] / c[0], sqrt(s[0] / c[0]), w, big, flips, mx, faults, stopCorr[1], stopCorr[0]);
    allBig += big; allFaults += faults; allMax = std::max(allMax, mx); allFlips += flips; allWorst = std::max(allWorst, w); allSum += s[0] + s[1]; n += 300;
  }
  const double typical = sqrt(allSum / n);
  printf("   ALL: typical %.0f, worst %.0f, over 40: %d of %d, direction changes %d, most starts %d, faults %d\n", typical, allWorst, allBig, n, allFlips, allMax, allFaults);
  check(allFaults == 0, "no fault");
  check(allMax <= 3, "no hunting: at most 3 starts for one small move (most " + std::to_string(allMax) + ")");
  check(typical <= 24, "small moves end near the target: typical miss " + std::to_string((int)typical));
  check(allBig <= n * 7 / 100, "few small moves miss by more than 40: " + std::to_string(allBig) + " of " + std::to_string(n));
  // a mechanism that is slow to break free: a run that did not move it is followed by a longer one
  plantSpring = 0.15; plantBack = 10; plantSpringHigh = true;
  for (int dead : {150, 250, 320}) {
    srand(5); int mostStarts = 0, big = 0; double worst = 0; motorEverMoved = false; target = potPos; run(3);
    for (int m = 0; m < 60; m++) {
      bool up = potPos < 1400 ? true : potPos > 2000 ? false : rand() % 2; plantDead = dead; plantTau = 0.07; plantSpeed = up ? 340 : 300; plantCoast = up ? 0.15 : 0.09;
      driveShift = -40 - rand() % 40; driveShiftUp = -10 - rand() % 40; target = lround(potPos) + (up ? 1 : -1) * (55 + rand() % 80);
      int starts = 0; bool was = false; for (int i = 0; i < 700; i++) { run(0.01); bool on = curDir != 0; if (on && !was) starts++; was = on; }
      double e = fabs(potPos - target); mostStarts = std::max(mostStarts, starts); worst = std::max(worst, e); big += e > 60;
    }
    printf("   breaks free after %d ms: worst %.0f, over 60: %d of 60, most starts %d\n", dead, worst, big, mostStarts);
    check(!fault && worst <= 82 && mostStarts <= 5, "a sticky mechanism still gets there (" + std::to_string(dead) + " ms)");
  }
  // small moves to both ends: the low reading may trip the limit guard, which must not start the motor again and again
  {
    int mostStarts = 0; double worst = 0; srand(6); plantDead = 80;
    for (int m = 0; m < 80; m++) {
      bool low = m < 40; int end = low ? potMin : potMax, d = 52 + rand() % 60;
      driveShift = driveShiftUp = 0; plantV = 0; potPos = low ? end + d : end - d; g_pot = (int)potPos; target = potPos; run(3);
      driveShift = -40 - rand() % 50; driveShiftUp = -10 - rand() % 40; target = end;
      int starts = 0; bool was = false; for (int i = 0; i < 500; i++) { run(0.01); bool on = curDir != 0; if (on && !was) starts++; was = on; }
      mostStarts = std::max(mostStarts, starts); worst = std::max(worst, fabs(potPos - end));
    }
    printf("   small moves to both ends: worst %.0f, most starts %d\n", worst, mostStarts);
    check(!fault && worst <= 82 && mostStarts <= 3, "small moves to both ends: no repeated starting");
  }
  // turning the knob back right after the start must be obeyed at once
  plantSpring = 0.15; plantBack = 10; target = potPos; run(3); double p = potPos; target = p + 300; run(0.15); target = p - 300;
  bool down = false; for (int i = 0; i < 30 && !down; i++) { run(0.01); down = curDir < 0; }
  run(5); check(down && fabs(potPos - (p - 300)) < 60 && !fault, "turned back just after the start: the motor turns round within 0.3 s");
}
