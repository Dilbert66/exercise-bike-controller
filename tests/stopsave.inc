// The learned stop corrections survive a restart, and are forgotten when the motor settings change.
static int savedInt(const char* k) { auto it = g_flash.find(std::string("motorcal/") + k); return it == g_flash.end() ? -999 : atoi(it->second.c_str()); }
static double go(double to) { target = to; run(12); return potPos - target; }
static void scenarioRun() {
  if (g_scenario != "stopsave") return;
  inertial = true; plantSpeed = 250; driveShift = driveShiftUp = -70; potPos = 1690;
  if (g_stage == 0) {
    flashSet("noWifi", "1"); flashSet("ctrl", "2"); flashSet("pwr", "92"); calibratedFlash(); boot(); run(30);
    double first = go(900); go(1500); go(1000); go(1700); go(900); go(1600); go(1000);
    check(fabs(first) > 25, "the first move is still off: " + std::to_string((int)first));
    check(abs(savedInt("stopDn") - (int)stopCorr[0]) <= 5 && savedInt("stopDn") > 60, "correction for moving down is in flash: " + std::to_string(savedInt("stopDn")));
    check(abs(savedInt("stopUp") - (int)stopCorr[1]) <= 5 && savedInt("stopUp") > 10, "correction for moving up is in flash: " + std::to_string(savedInt("stopUp")));
    size_t n = 0, at = 0; while ((at = g_serialOut.find("stop corrections saved", at)) != std::string::npos) { n++; at++; }
    check(n >= 1 && n <= 7, "saved only when something changed (" + std::to_string(n) + " times in 7 moves)");
    nextBoot();
  } else if (g_stage == 1) {
    boot(); run(30);
    check(logHas("Loaded learned stop corrections"), "loaded after a restart");
    double d = go(900), u = go(1500);
    check(fabs(d) <= 15 && fabs(u) <= 25, "the first moves are right straight away: down " + std::to_string((int)d) + ", up " + std::to_string((int)u));
    motorPowerPct = 80; go(1450);
    check(logHas("motor settings have changed") && fabs(stopCorr[0]) < 1 && fabs(stopCorr[1]) < 1, "other motor power: learned again");
    flashSet("pwr", "80"); nextBoot();
  } else if (g_stage == 2) {
    boot(); run(30);
    check(!logHas("Loaded learned stop corrections") && stopCorr[0] == 0 && stopCorr[1] == 0, "corrections for the old motor power are not loaded");
    go(900); go(1500); check(savedInt("stopNDn") >= 1, "the new ones are saved");
    typeLine("lagreset"); run(1);
    check(savedInt("stopDn") == -999 && stopCorr[0] == 0, "lagreset clears them");
  }
}
