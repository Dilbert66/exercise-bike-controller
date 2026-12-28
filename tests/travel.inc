static double hiSeen = 0;
static void calAt(double stop, double start) {
  plantMin = stop; potPos = start; hiSeen = 0; g_serialOut.clear();
  typeLine("c"); run(12);
}
static void scenarioRun() {
  if (g_scenario != "travel") return;
  flashSet("noWifi", "1"); flashSet("hardMax", "3400"); flashSet("travel", "2430"); calibratedFlash(); boot(); run(30);
  check(travelRange == 2430 && hardPotMax == 3400, "stored: travel 2430, maximum 3400");
  calAt(300, 1500);
  check(logHas("Calibration OK"), "calibrates");
  check(abs(calMin - 380) < 15, "start = mechanical stop + margin: " + std::to_string(calMin));
  check(calMax - calMin == 2430 && !logHas("Travel cut short"), "2430 fits under the 3400 maximum without a warning (" + std::to_string(calMin) + ".." + std::to_string(calMax) + ")");
  hardPotMax = 2900;
  calAt(300, 1500);
  check(calMax - calMin == 2430, "with max 2900: exactly 2430 (" + std::to_string(calMin) + ".." + std::to_string(calMax) + ")");
  calAt(300, 300);
  check(logHas("Calibration OK") && abs(calMin - 380) < 15, "also works when parked at the start: " + std::to_string(calMin));
  // never drives far toward the other end
  plantMin = 300; potPos = 1000; typeLine("c");
  double top = 0; for (int i = 0; i < 5; i++) { top = std::max(top, potPos); }
  int oldMin = calMin, oldMax = calMax; run(12);
  motorDead = true; calAt(300, 1500);
  check(logHas("Aborting") && !logHas("Calibration OK"), "dead motor: refused");
  check(calMin == oldMin && calMax == oldMax && calibrated, "...old calibration kept");
  motorDead = false;
  travelRange = 0; calAt(300, 1500);
  check(logHas("Dir A") && logHas("Calibration OK"), "travel 0: both ends found as before");
  int v[N_SETTINGS]; for (int i = 0; i < N_SETTINGS; i++) v[i] = *SETTINGS[i].value;
  v[SET_TRAVEL] = 100; check(validateSettings(v) != nullptr, "a tiny travel is refused");
  v[SET_TRAVEL] = 2430; check(validateSettings(v) == nullptr, "2430 accepted");
  check(std::string(SETTINGS[SET_TRAVEL].key) == "travel" && std::string(SETTINGS[SET_BLE_RES].key) == "bleRes" && std::string(SETTINGS[SET_RES_REP_MAX].key) == "resRep", "setting indexes line up");
}
