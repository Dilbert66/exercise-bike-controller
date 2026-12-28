static void firePulse() { g_us += 1; g_isr[SENSOR_PIN](); }
static std::string W(const char* a, const char* dist = nullptr) {
  std::map<std::string,std::string> m{{"action", a}}; if (dist) m["dist"] = dist;
  return http("POST", "/api/wiz", m);
}
static void nudgeTo(double want) {                      // press buttons like an owner watching the reading
  for (int i = 0; i < 60 && fabs(potPos - want) > 110; i++) { W(potPos < want ? (want - potPos > 300 ? "A" : "a") : (potPos - want > 300 ? "B" : "b")); run(0.05); }
}
static bool reversedMotor = false;
static void scenarioRun() {
  if (g_scenario == "fresh" || g_scenario == "reversed") {
    reversedMotor = g_scenario == "reversed";
    if (g_stage == 0) {
      saveCredsInFlash(); g_routerUp = true; potPos = 1500; boot(); run(8);
      check(logHas("First start") && logHas("Calibration OK") && calibrated, "first start: calibrates by itself");
      check(potMin >= 195 && potMin <= 280 && potMax - potMin == 2430, "found the low end and added the travel: " + std::to_string(potMin) + ".." + std::to_string(potMax));
      check(hardPotMin == 30 && hardPotMax == 3400 && travelRange == 2430 && pulsesPer10Turns == 10 && distPerTurnCm == 500, "preset values for the standard bike");
      typeLine("res 100"); run(8); check(!fault && fabs(potPos - potMax) < 90, "rides without setup: res 100 -> " + std::to_string((int)potPos));
      motorEverMoved = false;
std::string r = W("a"); check(webServer.lastCode == 400 && !motorEverMoved, "no nudging before the wizard is started");
      W("start"); run(0.5);
      check(pendingActive && !wizardActive, "start waits for confirmation at the bike");
      click(); check(wizardActive, "button click starts the wizard");
      if (reversedMotor) { POLARITY = -1; wizOldPolarity = 1; }   // pretend: stored guess is wrong (motor wired the other way)
      double b = potPos; W("A"); run(0.2);
      check(potPos != b, "a nudge moves the motor");
      check(curDir == 0, "motor is off again when the page gets its answer");
      b = potPos; W("A"); run(0.2);
      check(potPos > b + 50, "after the first nudge 'A' raises the reading (direction learned), +" + std::to_string((int)(potPos - b)));
      { double p0 = potPos; turnKnob(3); run(0.5); check(potPos == p0, "knob moves nothing before the knob step"); }
      W("knobstart"); turnKnob(4); run(0.2); W("knobdone"); check(wizKnob == 1, "knob direction");
      { double p0 = potPos; turnKnob(1); run(0.5); double one = potPos - p0; check(one > 5 && one < 90 && curDir == 0, "one click = one small step: " + std::to_string((int)one));
        p0 = potPos; turnKnob(-1); run(0.5); check(potPos < p0, "counter-clockwise goes back"); }
      nudgeTo(2900); W("light"); int light = wizLight;       // lightest is the HIGH reading on this bike
      nudgeTo(900);  W("heavy"); int heavy = wizHeavy;
      check(light > heavy && light > 2600 && heavy < 1200, "saved " + std::to_string(light) + " / " + std::to_string(heavy));
      W("pedalstart"); for (int i = 0; i < 40; i++) { firePulse(); run(0.25); } run(1); W("pedaldone");
      check(wizPulses == 40, "40 pulses in 10 turns counted: " + std::to_string(wizPulses));
      W("finish", "600"); run(3);
      check(webServer.lastCode == 200 && calibrated && !wizardActive, "finished");
      check(potMin == heavy && potMax == light && !RESISTANCE_RISES_WITH_POT, "range and resistance direction stored");
      check(hardPotMin == heavy - allowLow && hardPotMax == light + allowHigh, "safety limits set around the saved ends");
      typeLine("res 100"); run(8);
      check(fabs(potPos - heavy) < 90, "'res 100' goes to the HEAVIEST position: " + std::to_string((int)potPos));
      typeLine("res 0"); run(8);
      check(fabs(potPos - light) < 90, "'res 0' goes to the lightest: " + std::to_string((int)potPos));
      double t0 = target; turnKnob(-1); run(0.3); check(target == t0, "at the lightest, counter-clockwise goes no lighter");
      turnKnob(1); run(0.3); check(target < t0, "clockwise = heavier (reading falls on this bike)");
      for (int i = 0; i < 12; i++) { firePulse(); run(0.25); }
      check(fabs(cadenceFromSpeed(speedMs) - 60) < 4, "cadence 60 rpm with 4 pulses per turn: " + std::to_string(cadenceFromSpeed(speedMs)));
      check(fabs(speedMs * 3.6f - 21.6f) < 1.5, "speed with 6 m per turn: " + std::to_string(speedMs * 3.6f));
      nextBoot();
    } else if (g_stage == 1) {
      g_routerUp = true; boot(); run(3);
      check(calibrated && !RESISTANCE_RISES_WITH_POT && pulsesPer10Turns == 40 && distPerTurnCm == 600 && travelRange == 0, "everything survives a restart");
      check(hardPotMax < 3400, "limits kept");
      int lo = potMin, hi = potMax; potPos = (lo + hi) / 2; double mn = potPos, mx = potPos;
      for (int i = 0; i < 1; i++) { typeLine("c"); run(16); }
      check(logHas("Calibration OK") && potMin >= lo - 5 && potMax <= hi + 5 && potPos > lo - 150 && potPos < hi + 150, "'c' after setup stays within the saved ends: " + std::to_string(potMin) + ".." + std::to_string(potMax));
      W("reset"); click(); run(3);
      check(false, "factory reset should restart");
    } else {
      g_routerUp = true; boot(); run(2);
      check(calibrated && hardPotMax == 3400 && travelRange == 2430 && logHas("First start") && pulsesPer10Turns == 10 && RESISTANCE_RISES_WITH_POT && flashHas("wSsid"), "after factory reset: new again, Wi-Fi kept");
    }
    return;
  }
  if (g_scenario == "cancel") {
    saveCredsInFlash(); g_routerUp = true; potPos = 1500;
    if (g_stage == 0) {
      schedule(3, [] { g_in[PIN_ENC_SW] = 0; }); schedule(4, [] { g_in[PIN_ENC_SW] = 1; });
      boot(); run(3);
      check(!calibrated && !motorEverMoved && logHas("cancelled at the bike"), "button cancels the first-start calibration; motor never moved");
      nextBoot();
    } else { boot(); run(8); check(calibrated && logHas("First start"), "it runs at the next start"); }
    return;
  }
  if (g_scenario == "mine") {                              // the owner's board, calibrated by the previous firmware
    saveCredsInFlash(); g_routerUp = true; calMin = potMin = 370; calMax = potMax = 2800; saveLimits(); potPos = 1500;
    boot(); run(3);
    check(calibrated && potMin == 370 && potMax == 2800, "calibration kept");
    check(hardPotMax == 3400 && travelRange == 2430 && !logHas("First start"), "preset limits, no automatic run on a calibrated board");
    typeLine("c"); run(14);
    check(logHas("Calibration OK"), "recalibration still works as before");
    W("start"); click(); potPos = 1500; W("A"); W("cancel");
    check(!wizardActive && calibrated && POLARITY == 1 && potMax - potMin == 2430, "cancel changes nothing");
    W("start"); click(); W("finish"); run(1);
    check(webServer.lastCode == 200 && !wizardActive && potMax - potMin == 2430 && calibrated, "finish without positions keeps the range");
    W("start"); click(); run(601);
    check(!wizardActive, "an abandoned wizard ends after 10 minutes");
    return;
  }
}
