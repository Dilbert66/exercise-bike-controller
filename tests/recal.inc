// Recalibrating from the web page: one confirmation, a countdown that can be cancelled, no restart, and the result.
static void confirmRecal(const char* pwr = nullptr) {
  std::map<std::string, std::string> a = {{"action", "recal"}}; if (pwr) a["pwr"] = pwr;
  http("POST", "/api/stage", a); click();
}
static void scenarioRun() {
  if (g_scenario != "recal") return;
  if (g_stage > 0) { check(false, "no restart is needed"); return; }
  saveCredsInFlash(); g_routerUp = true; flashSet("wizVer", "1"); flashSet("pwr", "40"); calibratedFlash(); boot(); run(30);
  const int lo = calMin, hi = calMax; float t0 = target;
  check(calibrated && webMotorIdle(), "calibrated and idle");
  check(contains(http("GET", "/api/state"), "\"calIn\":-1"), "no countdown is shown");
  // the motor power is asked first, and only used once it is confirmed
  http("POST", "/api/stage", {{"action", "recal"}, {"pwr", "20"}}); check(webServer.lastCode == 400 && !pendingActive, "motor power 20 refused");
  http("POST", "/api/stage", {{"action", "recal"}, {"pwr", "92"}}); check(pendingActive && motorPowerPct == 40, "motor power 92 waits for the bike");
  motorEverMoved = false; click();
  check(recalWaiting && !pendingActive && contains(http("GET", "/api/state"), "\"calIn\":"), "one press starts the countdown");
  { int c = g_handleClientCalls; run(1); check(g_handleClientCalls > c, "the page is served during the countdown"); }
  http("POST", "/api/opts", {}); check(webServer.lastCode == 400 && recalWaiting, "no other change during the countdown");
  target = hi; run(2); check(!motorEverMoved, "the motor stays off, even if an app asks for more"); target = t0;
  // cancel with the button
  click(); run(2);
  check(!recalWaiting && motorPowerPct == 40 && calibrated && calMin == lo && calMax == hi, "a press cancels: nothing changed");
  check(target == t0 && !motorEverMoved, "the cancelling press does not also go to mid-range");
  check(contains(http("GET", "/api/state"), "cancelled at the bike"), "the page says so");
  http("POST", "/api/cancel", {{"seen", "1"}}); check(lastResult == "", "OK on the page removes the message");
  // a double press confirms once and does not cancel
  http("POST", "/api/stage", {{"action", "recal"}}); g_in[PIN_ENC_SW] = 0; run(0.1); g_in[PIN_ENC_SW] = 1; run(0.56); g_in[PIN_ENC_SW] = 0; run(0.1); g_in[PIN_ENC_SW] = 1; run(2);
  check(recalWaiting, "a quick second press does not cancel");
  // cancel with the knob, and on the page
  turnKnob(2); run(0.5); check(!recalWaiting && target == t0, "turning the knob cancels, without moving the resistance");
  confirmRecal(); http("POST", "/api/cancel"); check(!recalWaiting, "Cancel on the page works too");
  // for real
  confirmRecal("92"); motorEverMoved = false; check(recalWaiting, "counting down again");
  run(8.5); check(!motorEverMoved && recalWaiting, "ten seconds of warning");
  { int c = 0; uint32_t us = 0; while (recalWaiting) { c = g_handleClientCalls; us = g_us; run(0.01); } check(g_us - us > 2000000 && g_handleClientCalls - c < 10, "no web request while the motor calibrates"); }
  check(calibrated && logHas("Calibration OK") && calReportOk && flashGet("calRep").size() > 10, "calibrated without a restart: " + std::to_string(calMin) + ".." + std::to_string(calMax));
  check(abs(calMin - (int)plantMin) < 150 || calMin == softMinBound(), "the low end is right");
  check(motorPowerPct == 92 && flashGet("pwr") == "92", "the confirmed motor power is used and saved");
  run(12); check(fabs(potPos - (potMin + potMax) / 2.0) < 120 && !fault, "then it goes to mid-range");
  check(contains(http("GET", "/api/state"), "Calibration finished"), "the page shows the result");
  // the motor does not move (too little power)
  const int lo2 = calMin, hi2 = calMax; motorDead = true; g_serialOut.clear(); confirmRecal("35"); run(14);
  check(!calReportOk && calibrated && calMin == lo2 && calMax == hi2, "no movement: reported, and the old calibration stays");
  check(controlMode != CONTROL_PWM || contains(std::string(calReportText.c_str()), "Motor power is set to 35 percent"), "the message names the motor power");
  check(http("GET", "/api/state").back() == '}', "the live values still fit");
}
