// Fine tune: the owner moves both ends by hand, past the calibrated ends but never past the hard limits.
static std::string S(const char* end) { return http("POST", "/api/tune", {{"action", "start"}, {"end", end}}); }
static std::string T(const char* a) { return http("POST", "/api/tune", {{"action", a}}); }
static void settle() { run(9); }
static void scenarioRun() {
  if (g_scenario != "tune") return;
  if (g_stage == 1) {
    g_routerUp = true; boot(); run(25);
    check(calibrated && calMin == 295 && calMax == 2855 && potMin == 295 && potMax == 2855, "the chosen ends survive a restart: " + std::to_string(potMin) + ".." + std::to_string(potMax));
    auto recal = [](const char* keep) { g_serialOut.clear(); http("POST", "/api/stage", {{"action", "recal"}, {"pwr", "92"}, {"keep", keep}}); click(); while (recalWaiting) run(0.05); run(9); };
    check(tunedEnds == 3 && contains(http("GET", "/api/state"), "\"tuned\":3"), "the bike remembers they were set by hand");
    recal("1"); check(calReportOk && potMin == 295 && potMax == 2855 && calMin == 295 && tunedEnds, "recalibrating keeps them");
    { size_t i = g_serialOut.find("Fine-tuned low end 295: preset limit at "); int at = i == std::string::npos ? -1 : atoi(g_serialOut.c_str() + i + 40); check(at > 295 - 130 && at < 330, "...and does not go past the low end: " + std::to_string(at)); }
    check(calReportText.indexOf("are kept: 295 and 2855") >= 0, "the page says so");
    typeLine("c"); run(20); check(tunedEnds && potMin == 295, "the serial command keeps them too");
    plantMin = 700; recal("1"); check(!calReportOk && calReportText.indexOf("before the low end you set") >= 0 && potMin == 295 && tunedEnds, "blocked before the low end: reported, nothing changed");
    plantMin = 120; motorDead = true; recal("0"); check(!calReportOk && tunedEnds && potMin == 295, "a failed search keeps them as well"); motorDead = false; potPos = 1500; resetControlState(1500); run(3);
    recal("0"); check(calReportOk && !tunedEnds && potMin != 295, "on request the ends are found again: " + std::to_string(potMin) + ".." + std::to_string(potMax));
    check(loadCalibration() && !tunedEnds, "and that is saved");
    calMax = potMax = 2500; tunedEnds = TUNED_HIGH; saveLimits(); recal("1");
    check(calReportOk && calMin == 200 && calMax == 2500 && tunedEnds == TUNED_HIGH, "only the high end set by hand: it is kept, the low end is found again");
    return;
  }
  saveCredsInFlash(); g_routerUp = true; flashSet("wizVer", "1"); calibratedFlash(); boot(); run(30);
  calMin = potMin = 370; calMax = potMax = 2800; saveLimits(); target = 1600; settle();
  T("b"); check(webServer.lastCode == 400 && potMin == 370, "nothing moves before fine tune is started");
  T("start"); check(webServer.lastCode == 400 && !pendingActive, "an end must be chosen");
  S("low"); check(pendingActive && !tuneMode, "the start waits for the bike"); click(); settle();
  check(tuneMode && editMode == EDIT_LOW && fabs(potPos - 370) < 90, "after the press the motor is at the low end: " + std::to_string((int)potPos));
  check(contains(http("GET", "/api/state"), "\"tune\":1") && http("GET", "/api/state").back() == '}', "the page knows");
  { double p = potPos; T("a"); settle(); check(potMin == 295 && potPos < p - 30, "one small step goes past the calibrated end, and the motor follows: " + std::to_string((int)potPos)); }
  T("b"); check(potMin == 370, "a small step back");
  for (int i = 0; i < 6; i++) { T("A"); settle(); }
  check(potMin == limitLowStop() && webServer.lastCode == 400 && potPos > hardPotMin, "never past the hard limit: " + std::to_string(potMin) + ", motor at " + std::to_string((int)potPos));
  T("B"); T("a"); settle(); check(potMin == limitLowStop() + 125, "and back"); T("b"); T("a"); potMin = 295; target = 295;
  http("POST", "/api/stage", {{"action", "recal"}}); check(webServer.lastCode == 400, "no recalibration meanwhile");
  T("cancel"); settle(); check(!tuneMode && potMin == 370 && calMin == 370 && fabs(potPos - 1600) < 90, "cancel restores the ends and the resistance");
  // knob and button only
  S("low"); click(); settle(); turnKnob(-1 * ENC_DIRECTION); settle(); check(potMin == 295, "the knob moves the end: " + std::to_string(potMin));
  for (int i = 0; i < 20; i++) { encCount -= 1; run(0.01); encCount += 1; run(0.01); } check(potMin == 295, "a flickering knob does not move the end");
  click(); settle(); check(!tuneMode && calMin == 295 && calMax == 2800 && tunedEnds == TUNED_LOW && fabs(potPos - 1600) < 90, "a press saves the low end only, and the resistance goes back");
  g_serialOut.clear(); http("POST", "/api/stage", {{"action", "recal"}}); click(); while (recalWaiting) run(0.05); run(9);
  check(calReportOk && calMin == 295 && calMax == 2630 && tunedEnds == TUNED_LOW && calReportText.indexOf("low end you set") >= 0, "recalibrating keeps the low end and finds the high end: " + std::to_string(calMin) + ".." + std::to_string(calMax));
  calMax = potMax = 2800; saveLimits(); target = 1600; settle();
  S("high"); click(); settle(); check(tuneMode && editMode == EDIT_HIGH && fabs(potPos - 2800) < 90, "the high end can be chosen directly");
  turnKnob(2 * ENC_DIRECTION); settle(); T("b"); settle(); T("a"); settle(); check(potMax == 2950, "knob and page buttons together: " + std::to_string(potMax));
  for (int i = 0; i < 8; i++) { T("B"); settle(); } check(potMax == limitHighStop() && potPos < hardPotMax, "the high end stops at its hard limit too: " + std::to_string((int)potPos));
  potMax = 2855; target = 2855; settle(); click(); settle();
  check(!tuneMode && editMode == EDIT_NONE && calMin == 295 && calMax == 2855 && tunedEnds == 3 && !fault, "a press saves the high end");
  check(contains(http("GET", "/api/state"), "end is saved. The bike now moves between 295 and 2855") && fabs(potPos - 1600) < 90, "the page says so, and the resistance goes back");
  // forgotten, and a motor that cannot move
  S("low"); click(); settle(); run(605); check(!tuneMode && calMin == 295, "a forgotten fine tune ends by itself");
  S("low"); click(); settle(); motorDead = true; T("A"); T("A"); run(20);
  check(!tuneMode && fault && calMin == 295 && potMin == 295 && lastResult.indexOf("could not move") >= 0, "a stuck motor stops it: nothing changed");
  nextBoot();
}
