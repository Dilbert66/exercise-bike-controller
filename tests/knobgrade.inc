// An app sends the road grade every second; the knob is turned during the ride.
static void app(std::vector<uint8_t> w) { chControl->simulateWrite(w); run(0.1); }
static void ride(double grade, int seconds) { int g = (int)lround(grade * 100); for (int i = 0; i < seconds; i++) { app({0x11, 0, 0, (uint8_t)(g & 255), (uint8_t)((g >> 8) & 255), 0, 0}); run(0.9); } }
static bool at(double pct, double tol = 2.1) { bool ok = fabs(potToLevel(target) - pct) <= tol; if (!ok) printf("   level is %.1f, expected %.1f\n", potToLevel(target), pct); return ok; }
static void scenarioRun() {
  if (g_scenario != "knobgrade") return;
  saveCredsInFlash(); g_routerUp = true; flashSet("ctrl", "2"); calibratedFlash(); boot(); run(30);
  check(knobOnGrade == 1, "on by default");
  BLEDevice::server->cb->onConnect(BLEDevice::server); run(0.1); app({0x00});
  ride(0, 5); check(at(20), "flat road: 20%");
  turnKnob(8); run(0.5); double knob = potToLevel(target) - 20;
  check(knob > 4, "the knob raises the resistance by " + std::to_string((int)knob) + "%");
  ride(0, 10); check(at(20 + knob), "the next grades keep it");
  ride(3, 5); check(at(36 + knob), "a hill comes on top");
  ride(0, 5); check(at(20 + knob), "flat again: still the knob difference");
  for (int i = 0; i < 40; i++) { turnKnob(1); run(0.3); ride(0, 1); turnKnob(-1); run(0.3); ride(0, 1); }
  check(at(20 + knob, 3), "40 turns up and back do not add up to a drift");
  turnKnob(400); run(1); ride(15, 5); check(at(100), "steepest hill and knob right up: stops at 100%");
  turnKnob(-4); run(0.5); double lower = potToLevel(target); ride(15, 5); check(lower < 99 && at(lower), "turning down from there works at once");
  turnKnob(-800); run(1); ride(-5, 5); check(at(0), "knob right down: stops at 0%");
  app({0x04, 50}); check(at(50), "the app sets a resistance directly"); ride(0, 3); check(at(20), "...which ends the knob difference");
  turnKnob(8); run(0.5); ride(0, 3); check(!at(20, 3), "knob difference again (the line above is expected)");
  BLEDevice::server->cb->onDisconnect(BLEDevice::server); run(0.5);
  double before = target; turnKnob(4); run(1); check(target > before, "without an app the knob works as always");
  BLEDevice::server->cb->onConnect(BLEDevice::server); run(0.1); app({0x00}); ride(0, 3); check(at(20), "a new connection starts without a difference");
  knobOnGrade = 0; turnKnob(12); run(0.5); check(!at(20, 3), "option off: the knob still works (the line above is expected)"); ride(0, 3); check(at(20), "...and the next grade replaces it");
  // an app that reconnects and does not ask for control again
  BLEDevice::server->cb->onDisconnect(BLEDevice::server); run(0.5); BLEDevice::server->cb->onConnect(BLEDevice::server); run(0.1);
  app({0x07}); check(chControl->sent.back() == std::vector<uint8_t>({0x80, 0x07, 0x05}), "other commands still need the request");
  ride(3, 1); check(chControl->sent.back() == std::vector<uint8_t>({0x80, 0x11, 0x01}) && at(36), "reconnected without asking: the hill is followed");
  ride(0, 3); check(at(20) && logHas("without asking for it first"), "and it is in the log");
  // the bigger answers are complete, and as long as announced
  { std::string a = http("GET", "/api/schema"); int keys = 0; for (int i = 0; i < N_SETTINGS; i++) if (contains(a, (std::string("{\"key\":\"") + SETTINGS[i].key + "\"").c_str()) && contains(a, SETTINGS[i].help)) keys++;
    check(keys == N_SETTINGS && a.front() == '[' && a.back() == ']' && webServer.declaredLength == a.size() && a.size() > 4096, "settings list complete: " + std::to_string(a.size()) + " bytes");
    calReportText = std::string(300, 'x').c_str(); lastResult = std::string(300, 'y').c_str(); a = http("GET", "/api/state");
    check(a.back() == '}' && webServer.declaredLength == a.size() && a.size() < 2048, "live values fit with long messages: " + std::to_string(a.size()) + " bytes"); std::ofstream("state.json") << a; std::ofstream("schema.json") << http("GET", "/api/schema"); calReportText = ""; lastResult = "";
    a = http("GET", "/api/log", {{"from", "0"}}); check(a.size() > 100 && webServer.declaredLength == a.size(), "log piece complete"); }
  // "Make this my normal"
  knobOnGrade = 1; ride(0, 3); std::string r = http("POST", "/api/normal"); check(webServer.lastCode == 400 && gradeAdjust == 0, "nothing to save without a knob difference");
  turnKnob(2); run(0.5); ride(0, 2); double level = potToLevel(target); int k = (int)lround(knobOffsetPct);
  std::string st = http("GET", "/api/state"); check(contains(st, ("\"grade\":{\"on\":true,\"app\":20,\"knob\":" + std::to_string(k) + "}").c_str()) && k > 0, "the page is told: app 20, knob " + std::to_string(k));
  double t0 = target; r = http("POST", "/api/normal"); check(webServer.lastCode == 200 && gradeAdjust == k && knobOffsetPct == 0 && target == t0, "saved as normal: +" + std::to_string(gradeAdjust) + ", resistance unchanged");
  check(flashGet("grdAdj") == std::to_string(k), "it is in flash");
  ride(0, 5); check(at(level, 1) && target == t0, "the next grades do not move the motor");
  BLEDevice::server->cb->onDisconnect(BLEDevice::server); run(0.5); check(contains(http("GET", "/api/state"), "\"grade\":{\"on\":false"), "app gone: not shown");
  BLEDevice::server->cb->onConnect(BLEDevice::server); run(0.1); app({0x00}); ride(0, 3); check(at(20 + k), "the next app ride starts at the new normal"); ride(3, 3); check(at(36 + k), "hills too");
  knobOnGrade = 0; ride(0, 3); check(at(20) && gradeAdjust == k, "app decides: exactly its hills, the saved normal is kept but not used");
  check(contains(http("GET", "/api/state"), "\"grade\":{\"on\":false"), "app decides: nothing shown");
  turnKnob(8); run(0.5); http("POST", "/api/normal"); check(webServer.lastCode == 400 && gradeAdjust == k, "app decides: nothing can be saved");
  knobOnGrade = 1; ride(0, 3); check(at(20 + k), "knob option on again: the saved normal is back");
  turnKnob(-400); run(1); ride(0, 2); http("POST", "/api/normal"); check(gradeAdjust == -20 && at(0), "never below the allowed range: " + std::to_string(gradeAdjust));
  check(!fault, "no fault");
}
