// An app sends the road grade every second; the knob is turned during the ride.
static void app(std::vector<uint8_t> w) { chControl->simulateWrite(w); run(0.1); }
static void ride(double grade, int seconds) { int g = (int)lround(grade * 100); for (int i = 0; i < seconds; i++) { app({0x11, 0, 0, (uint8_t)(g & 255), (uint8_t)((g >> 8) & 255), 0, 0}); run(0.9); } }
static bool at(double pct, double tol = 2.1) { bool ok = fabs(potToLevel(target) - pct) <= tol; if (!ok) printf("   level is %.1f, expected %.1f\n", potToLevel(target), pct); return ok; }
static void scenarioRun() {
  if (g_scenario != "knobgrade") return;
  flashSet("noWifi", "1"); flashSet("ctrl", "2"); calibratedFlash(); boot(); run(30);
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
  check(!fault, "no fault");
}
