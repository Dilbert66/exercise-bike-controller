static void scenarioRun() {
  if (g_scenario != "enc") return;
  flashSet("noWifi", "1"); calibratedFlash(); boot(); run(30);
  target = 2000; potPos = 2000; run(3);
  float t0 = target; turnKnob(1); run(0.3);
  check(fabs((target - t0) - 25) < 0.5, "one slow click: target +25, got " + std::to_string(target - t0));
  run(1); t0 = target; turnKnob(1); run(0.3); turnKnob(1); run(0.3);
  check(fabs((target - t0) - 50) < 0.5, "two slow clicks (0.3 s apart): +50, got " + std::to_string(target - t0));
  run(1); t0 = target; for (int i = 0; i < 4; i++) { turnKnob(1); run(0.05); }
  check(target - t0 >= 25 + 3 * 100 - 0.5 && target - t0 <= 400, "four quick clicks: first +25 then +100 each, got " + std::to_string(target - t0));
  run(1); t0 = target; turnKnob(-1); run(0.3);
  check(fabs((target - t0) + 25) < 0.5, "one slow click the other way: -25");
  run(6);
  check(fabs(potPos - target) < 60, "the motor follows the larger target: pos " + std::to_string((int)potPos) + " target " + std::to_string((int)target));
  typeLine("+1"); run(0.3); 
  // a contact that flickers, at rest and half way to the next click
  auto flick = [](int times, int d) { for (int i = 0; i < times; i++) { encCount += d; run(0.01); encCount -= d; run(0.01); } };
  for (int start : {-2, 0, 3}) {
    turnKnob(start); run(1); t0 = target; flick(20, -1); flick(20, 1);
    check(target == t0, "flicker at rest is not a click (knob at " + std::to_string(currentDetent()) + ")");
    encCount += 2; run(1); t0 = target; flick(20, 1); float t1 = target; flick(20, 1); encCount += 2; run(0.3);
    check(fabs(t1 - t0) <= 25 && target == t1, "flicker half way counts once at most, and the click is complete");
  }
  run(1); t0 = target; turnKnob(-3); run(0.3); check(target < t0, "turning still works after that");
}
