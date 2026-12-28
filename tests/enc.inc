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
}
