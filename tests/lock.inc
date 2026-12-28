static void scenarioRun() {
  if (g_scenario != "lock") return;
  flashSet("noWifi", "1"); calibratedFlash(); boot(); run(30);
  target = 2000; potPos = 2000; run(3);
  check(holding, "settled on the target");
  // the reading sits about 90 away, with a lower sample every 0.3 s, as in the log
  bool released = false;
  for (int i = 0; i < 300 && !released; i++) { potPos = (i % 30 == 0) ? 2075 : 2090; run(0.01); if (!holding) released = true; }
  check(released, "a steady error of about 90 with noisy dips starts a correction");
  run(8);
  check(fabs(potPos - target) <= 80, "ends near the target: " + std::to_string((int)potPos));
  // a short dip in the reading (web request) still does not move the motor
  target = 2000; potPos = 2000; run(3); motorEverMoved = false;
  potPos = 1880; run(0.2); potPos = 2000; run(1);
  check(holding && !motorEverMoved, "a 0.2 s dip is ignored");
}
