static void scenarioRun() {
  if (g_scenario != "hunt") return;
  flashSet("noWifi", "1"); calibratedFlash();
  boot(); run(5);
  check(calibrated, "bike is calibrated after boot");
  check(!oldPinsTouched, "old pins untouched");
  target = 2116; potPos = 2140; run(8);
  int movesBefore = 0; (void)movesBefore;
  bool moved = false; double p0 = potPos;
  // a 60 ms dip of -150 counts every second, for 30 s (what a web page poll does to the ADC)
  for (int i = 0; i < 30; i++) {
    spikeOff = -150; run(0.06); spikeOff = 0; run(0.94);
    if (state != ST_IDLE || fabs(potPos - p0) > 1) moved = true;
  }
  check(!moved, "30 brief reading dips: the motor never starts a move");
  // a real change must still be followed
  target = 2116; potPos = 2300; run(6);
  check(fabs(potPos - 2116) < 80, "a real displacement (+160) is still corrected, pos=" + std::to_string((int)potPos));
}
