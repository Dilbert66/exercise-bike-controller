static void scenarioRun() {
  if (g_scenario != "shift") return;
  flashSet("noWifi", "1"); calibratedFlash(); boot(); run(30);
  for (int shift : {0, -40, -60, -90}) {
    driveShift = 0; target = 1500; run(4); potPos = 1500;
    driveShift = shift; target = 1415; run(10); double p = potPos;
    check(fabs(p - 1415) <= 80, "reading shifts " + std::to_string(shift) + " while driving: ends at " + std::to_string((int)p));
    double a = potPos; run(5); check(fabs(potPos - a) < 3, "...and stays put");
  }
  driveShift = 0; target = 2500; run(8); check(fabs(potPos - 2500) <= 80, "long move up: " + std::to_string((int)potPos));
  target = 1200; run(8); check(fabs(potPos - 1200) <= 80, "long move down: " + std::to_string((int)potPos));
}
