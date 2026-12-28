static void scenarioRun() {
  if (g_scenario != "jerk") return;
  flashSet("noWifi", "1"); calibratedFlash(); boot(); run(30);
  inertial = true;
  int worst = 0, total = 0; double worstOver = 0;
  double moves[][2] = {{1300,1962},{2700,1962},{1700,1962},{1000,2500},{3000,1500},{400,1200},{3200,3700},{900,500}};
  for (auto& m : moves) {
    potPos = m[0]; plantV = 0; target = m[0]; holding = false; run(2);
    target = m[1]; int dirSign = m[1] > m[0] ? 1 : -1;
    int starts = 0; bool was = false; double over = 0;
    for (int i = 0; i < 1800; i++) {
      run(0.01);
      bool on = curDir != 0;
      if (on && !was) starts++;
      was = on;
      over = std::max(over, (potPos - m[1]) * dirSign);
    }
    printf("   %4.0f -> %4.0f: motor started %d time(s), overshoot %.0f, ends %.0f\n", m[0], m[1], starts, over, potPos);
    total += starts; worst = std::max(worst, starts); worstOver = std::max(worstOver, over);
    check(fabs(potPos - m[1]) <= 80, "ends near the target");
  }
  printf("   TOTAL starts %d over 8 moves, worst %d, worst overshoot %.0f\n", total, worst, worstOver);
}
