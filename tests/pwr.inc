static void scenarioRun() {
  if (g_scenario != "pwr") return;
  auto pct = [](float lvl) { return (lvl - 1) * 100.0f / 31.0f; };
  auto at = [&](float rpm, float lvl, int want) { int got = estimatePowerW(rpm, pct(lvl));
    check(abs(got - want) <= 1, "rpm " + std::to_string((int)rpm) + " level " + std::to_string(lvl) + ": " + std::to_string(got) + " want " + std::to_string(want)); };
  at(60, 5, 21); at(60, 32, 380); at(80, 16, 82); at(80, 16.5, 88); at(80, 32, 602); at(100, 24, 337); at(120, 28, 677);
  at(85, 20, 155); at(30, 32, 190); at(130, 20, 272); at(80, 1, 24); at(3, 20, 0);
  int prev = -1; bool up = true; for (int p = 0; p <= 100; p++) { int w = estimatePowerW(80, p); if (w < prev) up = false; prev = w; }
  check(up, "power never falls as resistance rises");
  pwrTable = 0; check(estimatePowerW(80, 50) == 160, "formula still available"); pwrTable = 1;
}
