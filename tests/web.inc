static void scenarioRun2();
static void scenarioRun() {
  if (g_scenario == "webcmd") { scenarioRun2(); return; }
  const std::string sc = g_scenario;
  if (sc == "web") {
    if (g_stage > 0) { check(flashHas("calReq"), "after the restart the calibration request is stored for the boot"); return; }
    saveCredsInFlash(); g_routerUp = true;
    boot(); run(2);
    check(webOn && WiFi.status() == WL_CONNECTED, "normal mode, joined");
    { std::string pg = http("GET", "/"); check(pg.size() > 10000 && pg.find("</html>") != std::string::npos, "the whole main page arrives, to the last tag"); }
    // --- log ring ---
    uint32_t p0 = BikeLog.total(); BikeLog.println("hello-log-line");
    std::string b = http("GET", "/api/log", {{"from", std::to_string(p0)}});
    check(contains(b, "hello-log-line") && webServer.lastHeaders["X-Gap"] == "0", "log page returns text, no gap");
    uint32_t nx = strtoul(webServer.lastHeaders["X-Next"].c_str(), 0, 10);
    check(nx == BikeLog.total() || webServer.lastHeaders["X-More"] == "1", "X-Next points at the end (or more follows)");
    for (int i = 0; i < 800; i++) BikeLog.println("filler filler filler filler");   // ~22 kB: wraps the 12 kB ring
    b = http("GET", "/api/log", {{"from", "0"}});
    check(webServer.lastHeaders["X-Gap"] == "1", "an old position now reports a gap");
    check(webServer.lastHeaders["X-More"] == "1" && b.size() <= 2048, "long log arrives in pieces with X-More");
    b = http("GET", "/api/log", {{"from", "4000000000"}});
    check(webServer.lastHeaders["X-Gap"] == "1", "a position from before a restart is a gap, not a crash");
    uint32_t pos = BikeLog.total(); BikeLog.println("tail-line");
    b = http("GET", "/api/log", {{"from", std::to_string(pos)}});
    check(b == "tail-line\n", "polling from the end returns just the new line");
    http("GET", "/log.txt");
    check(webServer.lastBody.size() >= 12000 && contains(webServer.lastBody, "tail-line"), "log.txt holds the ring");

    // --- served only while the motor is idle ---
    calibrated = true; fault = false;
    target = potMax; state = ST_RUN; int c = g_handleClientCalls; run(1);
    check(g_handleClientCalls == c, "motor moving: web server not serviced");
    state = ST_IDLE; run(1);
    check(g_handleClientCalls > c, "motor idle: serviced again");

    // --- pending confirmation by button ---
    calibrated = true; potMin = 370; potMax = 3820; calMin = 370; calMax = 3820;
    std::string st = http("POST", "/api/stage", {{"action", "recal"}});
    check(pendingActive && contains(st, "\"ok\":true"), "recalibration request waits for the bike");
    g_in[PIN_ENC_SW] = 0; run(1.0); g_in[PIN_ENC_SW] = 1; run(0.7);   // long press
    check(pendingActive, "long press does not confirm");
    http("POST", "/api/cancel");
    check(!pendingActive, "cancel from the page works");
    http("POST", "/api/stage", {{"action", "recal"}});
    run(61);
    check(!pendingActive, "unconfirmed request expires after 60 s");
    http("POST", "/api/stage", {{"action", "recal"}});
    click();
    check(!pendingActive && flashHas("calReq"), "single click confirms: calibration flag set");
    run(3);
    check(false, "should restart for calibration");
  }
}
static void scenarioRun2() {
  if (g_scenario != "webcmd") return;
  saveCredsInFlash(); g_routerUp = true; boot(); run(2);
  calibrated = true; fault = false; state = ST_IDLE;
  std::string r = http("POST", "/api/cmd", {{"line", "limits"}});
  check(webServer.lastCode == 200, "'limits' accepted");
  check(!contains(g_serialOut.c_str() + 0, "> limits"), "...but it has not run inside the web request");
  run(0.1);
  check(logHas("> limits   (from the web page)"), "...it runs from the main loop, and is shown in the log");
  r = http("POST", "/api/cmd", {{"line", "setmin 300"}});
  check(webServer.lastCode == 400 && contains(r, "boxes above"), "setmin refused");
  r = http("POST", "/api/cmd", {{"line", "e"}});
  check(webServer.lastCode == 400, "limit edit mode refused");
  r = http("POST", "/api/cmd", {{"line", "limitsreset"}});
  check(webServer.lastCode == 400, "limitsreset refused");
  r = http("POST", "/api/cmd", {{"line", "this line is much longer than thirty-two characters"}});
  check(webServer.lastCode == 400, "over-long line refused");
  r = http("POST", "/api/cmd", {{"line", ""}});
  check(webServer.lastCode == 400, "empty line refused");
  run(30); motorEverMoved = false; run(3);
  r = http("POST", "/api/cmd", {{"line", "c"}});
  run(1);
  check(webServer.lastCode == 200 && pendingActive && pendingKind == PEND_RECAL, "'c' only asks for confirmation at the bike");
  check(!motorEverMoved, "...and the motor did not move");
  pendingActive = false;
  g_serialOut.clear(); http("POST", "/api/cmd", {{"line", "help"}}); run(0.1);
  check(logHas("Commands:") && !logHas("Going to high limit"), "'help' lists the commands and does not move the motor");
  for (const char* bad : {"calibrate", "edit", "clear", "d", "d150", "p", "hello", "xyz", "res", "res x", "t12a", "setup now", "limits please"}) {
    http("POST", "/api/cmd", {{"line", bad}});
    check(webServer.lastCode == 400, std::string("refused: ") + bad);
  }
  for (const char* good : {"+3", "-2", "t1500", "res 40", "limits", "m", "wifi", "trip", "ble", "host off"}) {
    http("POST", "/api/cmd", {{"line", good}}); run(0.1);
    check(webServer.lastCode == 200, std::string("accepted: ") + good);
  }
}
