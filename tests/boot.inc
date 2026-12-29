
static bool hasRoute(const char* uri) { for (auto& r : webServer.routes) if (r.uri == uri) return true; return false; }
static double elapsedSince(uint32_t t0) { return (g_us - t0) / 1e6; }
static void releaseButton() { g_in[PIN_ENC_SW] = 1; }
static void pressButton() { g_in[PIN_ENC_SW] = 0; }

static void scenarioRun() {
  const std::string sc = g_scenario;

  // ---------------------------------------------------------------------------------------------------------------
  // A brand-new bike: no Wi-Fi saved -> the setup network opens by itself -> the owner enters the Wi-Fi -> restart -> joined
  if (sc == "nowifi") {
    if (g_stage == 0) {
      calibratedFlash(); boot();
      check(setupMode, "no Wi-Fi saved: the bike opened setup mode by itself");
      check(autoSetup, "...and knows it was automatic");
      check(contains(setupWhy.c_str(), "No home Wi-Fi"), std::string("...with a reason for the owner: ") + setupWhy.c_str());
      check(WiFi.apUp && WiFi.modeNow == WIFI_AP_STA, "the Bike-Setup network is up (AP+STA radio mode, so networks can be tested)");
      check(BLEDevice::server == nullptr, "Bluetooth is not started in setup mode");
      check(hasRoute("/api/wifi/connect") && !hasRoute("/api/state") && !hasRoute("/api/stage") && !hasRoute("/api/log"),
            "only the Wi-Fi page routes exist (no limits / calibration / log routes)");
      check(!motorEverMoved && !g_out[PIN_ENABLE] && !g_out[PIN_MOTOR_A] && !g_out[PIN_MOTOR_B], "the motor is off");
      check(g_isr[SENSOR_PIN] == nullptr, "speed sensor interrupt detached in setup mode");

      std::string page = http("GET", "/");
      check(contains(page, "Bike Wi-Fi setup") && contains(page, "Find networks") && !contains(page, "Safety limits"), "the setup page is the Wi-Fi page only");
      std::string st = http("GET", "/api/wifi/status"); saveJson("wifi_status_idle", st);
      check(contains(st, "\"state\":\"idle\"") && contains(st, "\"auto\":true") && contains(st, "No home Wi-Fi"), "status: idle, automatic, reason given");
      http("GET", "/generate_204");
      check(webServer.lastCode == 302 && webServer.lastHeaders["Location"] == "http://192.168.4.1/", "phones' captive-portal probes are sent to the page");

      // scan
      st = http("GET", "/api/wifi/scan");
      check(contains(st, "\"scanning\":true"), "scan starts");
      run(3);
      st = http("GET", "/api/wifi/scan"); saveJson("wifi_scan", st);
      check(contains(st, "\"scanning\":false") && contains(st, "HomeNet") && contains(st, "CafeOpen"), "scan result lists the networks");
      check(contains(st, "Neighbour <b>\\\"WiFi\\\"</b>"), "a hostile network name is escaped in the JSON (the page shows it as text only)");
      check(contains(st, "\"open\":true") && contains(st, "\"open\":false"), "open and protected networks are told apart");

      // pressing "Find networks" again and again
      int calls = WiFi.scanCalls;
      check(calls == 1, "the bike searched once by itself at start");
      http("GET", "/api/wifi/scan", {{"start", "1"}});
      check(contains(webServer.lastBody, "HomeNet"), "asking again right after a search returns its list, without a new search");
      run(4);
      st = http("GET", "/api/wifi/scan");
      check(contains(st, "HomeNet") && WiFi.scanCalls == calls, "the list is kept: reading it does not start a search");
      for (int i = 0; i < 8; i++) { st = http("GET", "/api/wifi/scan", {{"start", "1"}}); check(contains(st, "\"scanning\":true"), "a new search is running"); run(0.2); }
      st = http("POST", "/api/wifi/connect", {{"ssid", "HomeNet"}, {"pass", "secret123"}});
      check(webServer.lastCode == 400 && contains(st, "still searching") && wtState == WT_IDLE, "joining a network during a search is refused");
      run(3);
      st = http("GET", "/api/wifi/scan");
      check(contains(st, "\"scanning\":false") && contains(st, "HomeNet") && WiFi.scanCalls == calls + 1, "8 presses gave one search");

      // refusals
      st = http("POST", "/api/wifi/connect", {{"ssid", ""}, {"pass", "whatever1"}});
      check(webServer.lastCode == 400 && contains(st, "network name"), "empty network name refused");
      st = http("POST", "/api/wifi/connect", {{"ssid", "HomeNet"}, {"pass", "short"}});
      check(webServer.lastCode == 400 && contains(st, "8 to 63"), "a password shorter than 8 characters refused");
      check(wtState == WT_IDLE && !flashHas("wSsid"), "...and nothing was tried or saved");

      // wrong password
      http("POST", "/api/wifi/connect", {{"ssid", "HomeNet"}, {"pass", "wrongpass99"}});
      st = http("POST", "/api/wifi/connect", {{"ssid", "HomeNet"}, {"pass", "wrongpass99"}});
      check(webServer.lastCode == 400 && contains(st, "still trying"), "a second attempt while one is running is refused");
      run(25);
      st = http("GET", "/api/wifi/status"); saveJson("wifi_status_fail1", st);
      check(contains(st, "\"state\":\"fail\"") && contains(st, "Check the password"), "wrong password: failure with advice on the page");
      check(!flashHas("wSsid"), "...and nothing is saved");
      check(!WiFi.wantJoin, "...and the bike stops retrying (retries would keep moving the radio channel)");

      // unknown network
      http("POST", "/api/wifi/connect", {{"ssid", "NoSuchNet"}, {"pass", "password123"}});
      run(25);
      st = http("GET", "/api/wifi/status");
      check(contains(st, "\"state\":\"fail\"") && contains(st, "cannot see a network called 'NoSuchNet'"), "unknown network: failure that names it");

      // good network
      http("POST", "/api/wifi/connect", {{"ssid", "HomeNet"}, {"pass", "secret123"}});
      st = http("GET", "/api/wifi/status");
      check(contains(st, "\"state\":\"connecting\""), "status shows 'connecting' while trying");
      run(10);
      st = http("GET", "/api/wifi/status"); saveJson("wifi_status_ok", st);
      check(contains(st, "\"state\":\"ok\"") && contains(st, "192.168.1.50") && contains(st, "\"saved\":true") && contains(st, "\"savedSsid\":\"HomeNet\""), "good network: connected, address shown, saved");
      check(flashGet("wSsid") == "HomeNet" && flashGet("wPass") == "secret123", "the details are in flash");
      http("POST", "/api/exit");
      run(3);                                 // restart after the page has had its answer
      check(false, "the bike should have restarted by now");
    } else if (g_stage == 1) {
      g_routerUp = true;
      uint32_t t0 = g_us;
      boot();
      check(!setupMode, "after the restart: normal mode");
      check(WiFi.status() == WL_CONNECTED && WiFi.hostname == "bike", "joined the saved network as 'bike'");
      check(elapsedSince(t0) < 6.0, "start-up waited only for the join, not the whole 20 s");
      check(hasRoute("/api/state") && hasRoute("/api/log") && !hasRoute("/api/wifi/connect"), "normal routes registered (not the setup ones)");
      check(BLEDevice::server != nullptr, "Bluetooth is running");
      run(1);
      check(MDNS.on && MDNS.name == "bike", "http://bike.local announced");
      check(logHas("Web: joined 'HomeNet'") && logHas("http://192.168.1.50"), "the log tells the owner where to open the page");
      std::string page = http("GET", "/");
      check(contains(page, "Exercise bike") && contains(page, "Live log"), "the full page is served");
      check(!oldPinsTouched, "GPIO 25/26/27 were never used");
    }
    return;
  }

  // ---------------------------------------------------------------------------------------------------------------
  // Wi-Fi saved but the router is off -> wait 20 s -> setup opens by itself -> nobody comes -> after 3 min ride without waiting
  if (sc == "router_down") {
    if (g_stage == 0) {
      saveCredsInFlash(); calibratedFlash();
      g_routerUp = false;
      uint32_t t0 = g_us;
      boot();
      double waited = elapsedSince(t0);
      check(waited > 20.0 && waited < 23.0, "waited about 20 s for the saved network (" + std::to_string(waited) + " s)");
      check(setupMode && autoSetup, "then opened the setup network by itself");
      check(contains(setupWhy.c_str(), "'HomeNet'") && contains(setupWhy.c_str(), "could not join"), std::string("reason names the network: ") + setupWhy.c_str());
      check(!WiFi.wantJoin && WiFi.apUp, "the retries toward the router were stopped before the setup network opened");
      check(BLEDevice::server == nullptr && !motorEverMoved, "no Bluetooth, motor off");
      check(flashGet("wSsid") == "HomeNet", "the saved Wi-Fi is kept (the router may just be off)");
      std::string st = http("GET", "/api/wifi/status");
      check(contains(st, "\"saved\":true") && contains(st, "\"auto\":true"), "the page offers the saved network and the automatic notice");
      run(120);
      check(setupMode && ESP.restarts == 0, "still waiting after 2 minutes");
      run(35);
      check(logHas("ends in 30 seconds"), "the owner is warned 30 s before the end");
      run(40);
      check(false, "should have restarted by now (3 minutes without use)");
    } else if (g_stage == 1) {
      g_routerUp = false;
      check(flashHas("wifiSkip"), "the 'ride now' flag was stored by the idle timeout");
      uint32_t t0 = g_us;
      boot();
      check(!flashHas("wifiSkip"), "...and is used up by this start (the next start waits for Wi-Fi again)");
      check(elapsedSince(t0) < 1.5, "this start did not wait for the Wi-Fi (" + std::to_string(elapsedSince(t0)) + " s)");
      check(!setupMode && BLEDevice::server != nullptr, "normal mode, Bluetooth running");
      check(WiFi.beginCalls >= 1 && hasRoute("/api/state"), "the Wi-Fi is tried in the background and the routes are ready");
      run(10);
      check(WiFi.status() != WL_CONNECTED, "(router still off)");
      run(40);
      check(logHas("not connected to 'HomeNet', trying again"), "the bike retries by itself every 30 s");
      g_routerUp = true;
      run(40);
      check(WiFi.status() == WL_CONNECTED && logHas("Web: joined 'HomeNet'"), "the router came back: joined without restarting");
      g_routerUp = false;
      run(1);
      check(logHas("Wi-Fi connection was lost") && !setupMode, "a lost connection only logs: the bike never jumps into setup mid-ride");
      nextBoot();
    } else if (g_stage == 2) {
      g_routerUp = false;
      boot();
      check(setupMode && autoSetup, "the start after that waits for the Wi-Fi again and opens setup again if it is still down");
    }
    return;
  }

  // ---------------------------------------------------------------------------------------------------------------
  // Pressing the button during the 20 s wait rides at once
  if (sc == "wait_button") {
    saveCredsInFlash();
    g_routerUp = false;
    uint32_t t0 = g_us;
    schedule(4.0, pressButton);
    schedule(4.5, releaseButton);
    boot();
    check(elapsedSince(t0) >= 3.9 && elapsedSince(t0) < 6.0, "the wait ended when the button was pressed (" + std::to_string(elapsedSince(t0)) + " s)");
    check(!setupMode && BLEDevice::server != nullptr, "normal mode, Bluetooth running");
    check(logHas("Wi-Fi: skipped"), "the log says the wait was skipped");
    check(webOn && WiFi.wantJoin, "the Wi-Fi keeps trying in the background");
    g_routerUp = true;
    run(30);
    check(WiFi.status() == WL_CONNECTED, "...and joins when the router appears");
    return;
  }

  // ---------------------------------------------------------------------------------------------------------------
  // The automatic setup can be left with the button
  if (sc == "autosetup_button") {
    if (g_stage == 0) {
      boot();
      check(setupMode && autoSetup, "automatic setup open");
      run(5);
      check(ESP.restarts == 0, "nothing happens by itself within 5 s");
      pressButton(); run(0.3); releaseButton();
      run(1);
      check(false, "the button should have restarted the bike");
    } else if (g_stage == 1) {
      check(flashHas("wifiSkip"), "ride-now flag stored");
      boot();
      check(!setupMode && !webOn, "rides at once, Bluetooth only (no Wi-Fi saved)");
      check(logHas("no home network is saved (Bluetooth only)"), "the log says how to add one");
      check(BLEDevice::server != nullptr, "Bluetooth running");
      run(2);
      nextBoot();
    } else {
      boot();
      check(setupMode && autoSetup, "the next start offers the setup again (it was only 'ride now', not 'do not ask again')");
    }
    return;
  }

  // ---------------------------------------------------------------------------------------------------------------
  // "Bluetooth only, do not ask again", then a manual setup brings Wi-Fi back
  if (sc == "bt_only") {
    if (g_stage == 0) {
      saveCredsInFlash();
      g_routerUp = false;
      boot();
      check(setupMode && autoSetup, "setup opened (router down)");
      http("POST", "/api/wifi/skip", {{"forever", "1"}});
      check(!flashHas("wSsid") && flashHas("noWifi"), "Wi-Fi forgotten and 'do not ask again' stored");
      run(3);
      check(false, "should have restarted");
    } else if (g_stage == 1) {
      boot();
      check(!setupMode && !webOn, "no setup, no web page: Bluetooth only");
      check(BLEDevice::server != nullptr, "Bluetooth running");
      check(logHas("(Bluetooth only)"), "the log explains");
      typeLine("setup");
      run(1);
      check(false, "'setup' should have restarted the bike");
    } else if (g_stage == 2) {
      check(flashHas("bootSetup"), "serial 'setup' stored the request");
      boot();
      check(setupMode && !autoSetup && setupWhy.length() == 0, "manual setup: not automatic");
      run(250);
      check(setupMode && ESP.restarts == 0, "a manual setup is NOT cut short after 3 minutes (it has the 10 minute limit)");
      http("POST", "/api/wifi/connect", {{"ssid", "HomeNet"}, {"pass", "secret123"}});
      run(10);
      check(flashHas("wSsid") && !flashHas("noWifi"), "saving a Wi-Fi switches 'Bluetooth only' off again");
      run(620);
      check(false, "should have restarted after 10 minutes idle");
    } else if (g_stage == 3) {
      check(!flashHas("wifiSkip"), "a manual setup that timed out does not set the ride-now flag");
      boot();
      check(!setupMode && WiFi.status() == WL_CONNECTED, "joins the Wi-Fi normally");
    }
    return;
  }

  // ---------------------------------------------------------------------------------------------------------------
  // "Ride now" from the page keeps the saved Wi-Fi
  if (sc == "ride_now") {
    if (g_stage == 0) {
      saveCredsInFlash();
      g_routerUp = false;
      boot();
      check(setupMode, "setup open");
      http("POST", "/api/wifi/skip", {{"forever", "0"}});
      check(flashHas("wSsid") && flashHas("wifiSkip") && !flashHas("noWifi"), "Wi-Fi kept, ride-now flag stored");
      run(3);
      check(false, "should have restarted");
    } else {
      g_routerUp = false;
      boot();
      check(!setupMode && BLEDevice::server != nullptr && webOn, "riding, with the Wi-Fi tried in the background");
    }
    return;
  }

  // ---------------------------------------------------------------------------------------------------------------
  // Forgetting the Wi-Fi on the setup page
  if (sc == "forget") {
    saveCredsInFlash();
    typeLine("setup");
    g_routerUp = true;
    setFlag("bootSetup");
    boot();
    check(setupMode && !autoSetup, "manual setup with a saved network");
    std::string st = http("GET", "/api/wifi/status");
    check(contains(st, "\"saved\":true") && contains(st, "\"savedSsid\":\"HomeNet\""), "the page shows the saved network");
    http("POST", "/api/wifi/forget");
    check(!flashHas("wSsid") && !flashHas("wPass"), "forgotten");
    st = http("GET", "/api/wifi/status");
    check(contains(st, "\"saved\":false"), "the page now shows none");
    return;
  }

  // ---------------------------------------------------------------------------------------------------------------
  // Serial commands for the Wi-Fi
  if (sc == "serial_wifi") {
    saveCredsInFlash();
    boot();
    run(1);
    check(webOn && WiFi.status() == WL_CONNECTED, "normal mode, joined");
    g_serialOut.clear(); typeLine("wifi"); run(0.2);
    check(logHas("saved network 'HomeNet'") && logHas("192.168.1.50"), "'wifi' shows the saved network and the address");
    g_serialOut.clear(); typeLine("wifi off"); run(0.2);
    check(!webOn && WiFi.modeNow == WIFI_OFF && logHas("Wi-Fi switched off"), "'wifi off' switches the radio off");
    int calls = g_handleClientCalls; run(2);
    check(g_handleClientCalls == calls, "...and the web server is no longer serviced");
    g_serialOut.clear(); typeLine("wifi on"); run(5);
    check(webOn && WiFi.status() == WL_CONNECTED, "'wifi on' joins again");
    g_serialOut.clear(); typeLine("wififorget"); run(0.2);
    check(!flashHas("wSsid") && logHas("forgotten"), "'wififorget' clears the saved network");
    return;
  }

  printf("unknown scenario '%s'\n", sc.c_str());
  g_fail++;
}
