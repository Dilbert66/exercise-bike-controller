static std::map<std::string,std::string> form(const char* ctrl, const char* minUp, const char* btn, const char* ap = "", const char* pw = "") {
  return {{"ctrl",ctrl},{"minUp",minUp},{"pwr","100"},{"minDn","240"},{"tauUp","200"},{"tauDn","150"},{"btn",btn},{"apPass",ap},{"webPass",pw},{"webOff","0"}};
}
static std::string W(const char* a) { return http("POST", "/api/wiz", {{"action", a}}); }
static void knobConfirm() { turnKnob(confirmDir * ENC_DIRECTION * confirmClicks); run(0.5); }
static void scenarioRun() {
  if (g_stage == 0) {                                   // new board with NO button fitted (the default says there is one)
    saveCredsInFlash(); g_routerUp = true; potPos = 1500; boot(); run(8);
    W("start"); run(0.3); check(pendingActive, "start waits");
    turnKnob(-confirmDir * confirmClicks); run(0.5);
    check(wizardActive, "no button: the knob confirms the start (direction not yet known)");
    for (int i = 0; i < 20 && potPos < 2500; i++) W("A");
    W("light"); for (int i = 0; i < 30 && potPos > 900; i++) W("B"); W("heavy");
    check(wizLight > 0 && wizHeavy > 0, "ends saved");
    auto f = form("2", "220", "1", "mypassword1", "pw1234"); f["action"] = "finish";
    http("POST", "/api/wiz", f);
    check(webServer.lastCode == 400 && wizardActive, "finish with 'button fitted' but no press seen is refused");
    f["btn"] = "0"; http("POST", "/api/wiz", f);
    check(webServer.lastCode == 200 && !wizardActive, "finished with options");
    run(4); check(false, "a changed control mode should restart the board");
  } else if (g_stage == 1) {
    g_routerUp = true; boot(); run(8);
    check(controlMode == CONTROL_PWM && !knobHasButton && bikeSetUp && logHas("Control mode: PWM"), "options loaded after restart");
    check(apPassword == "mypassword1" && webPassword == "pw1234", "passwords stored");
    http("GET", "/api/state"); check(webServer.lastCode == 401, "the page now asks for the password");
    g_authUser = "bike"; g_authPass = "pw1234";
    std::string st = http("GET", "/api/state"); 
    check(!contains(st, "mypassword1") && !contains(st, "pw1234") && contains(st, "\"how\":\"knob\""), "passwords are never sent to the page");
    int mid = (potMin + potMax) / 2; typeLine("res 50"); run(8);
    check(fabs(potPos - mid) < 90 && !fault, "PWM control works after switching mode: " + std::to_string((int)potPos) + " vs " + std::to_string(mid));
    http("POST", "/api/opts", form("2", "999", "0")); check(webServer.lastCode == 400, "out of range refused");
    http("POST", "/api/opts", form("2", "200", "0", "short")); check(webServer.lastCode == 400, "short password refused");
    http("POST", "/api/opts", form("2", "200", "1")); check(webServer.lastCode == 400, "'button fitted' refused until one is pressed");
    http("POST", "/api/opts", form("2", "200", "0"));
    check(pendingActive && MIN_PWM_UP == 220, "options wait for confirmation");
    double t0 = target; knobConfirm();
    check(MIN_PWM_UP == 200 && target == t0, "knob confirms, and those clicks do not move the resistance");
    check(apPassword == "mypassword1" && webPassword == "pw1234", "empty password boxes change nothing");
    click(); run(3);
    http("POST", "/api/opts", form("2", "200", "1")); knobConfirm();
    check(knobHasButton, "button accepted once a press was seen");
    http("POST", "/api/opts", form("2", "210", "1")); run(0.3); knobConfirm();
    check(pendingActive && MIN_PWM_UP == 200, "with a button the knob no longer confirms");
    click(); check(MIN_PWM_UP == 210, "the button confirms");
    auto pf = form("2", "210", "1"); pf["pwr"] = "20"; http("POST", "/api/opts", pf); check(webServer.lastCode == 400, "motor power below 30 refused");
    pf["pwr"] = "55"; http("POST", "/api/opts", pf); click(); check(motorPowerPct == 55, "motor power saved");
    drive(200); { int d = std::max(g_duty[PIN_MOTOR_A], g_duty[PIN_MOTOR_B]); check(d == 110, "drive is scaled: " + std::to_string(d)); } drive(0); check(g_duty[PIN_MOTOR_A] == 0 && g_duty[PIN_MOTOR_B] == 0, "zero stays zero");
    { double before = potPos; typeLine(target > (potMin + potMax) / 2 ? "res 75" : "res 25"); run(3); typeLine(potPos > (potMin + potMax) / 2 ? "res 75" : "res 25"); run(10); typeLine("res 50"); run(10); check(!fault && fabs(potPos - (potMin + potMax) / 2.0) < 90 && fabs(potPos - before) > 200, "moves to target at 55 percent power"); }
    http("POST", "/api/cmd", {{"cmd","passreset"}}); run(0.5);
    check(webPassword == "pw1234", "passreset is not accepted from the web page");
    typeLine("passreset"); run(0.5);
    check(webPassword == "" && apPassword == "bikesetup", "passreset from the serial monitor");
    W("reset"); click(); run(3);
    check(false, "factory reset should restart");
  } else {
    g_routerUp = true; boot(); run(2);
    check(controlMode == CONTROL_FULLSPEED && knobHasButton && !bikeSetUp && MIN_PWM_UP == 220 && motorPowerPct == 55, "factory reset restores the built-in values, and keeps the motor power");
  }
}
