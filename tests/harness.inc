// ======================================================================
// Test harness: included AFTER the sketch, so it can reach all of its variables.
// Every restart re-launches this program (RAM is lost, flash survives): scenarios run in stages, one per boot.
// ======================================================================
#include <unistd.h>
#include <fstream>
#include <sstream>
#include <climits>

static int g_pass = 0, g_fail = 0;
static std::string g_exePath, g_scenario;
static int g_stage = 0;
static const char* FLASH_FILE = "/tmp/bike_flash.dat";

static void check(bool ok, const std::string& what) {
  if (ok) g_pass++; else g_fail++;
  printf("  %s: %s\n", ok ? "PASS" : "FAIL", what.c_str());
}
static std::string hexenc(const std::string& s) { std::string o; char b[4]; for (unsigned char c : s) { snprintf(b, sizeof b, "%02x", c); o += b; } return o; }
static std::string hexdec(const std::string& s) { std::string o; for (size_t i = 0; i + 1 < s.size(); i += 2) o += (char)strtol(s.substr(i, 2).c_str(), nullptr, 16); return o; }
static void saveFlash() { std::ofstream f(FLASH_FILE); for (auto& kv : g_flash) f << hexenc(kv.first) << " " << hexenc(kv.second) << "\n"; }
static void loadFlash() { std::ifstream f(FLASH_FILE); std::string a, b; while (f >> a) { if (!(f >> b)) b = ""; g_flash[hexdec(a)] = hexdec(b); } }
static bool logHas(const char* t) { return g_serialOut.find(t) != std::string::npos; }
static void flashSet(const char* key, const char* v) { g_flash[std::string("bikecfg/") + key] = v; }
static bool flashHas(const char* key) { return g_flash.count(std::string("bikecfg/") + key) > 0; }
static std::string flashGet(const char* key) { auto it = g_flash.find(std::string("bikecfg/") + key); return it == g_flash.end() ? "" : it->second; }

// ---- the mechanism: pot position follows the motor ----
static int driveShift = 0;            // reading error while the motor drives downward
static int driveShiftUp = 0;          // ...and while it drives upward
static double plantSpeed = 450;       // full-power speed of the motor with momentum (counts/s)
static double plantCoast = 0.09;      // how slowly it runs down after power-off (s)
static double plantDead = 80, plantTau = 0.10;   // start-up delay (ms) and how fast it gets up to speed (s)
static double plantSpring = 0;        // the spring pulls upward: share of the speed it adds going up and takes going down, where it is strongest...
static bool plantSpringHigh = true;   // ...at the high end (true) or the low end, fading to a third at the other end
static double plantBack = 0;          // counts the spring pushes the mechanism back up after a downward move, at its strongest
static double springAt(double p) { double f = std::min(1.0, std::max(0.0, (p - 200) / 2600)); return 1.0 / 3 + 2.0 / 3 * (plantSpringHigh ? f : 1 - f); }
static double backLeft = 0;
static int spikeOff = 0;
static bool inertial = false; static double plantV = 0, driveAge = 0;
static double plantMin = 120; static bool motorDead = false;
static double potPos = 2000, speedUp = 400, speedDown = 400;
static int curDir = 0; static double drivenMs = 0;
static bool motorEverMoved = false, wifiOnWhenMotorMoved = false, oldPinsTouched = false;
struct Timed { uint32_t atUs; std::function<void()> fn; bool done; };
static std::vector<Timed> g_timed;
static void schedule(double afterSec, std::function<void()> fn) { g_timed.push_back({g_us + (uint32_t)(afterSec * 1e6), fn, false}); }
static void plant(uint32_t ms) {
  for (auto& t : g_timed) if (!t.done && (int32_t)(g_us - t.atUs) >= 0) { t.done = true; t.fn(); }
  if (g_out[25] || g_out[26] || g_out[27]) oldPinsTouched = true;       // the old motor pins must never be used
  bool en = g_out[PIN_ENABLE] || g_duty[PIN_ENABLE] > 0; int a = g_out[PIN_MOTOR_A] || g_duty[PIN_MOTOR_A] > 0, b = g_out[PIN_MOTOR_B] || g_duty[PIN_MOTOR_B] > 0;
  int dir = (en && a && !b) ? 1 : (en && !a && b) ? -1 : 0;
  if (dir) { motorEverMoved = true; if (WiFi.everOn) wifiOnWhenMotorMoved = true; }
  if (inertial) {                                   // a motor with momentum: speed follows the duty, brake stops faster than coasting
    bool braking = en && a && b;
    int dd = std::max(g_duty[PIN_ENABLE], std::max(g_duty[PIN_MOTOR_A], g_duty[PIN_MOTOR_B])); double duty = dd > 0 ? dd / 255.0 : 1.0;
    if (dir) driveAge += ms; else driveAge = 0;
    double want = (dir && (driveAge > plantDead || fabs(plantV) > 40)) ? dir * plantSpeed * duty * (1 + dir * plantSpring * springAt(potPos)) : 0.0;
    double tau = braking ? 0.035 : (dir ? plantTau : plantCoast * (1 + (plantV > 0 ? 1 : -1) * plantSpring * springAt(potPos)));
    plantV += (want - plantV) * (1 - exp(-(ms / 1000.0) / tau));
    potPos += plantV * ms / 1000.0;
    if (dir) backLeft = dir < 0 && plantV < -40 ? plantBack * springAt(potPos) : 0;
    else if (backLeft > 0 && plantV > -60) { double b = std::min(backLeft, plantBack * ms / 150.0); potPos += b; backLeft -= b; }
  }
  if (dir != curDir) { curDir = dir; drivenMs = 0; }
  if (dir && !inertial) { drivenMs += ms; if (drivenMs > 300) if (!motorDead) potPos += dir * (dir > 0 ? speedUp : speedDown) * ms / 1000.0; }
  if (potPos < plantMin) potPos = plantMin; if (potPos > 4000) potPos = 4000;
  g_pot = (int)potPos + spikeOff + (dir < 0 ? driveShift : dir > 0 ? driveShiftUp : 0);
}
static void run(double seconds) { uint32_t end = g_us + (uint32_t)(seconds * 1e6); while ((int32_t)(g_us - end) < 0) { g_us += 2000; plant(2); loop(); } }
static void click(int heldMs = 120) { g_in[PIN_ENC_SW] = 0; run(heldMs / 1000.0); g_in[PIN_ENC_SW] = 1; run(0.7); }   // press, release, wait out the double-click window
static void turnKnob(int clicks) { noInterrupts(); encCount += (int32_t)clicks * COUNTS_PER_DETENT; interrupts(); }

// ---- the browser ----
static std::string http(const char* method, const char* uri, std::map<std::string, std::string> args = {}) {
  webServer.args = args;
  webServer.request(method, uri);
  return webServer.lastBody;
}
static void saveJson(const char* name, const std::string& body) { std::ofstream f(std::string("out/") + name + ".json"); f << body; }
static bool contains(const std::string& hay, const char* needle) { return hay.find(needle) != std::string::npos; }

// ---- every restart is a real restart ----
static void doRestart() {
  size_t p = g_serialOut.rfind("RESTART requested:");
  if (p != std::string::npos) { size_t e = g_serialOut.find('\n', p); printf("   [restart] %s\n", g_serialOut.substr(p, e - p).c_str()); }
  fflush(stdout);
  saveFlash();
  char st[16]; snprintf(st, sizeof st, "%d", g_stage + 1);
  execl(g_exePath.c_str(), g_exePath.c_str(), g_scenario.c_str(), st, (char*)nullptr);
  perror("exec"); exit(99);
}
static void defaultNets() {
  g_nets.clear();
  g_nets.push_back({"HomeNet", "secret123", -52, false});
  g_nets.push_back({"Neighbour <b>\"WiFi\"</b>", "neighbourpw", -70, false});
  g_nets.push_back({"CafeOpen", "", -80, true});
}
static void saveCredsInFlash(const char* ssid = "HomeNet", const char* pass = "secret123") { flashSet("wSsid", ssid); flashSet("wPass", pass); }
static void calibratedFlash() {                       // a calibrated bike
  calMin = 370; calMax = 3820; potMin = 370; potMax = 3820; saveLimits();
}
static void boot() { setup(); }
static void summary() { printf("RESULT %s: %d passed, %d failed\n", g_scenario.c_str(), g_pass, g_fail); fflush(stdout); exit(g_fail ? 1 : 0); }
static void nextBoot() { ESP.restart(); }           // re-launches with the next stage (never returns)
static void scenarioRun();
int main(int argc, char** argv) {
  char path[PATH_MAX]; ssize_t n = readlink("/proc/self/exe", path, sizeof(path) - 1); path[n > 0 ? n : 0] = 0; g_exePath = path;
  g_scenario = argc > 1 ? argv[1] : "";
  g_stage = argc > 2 ? atoi(argv[2]) : 0;
  if (g_stage > 0) loadFlash(); else remove(FLASH_FILE);
  g_us = 1000000;
  g_restartHook = doRestart;
  g_delayHook = plant;
  g_serialEcho = getenv("ECHO") != nullptr;
  defaultNets();
  printf("== %s, boot %d ==\n", g_scenario.c_str(), g_stage);
  scenarioRun();
  summary();
}
