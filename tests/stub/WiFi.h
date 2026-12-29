#pragma once
#include "Arduino.h"
enum wl_status_t { WL_NO_SHIELD = 255, WL_IDLE_STATUS = 0, WL_NO_SSID_AVAIL = 1, WL_SCAN_COMPLETED = 2, WL_CONNECTED = 3, WL_CONNECT_FAILED = 4, WL_CONNECTION_LOST = 5, WL_DISCONNECTED = 6 };
enum wifi_power_t { WIFI_POWER_19_5dBm = 78, WIFI_POWER_15dBm = 60, WIFI_POWER_11dBm = 44, WIFI_POWER_8_5dBm = 34, WIFI_POWER_5dBm = 20, WIFI_POWER_2dBm = 8 };
enum { WIFI_OFF = 0, WIFI_STA = 1, WIFI_AP = 2, WIFI_AP_STA = 3 };
enum wifi_auth_mode_t { WIFI_AUTH_OPEN = 0, WIFI_AUTH_WPA2_PSK = 3 };
#define WIFI_SCAN_RUNNING (-1)
#define WIFI_SCAN_FAILED (-2)
typedef int arduino_event_id_t;
enum { ARDUINO_EVENT_WIFI_STA_DISCONNECTED = 5 };
union arduino_event_info_t { struct { unsigned char reason; } wifi_sta_disconnected; };
class IPAddress {
 public:
  uint8_t a[4] = {0, 0, 0, 0};
  IPAddress() {}
  IPAddress(uint8_t x, uint8_t y, uint8_t z, uint8_t w) { a[0] = x; a[1] = y; a[2] = z; a[3] = w; }
  String toString() const { char b[24]; snprintf(b, sizeof(b), "%d.%d.%d.%d", a[0], a[1], a[2], a[3]); return String(b); }
};
// the pretend surroundings: networks in range, and whether the router is on
struct SimNet { std::string ssid, pass; int rssi; bool open; };
inline std::vector<SimNet> g_nets;
inline bool g_routerUp = true;
inline uint32_t g_joinDelayUs = 3000000;                 // how long joining a good network takes
class WiFiClass {
 public:
  int modeNow = 0; bool everOn = false; bool apUp = false; int stations = 0; int txPower = -1; bool autoReconnect = true;
  std::string hostname, reqSsid, reqPass;
  bool wantJoin = false; uint32_t beginAt = 0; bool connected = false; bool lastRouterUp = true;
  int scanState = -2; uint32_t scanStart = 0; int beginCalls = 0;
  bool mode(int m) { modeNow = m; if (m != 0) everOn = true; if (!(m & 1)) { connected = false; wantJoin = false; } if (!(m & 2)) apUp = false; return true; }
  void persistent(bool) {}
  void setAutoReconnect(bool b) { autoReconnect = b; }
  void setHostname(const char* h) { hostname = h; }
  void setTxPower(wifi_power_t p) { txPower = (int)p; }
  bool softAP(const char*, const char*, int = 1, int = 0, int = 4) { apUp = (modeNow & 2) != 0; return apUp; }
  IPAddress softAPIP() { return IPAddress(192, 168, 4, 1); }
  int softAPgetStationNum() { return stations; }
  wl_status_t begin(const char* ssid, const char* pass = nullptr) { reqSsid = ssid; reqPass = pass ? pass : ""; wantJoin = true; connected = false; beginAt = g_us; beginCalls++; return status(); }
  bool disconnect(bool off = false, bool = false) { connected = false; wantJoin = false; if (off) mode(0); return true; }
  bool reconnect() { wantJoin = true; beginAt = g_us; return true; }
  const SimNet* find() const { for (auto& n : g_nets) if (n.ssid == reqSsid) return &n; return nullptr; }
  wl_status_t status() {
    if (!(modeNow & 1)) return WL_DISCONNECTED;
    if (g_routerUp && !lastRouterUp) beginAt = g_us;           // the router came back: the next try starts now
    lastRouterUp = g_routerUp;
    if (connected && !g_routerUp) connected = false;           // lost
    if (connected) return WL_CONNECTED;
    if (!wantJoin) return WL_DISCONNECTED;
    uint32_t el = g_us - beginAt;
    const SimNet* n = find();
    if (!n || !g_routerUp) return el > 1000000 ? WL_NO_SSID_AVAIL : WL_DISCONNECTED;
    if (n->pass != reqPass) return el > 2000000 ? WL_CONNECT_FAILED : WL_DISCONNECTED;
    if (el >= g_joinDelayUs) { connected = true; return WL_CONNECTED; }
    return WL_DISCONNECTED;
  }
  IPAddress localIP() { return connected ? IPAddress(192, 168, 1, 50) : IPAddress(); }
  int RSSI() { return connected ? -58 : 0; }
  void setScanTimeout(uint32_t) {}
  int scanCalls = 0;
  int scanNetworks(bool async = false, bool = false, bool = false, uint32_t = 300) { scanCalls++; scanState = -1; scanStart = g_us; return -1; }
  int16_t scanComplete() { if (scanState == -1 && g_us - scanStart > 2000000) scanState = (int)g_nets.size(); return (int16_t)scanState; }
  void onEvent(void (*cb)(arduino_event_id_t, arduino_event_info_t)) {}
  void setSleep(bool) {}
  void scanDelete() { scanState = -2; }
  String SSID(int i) { return String(g_nets[i].ssid); }
  int RSSI(int i) { return g_nets[i].rssi; }
  wifi_auth_mode_t encryptionType(int i) { return g_nets[i].open ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK; }
};
inline WiFiClass WiFi;
