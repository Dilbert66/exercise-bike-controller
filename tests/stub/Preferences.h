#pragma once
#include "Arduino.h"
inline std::map<std::string, std::string> g_flash;      // the simulated flash (lives as long as the test program)
class Preferences {
  std::string ns; bool ro = false;
  std::string k(const char* key) const { return ns + "/" + key; }
 public:
  bool begin(const char* n, bool readOnly = false) { ns = n; ro = readOnly; return true; }
  void end() {}
  bool isKey(const char* key) { return g_flash.count(k(key)) > 0; }
  bool remove(const char* key) { return g_flash.erase(k(key)) > 0; }
  bool clear() {                                  // like the real one: only this namespace
    std::string pre = k("");
    for (auto it = g_flash.begin(); it != g_flash.end();) { if (it->first.compare(0, pre.size(), pre) == 0) it = g_flash.erase(it); else ++it; }
    return true;
  }
  int getInt(const char* key, int d = 0) { auto it = g_flash.find(k(key)); return it == g_flash.end() ? d : atoi(it->second.c_str()); }
  size_t putInt(const char* key, int v) { if (ro) return 0; g_flash[k(key)] = std::to_string(v); return 4; }
  uint32_t getUInt(const char* key, uint32_t d = 0) { auto it = g_flash.find(k(key)); return it == g_flash.end() ? d : (uint32_t)strtoul(it->second.c_str(), nullptr, 10); }
  size_t putUInt(const char* key, uint32_t v) { if (ro) return 0; g_flash[k(key)] = std::to_string(v); return 4; }
  String getString(const char* key, const String& d = String()) { auto it = g_flash.find(k(key)); return it == g_flash.end() ? d : String(it->second); }
  size_t putString(const char* key, const String& v) { if (ro) return 0; g_flash[k(key)] = v.s; return v.length(); }
};
