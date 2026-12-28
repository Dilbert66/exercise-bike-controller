#pragma once
#include "WiFi.h"
class MDNSResponder { public: bool on = false; std::string name;
  bool begin(const char* n) { on = true; name = n; return true; }
  void end() { on = false; }
  void addService(const char*, const char*, int) {} };
inline MDNSResponder MDNS;
