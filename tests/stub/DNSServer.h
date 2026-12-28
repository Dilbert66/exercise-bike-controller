#pragma once
#include "WiFi.h"
enum class DNSReplyCode { NoError = 0 };
class DNSServer { public: bool started = false;
  void setErrorReplyCode(DNSReplyCode) {}
  bool start(uint16_t, const String&, const IPAddress&) { started = true; return true; }
  void processNextRequest() {}
  void stop() { started = false; } };
