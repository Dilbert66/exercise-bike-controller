#pragma once
#include "WiFi.h"
enum HTTPMethod { HTTP_GET = 1, HTTP_POST = 3, HTTP_ANY = 99 };
typedef std::function<void(void)> THandlerFunction;
#define CONTENT_LENGTH_UNKNOWN ((size_t)-1)
inline std::function<void()> g_handleClientHook;         // lets a test make a request "slow"
inline int g_handleClientCalls = 0;
inline std::string g_authUser, g_authPass;               // what the "browser" sent
struct SimClient { IPAddress remoteIP() { return IPAddress(192, 168, 1, 77); } };
class WebServer {
 public:
  struct Route { std::string uri; int method; THandlerFunction fn; };
  std::vector<Route> routes; THandlerFunction notFound; bool begun = false;
  std::map<std::string, std::string> args; std::string curUri; int curMethod = HTTP_GET;
  int lastCode = 0; std::string lastType, lastBody; std::map<std::string, std::string> lastHeaders; std::string pendingKey; bool chunked = false;
  WebServer(int = 80) {}
  void on(const String& uri, THandlerFunction fn) { routes.push_back({uri.s, HTTP_ANY, fn}); }
  void on(const String& uri, HTTPMethod m, THandlerFunction fn) { routes.push_back({uri.s, (int)m, fn}); }
  void onNotFound(THandlerFunction fn) { notFound = fn; }
  void begin() { begun = true; }
  void stop() { begun = false; }
  void handleClient() { g_handleClientCalls++; if (g_handleClientHook) g_handleClientHook(); }
  String arg(const String& n) { auto it = args.find(n.s); return it == args.end() ? String() : String(it->second); }
  bool hasArg(const String& n) { return args.count(n.s) > 0; }
  String uri() { return String(curUri); }
  SimClient client() { return SimClient(); }
  void sendHeader(const String& n, const String& v, bool = false) { lastHeaders[n.s] = v.s; }
  size_t declaredLength = 0;
  void setContentLength(size_t n) { declaredLength = n; chunked = (n == CONTENT_LENGTH_UNKNOWN); }
  void send(int code, const char* type, const String& body) { lastCode = code; lastType = type; lastBody = body.s; }
  void sendContent(const String& c) { lastBody += c.s; }
  void sendContent(const char* c, size_t n) { lastBody.append(c, n); }
  bool authenticate(const char* u, const char* p) { return g_authUser == u && g_authPass == p; }
  void requestAuthentication() { lastCode = 401; lastType = "text/plain"; lastBody = "auth"; }
  // ---- test helper: act as a browser ----
  void request(const char* method, const char* uri) {
    curUri = uri; curMethod = strcmp(method, "POST") == 0 ? HTTP_POST : HTTP_GET;
    lastCode = 0; lastBody.clear(); lastHeaders.clear(); lastType.clear(); chunked = false;
    for (auto& r : routes) if (r.uri == curUri && (r.method == HTTP_ANY || r.method == curMethod)) { r.fn(); return; }
    if (notFound) notFound(); else { lastCode = 404; }
  }
};
