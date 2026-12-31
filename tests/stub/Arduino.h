// Host-side stand-in for the Arduino-ESP32 core, just enough to compile and test the bike sketch.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <cstdarg>
#include <string>
#include <vector>
#include <map>
#include <deque>
#include <functional>
#include <algorithm>
typedef uint8_t byte;
#define IRAM_ATTR
#define DRAM_ATTR
#define PROGMEM
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define INPUT_PULLUP 2
#define RISING 1
#define FALLING 2
#define CHANGE 3
#define ADC_11db 3
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
using std::abs;
template <class T, class U> auto min(T a, U b) -> typename std::common_type<T, U>::type { return a < b ? a : b; }
template <class T, class U> auto max(T a, U b) -> typename std::common_type<T, U>::type { return a > b ? a : b; }

// ---- simulated hardware (the test programs read and set these) ----
inline uint32_t g_us = 1000000;                        // the clock, in microseconds
inline int g_pot = 2000;                               // what analogRead returns
inline int g_in[64];                                   // levels of input pins (1 = released, 0 = pressed)
inline int g_out[64];                                  // levels the sketch wrote to output pins
inline void (*g_isr[64])();
inline std::function<void(uint32_t)> g_delayHook;      // called with the milliseconds of every simulated delay step
inline bool g_serialEcho = false;
inline std::string g_serialOut;                        // everything the sketch printed
inline std::deque<char> g_serialIn;                    // what the "user" typed
struct InitSim { InitSim() { for (int i = 0; i < 64; i++) { g_in[i] = 1; g_out[i] = 0; g_isr[i] = nullptr; } } };
inline InitSim g_initSim;

inline uint32_t millis() { return g_us / 1000; }
inline uint32_t micros() { return g_us; }
inline void delay(uint32_t ms) {
  while (ms > 0) { uint32_t step = ms > 5 ? 5 : ms; g_us += step * 1000; if (g_delayHook) g_delayHook(step); ms -= step; }
}
inline void delayMicroseconds(uint32_t us) { g_us += us; }
inline void yield() {}
inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int v) { g_out[pin] = v; }
inline int digitalRead(int pin) { return g_in[pin]; }
inline int analogRead(int) { return g_pot; }
inline void analogReadResolution(int) {}
inline void analogSetPinAttenuation(int, int) {}
inline int digitalPinToInterrupt(int p) { return p; }
inline void attachInterrupt(int pin, void (*fn)(), int) { g_isr[pin] = fn; }
inline void detachInterrupt(int pin) { g_isr[pin] = nullptr; }
inline void noInterrupts() {}
inline void interrupts() {}
struct portMUX_TYPE { int x; };
#define portMUX_INITIALIZER_UNLOCKED {0}
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))
#define portENTER_CRITICAL_ISR(m) ((void)(m))
#define portEXIT_CRITICAL_ISR(m) ((void)(m))
inline bool ledcAttach(int, int, int) { return true; }
inline int g_duty[64];
inline void ledcWrite(int pin, int d) { g_duty[pin] = d; }
inline long random(long n) { return rand() % n; }
inline long random(long a, long b) { return a + rand() % (b - a); }
inline void setCpuFrequencyMhz(int) {}
inline bool isDigit(int c) { return c >= '0' && c <= '9'; }
inline long map(long x, long a, long b, long c, long d) { return (x - a) * (d - c) / (b - a) + c; }

// ---- reset reason / chip ----
enum esp_reset_reason_t { ESP_RST_UNKNOWN, ESP_RST_POWERON, ESP_RST_EXT, ESP_RST_SW, ESP_RST_PANIC, ESP_RST_INT_WDT, ESP_RST_TASK_WDT, ESP_RST_WDT, ESP_RST_DEEPSLEEP, ESP_RST_BROWNOUT };
inline esp_reset_reason_t esp_reset_reason() { return ESP_RST_POWERON; }
inline void (*g_restartHook)() = nullptr;               // a test program makes a restart a real restart (re-launch, flash kept)
struct EspClass { int restarts = 0; uint32_t getFreeHeap() { return 90000; } uint32_t getMinFreeHeap() { return 50000; } uint32_t getMaxAllocHeap() { return 40000; } void restart() { restarts++; if (g_restartHook) g_restartHook(); } };
inline EspClass ESP;

// ---- String ----
class String {
 public:
  std::string s;
  String() {}
  String(const char* c) : s(c ? c : "") {}
  String(const std::string& x) : s(x) {}
  String(char c) : s(1, c) {}
  String(int v) : s(std::to_string(v)) {}
  String(unsigned int v) : s(std::to_string(v)) {}
  String(long v) : s(std::to_string(v)) {}
  String(unsigned long v) : s(std::to_string(v)) {}
  String(float v, int dec = 2) { char b[40]; snprintf(b, sizeof(b), "%.*f", dec, v); s = b; }
  String(double v, int dec = 2) { char b[40]; snprintf(b, sizeof(b), "%.*f", dec, v); s = b; }
  unsigned length() const { return (unsigned)s.size(); }
  const char* c_str() const { return s.c_str(); }
  char operator[](unsigned i) const { return i < s.size() ? s[i] : 0; }
  String operator+(const String& o) const { return String(s + o.s); }
  String operator+(const char* o) const { return String(s + (o ? o : "")); }
  friend String operator+(const char* a, const String& b) { return String(std::string(a ? a : "") + b.s); }
  String& operator+=(const String& o) { s += o.s; return *this; }
  String& operator+=(const char* o) { s += o; return *this; }
  String& operator+=(char c) { s += c; return *this; }
  bool operator==(const String& o) const { return s == o.s; }
  bool operator==(const char* o) const { return s == o; }
  bool operator!=(const String& o) const { return s != o.s; }
  bool operator!=(const char* o) const { return s != o; }
  void trim() { size_t a = s.find_first_not_of(" \t\r\n"); if (a == std::string::npos) { s.clear(); return; } size_t b = s.find_last_not_of(" \t\r\n"); s = s.substr(a, b - a + 1); }
  long toInt() const { return atol(s.c_str()); }
  float toFloat() const { return (float)atof(s.c_str()); }
  String toString() const { return *this; }
  bool startsWith(const String& p) const { return s.compare(0, p.s.size(), p.s) == 0; }
  String substring(unsigned a) const { return a >= s.size() ? String() : String(s.substr(a)); }
  String substring(unsigned a, unsigned b) const { if (a >= s.size() || b <= a) return String(); return String(s.substr(a, b - a)); }
  int indexOf(char c) const { auto p = s.find(c); return p == std::string::npos ? -1 : (int)p; }
  int indexOf(const char* t) const { auto p = s.find(t); return p == std::string::npos ? -1 : (int)p; }
};

// ---- Print / Serial ----
class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t) = 0;
  virtual size_t write(const uint8_t* b, size_t n) { size_t k = 0; while (n--) k += write(*b++); return k; }
  size_t write(const char* str) { return write((const uint8_t*)str, strlen(str)); }
  size_t print(const char* x) { return write(x); }
  size_t print(const String& x) { return write(x.c_str()); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(int v) { return print(String(v)); }
  size_t print(unsigned long v) { return print(String(v)); }
  size_t print(float v, int d = 2) { return print(String(v, d)); }
  size_t println() { return write((const uint8_t*)"\n", 1); }
  size_t println(const char* x) { size_t n = write(x); return n + println(); }
  size_t println(const String& x) { size_t n = write(x.c_str()); return n + println(); }
  size_t println(int v) { return println(String(v)); }
  size_t printf(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
    char buf[1024];
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n < 0) return 0;
    if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
    return write((const uint8_t*)buf, (size_t)n);
  }
};
struct HardwareSerial {
  void begin(unsigned long) {}
  int available() { return (int)g_serialIn.size(); }
  int read() { if (g_serialIn.empty()) return -1; char c = g_serialIn.front(); g_serialIn.pop_front(); return c; }
  void flush() {}
  size_t write(uint8_t c) { g_serialOut.push_back((char)c); if (g_serialEcho) putchar(c); return 1; }
  size_t write(const uint8_t* b, size_t n) { for (size_t i = 0; i < n; i++) write(b[i]); return n; }
};
inline HardwareSerial Serial;
// type the text on the "serial monitor"
inline void typeLine(const char* t) { while (*t) g_serialIn.push_back(*t++); g_serialIn.push_back('\n'); }
