#pragma once
#define BLE_HS_EDONE 14
#include "Arduino.h"
class BLEUUID { public: uint16_t u; BLEUUID(uint16_t x = 0) : u(x) {} bool operator==(const BLEUUID& o) const { return u == o.u; } };
class BLEDescriptor { public: BLEUUID uuid; BLEDescriptor(uint16_t x = 0) : uuid(x) {} virtual ~BLEDescriptor() {} };
class BLE2902 : public BLEDescriptor { public: BLE2902() : BLEDescriptor(0x2902) {} };
namespace NIMBLE_PROPERTY { enum { READ = 1, WRITE = 2, NOTIFY = 4, INDICATE = 8, WRITE_NR = 16 }; }
struct BLEConnInfo {};
struct NimBLEAttValue { std::vector<uint8_t> v; const uint8_t* data() const { return v.data(); } uint16_t length() const { return v.size(); } };
class BLECharacteristic;
class BLECharacteristicCallbacks { public: virtual ~BLECharacteristicCallbacks() {} virtual void onWrite(BLECharacteristic*, BLEConnInfo&) {} virtual void onStatus(BLECharacteristic*, BLEConnInfo&, int) {} virtual void onSubscribe(BLECharacteristic*, BLEConnInfo&, uint16_t) {} };
class BLECharacteristic {
 public:
  static const uint32_t PROPERTY_READ = 1, PROPERTY_WRITE = 2, PROPERTY_NOTIFY = 4, PROPERTY_INDICATE = 8, PROPERTY_WRITE_NR = 16;
  BLEUUID uuid; uint32_t props = 0; std::vector<uint8_t> value; std::vector<std::vector<uint8_t>> sent; std::vector<BLEDescriptor*> descs; BLECharacteristicCallbacks* cb = nullptr;
  BLECharacteristic(BLEUUID u, uint32_t p) : uuid(u), props(p) {}
  void setValue(uint8_t* d, size_t n) { value.assign(d, d + n); }
  NimBLEAttValue getValue() { return {value}; }
  void notify() { sent.push_back(value); }
  bool indicateFails = false;
  bool indicate(const uint8_t* d, size_t n) { if (indicateFails) return false; sent.push_back(std::vector<uint8_t>(d, d + n)); BLEConnInfo i; if (cb) cb->onStatus(this, i, 14); return true; }
  void setCallbacks(BLECharacteristicCallbacks* c) { cb = c; }
  void addDescriptor(BLEDescriptor* d) { descs.push_back(d); }
  BLEDescriptor* getDescriptorByUUID(BLEUUID u) { for (auto* d : descs) if (d->uuid == u) return d; return nullptr; }
  void simulateWrite(std::vector<uint8_t> w) { value = w; if (cb) { BLEConnInfo i; cb->onWrite(this, i); }; }
};
class BLEService { public: std::vector<BLECharacteristic*> chars; bool started = false;
  BLECharacteristic* createCharacteristic(BLEUUID u, uint32_t p) { auto* c = new BLECharacteristic(u, p); chars.push_back(c); return c; }
  void start() { started = true; } };
class BLEServer;
class BLEServerCallbacks { public: virtual ~BLEServerCallbacks() {} virtual void onConnect(BLEServer*, BLEConnInfo&) {} virtual void onDisconnect(BLEServer*, BLEConnInfo&, int) {} void onConnect(BLEServer* s) { BLEConnInfo i; onConnect(s, i); } void onDisconnect(BLEServer* s) { BLEConnInfo i; onDisconnect(s, i, 0); } };
class BLEServer { public: BLEServerCallbacks* cb = nullptr; BLEService* svc = nullptr;
  void setCallbacks(BLEServerCallbacks* c) { cb = c; }
  bool start() { svc->start(); return true; }
  BLEService* createService(BLEUUID) { svc = new BLEService(); return svc; } };
class BLEAdvertising { public: void addServiceUUID(BLEUUID) {} void enableScanResponse(bool) {} bool setName(const char*) { return true; } };
class BLEDevice { public:
  static inline BLEServer* server = nullptr; static inline BLEAdvertising* adv = nullptr; static inline int advStarts = 0;
  static void init(const char*) {}
  static BLEServer* createServer() { server = new BLEServer(); return server; }
  static BLEAdvertising* getAdvertising() { if (!adv) adv = new BLEAdvertising(); return adv; }
  static bool startAdvertising() { advStarts++; return true; } };
