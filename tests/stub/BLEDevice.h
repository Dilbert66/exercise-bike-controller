#pragma once
#include "Arduino.h"
class BLEUUID { public: uint16_t u; BLEUUID(uint16_t x = 0) : u(x) {} bool operator==(const BLEUUID& o) const { return u == o.u; } };
class BLEDescriptor { public: BLEUUID uuid; BLEDescriptor(uint16_t x = 0) : uuid(x) {} virtual ~BLEDescriptor() {} };
class BLE2902 : public BLEDescriptor { public: BLE2902() : BLEDescriptor(0x2902) {} };
class BLECharacteristic;
class BLECharacteristicCallbacks { public: virtual ~BLECharacteristicCallbacks() {} virtual void onWrite(BLECharacteristic*) {} };
class BLECharacteristic {
 public:
  static const uint32_t PROPERTY_READ = 1, PROPERTY_WRITE = 2, PROPERTY_NOTIFY = 4, PROPERTY_INDICATE = 8, PROPERTY_WRITE_NR = 16;
  BLEUUID uuid; uint32_t props = 0; std::vector<uint8_t> value; std::vector<std::vector<uint8_t>> sent; std::vector<BLEDescriptor*> descs; BLECharacteristicCallbacks* cb = nullptr;
  BLECharacteristic(BLEUUID u, uint32_t p) : uuid(u), props(p) {}
  void setValue(uint8_t* d, size_t n) { value.assign(d, d + n); }
  uint8_t* getData() { return value.data(); }
  size_t getLength() { return value.size(); }
  void notify() { sent.push_back(value); }
  void indicate() { sent.push_back(value); }
  void setCallbacks(BLECharacteristicCallbacks* c) { cb = c; }
  void addDescriptor(BLEDescriptor* d) { descs.push_back(d); }
  BLEDescriptor* getDescriptorByUUID(BLEUUID u) { for (auto* d : descs) if (d->uuid == u) return d; return nullptr; }
  void simulateWrite(std::vector<uint8_t> w) { value = w; if (cb) cb->onWrite(this); }
};
class BLEService { public: std::vector<BLECharacteristic*> chars; bool started = false;
  BLECharacteristic* createCharacteristic(BLEUUID u, uint32_t p) { auto* c = new BLECharacteristic(u, p); chars.push_back(c); return c; }
  void start() { started = true; } };
class BLEServer;
class BLEServerCallbacks { public: virtual ~BLEServerCallbacks() {} virtual void onConnect(BLEServer*) {} virtual void onDisconnect(BLEServer*) {} };
class BLEServer { public: BLEServerCallbacks* cb = nullptr; BLEService* svc = nullptr;
  void setCallbacks(BLEServerCallbacks* c) { cb = c; }
  BLEService* createService(BLEUUID, uint32_t = 15) { svc = new BLEService(); return svc; } };
class BLEAdvertising { public: void addServiceUUID(BLEUUID) {} void setScanResponse(bool) {} };
class BLEDevice { public:
  static inline BLEServer* server = nullptr; static inline BLEAdvertising* adv = nullptr; static inline int advStarts = 0;
  static void init(const char*) {}
  static BLEServer* createServer() { server = new BLEServer(); return server; }
  static BLEAdvertising* getAdvertising() { if (!adv) adv = new BLEAdvertising(); return adv; }
  static void startAdvertising() { advStarts++; } };
