// Bluetooth checks with NimBLE: gaps in the messages of the app and replies that fail are written in the log.
static void app(std::vector<uint8_t> w) { chControl->simulateWrite(w); run(0.1); }
static void ride(double g, int s) { int v = (int)lround(g * 100); for (int i = 0; i < s; i++) { app({0x11, 0, 0, (uint8_t)(v & 255), (uint8_t)((v >> 8) & 255), 0, 0}); run(0.9); } }
static void scenarioRun() {
  if (g_scenario != "blecheck") return;
  flashSet("noWifi", "1"); flashSet("ctrl", "2"); calibratedFlash(); boot(); run(5);
  BLEDevice::server->cb->onConnect(BLEDevice::server); BLEConnInfo i; chControl->cb->onSubscribe(chControl, i, 2); chBikeData->cb->onSubscribe(chBikeData, i, 1); run(0.2);
  check(logHas("replies yes, bike data yes"), "subscriptions shown"); app({0x00}); ride(2, 6);
  check(chControl->sent.back() == std::vector<uint8_t>({0x80, 0x11, 0x01}), "reply is right"); check(!logHas("no message from the app"), "no false alarm");
  check(bleWrites == 7 && bleReplyOk == 7 && bleReplyBad == 0, "7 messages, 7 confirmed");
  run(20); check(logHas("no message from the app for 5 s (so far 7 received, 7 replies confirmed, 0 failed)"), "a gap is reported"); ride(2, 1); check(logHas("messages are back after 2"), "and its length");
  chControl->cb->onStatus(chControl, i, 13); run(0.2); check(logHas("not confirmed by the app (code 13)"), "a lost reply is reported");
  chControl->indicateFails = true; ride(2, 1); check(logHas("could NOT be sent"), "a reply that cannot be sent is reported");
}
