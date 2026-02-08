#pragma once
#include "vesc.hpp"
#include "time.hpp"
#include <algo

constexpr uint8_t OUT_CAP = 8;
constexpr uint8_t OUT_LEN = 8;

template <class Transport, class Spec>
Vesc::Vesc(Transport& transport, Config cfg = {}) {
  this->transport = transport;
  this->cfg = cfg;
}

template <class Transport, class Spec>
bool Vesc::serviceRx() {
  uint8_t* buffer;

  bool updated = false;
  while (true) {
    if (!transport.receivePayload(buffer, OUT_CAP, OUT_LEN))
      break;

    Values vals;
    Spec::parsePayload(buffer, &vals);

    uint64_t now = getMs();

    lastCommandMs = now;

    switch (vals.command)
    {
    case 0:
      setCurrentCommand(vals.amps, now);
      break;
    case 1:
      sendCurrent(now);
      break;
    
    default:
      break;
    }
  }

  return updated;
}

template <class Transport, class Spec>
bool Vesc::requestFirmware() {
  uint8_t* payload;
  Spec::buildFwVersion(payload, OUT_CAP);
  
  fwUpdated = transport.sendPayload(payload);

  return fwUpdated;
}

template <class Transport, class Spec>
bool Vesc::requestValues() {
  uint8_t* payload;
  Spec::buildGetValues(payload, OUT_CAP);
  
  valsUpdated = transport.sendPayload(payload);

  return valsUpdated;
}

template <class Transport, class Spec>
void Vesc::arm() {
  armed = true;
}

template <class Transport, class Spec>
void Vesc::disarm() {
  armed = false;
}

template <class Transport, class Spec>
bool Vesc::isArmed() const {
  return armed;
}

template <class Transport, class Spec>
void Vesc::setCurrentCommand(float amps, uint32_t now_ms){
    cmdCurrentAmps = amps;
    lastCmdMs = now_ms;
}

template <class Transport, class Spec>
bool Vesc::sendCurrent(uint32_t now_ms) {
  float timeDiff = now_ms - lastCmdMs;

  float maxChange = cfg.maxCurrentAmpsPer_Sec * timeDiff / 1000;
  float current = MAX(MIN(cmdCurrentAmps, lastSentAmps + maxChange, lastSentAmps - maxChange));

  current = MAX(current, -cfg.maxCurrentAmps);
  current = MIN(current, cfg.maxCurrentAmps);

  if (!isArmed() && cfg.sendZeroWhenDisarmed)
    current = 0;


  if (timeDiff > cfg.commandTimeoutMs)
    current = 0;

  uint8_t* payload;
  Spec::buildSetCurrent(current, payload, OUT_CAP);
  bool success = transport.send_payload(payload);

  if (success)
    lastSentAmps = current;
  return success;
}

template <class Transport, class Spec>
bool Vesc::readFirmware(FirmwareInfo& out) {
  out = fwInfo;

  bool updated = fwUpdated;
  fwUpdated = false;
  return updated;
}

template <class Transport, class Spec>
bool Vesc::readValues(Values& out) {
  out = vals;
  
  bool updated = valsUpdated;
  valsUpdated = false;
  return updated;
}