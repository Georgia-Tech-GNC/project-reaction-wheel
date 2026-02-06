#pragma once
#include "vesc.hpp"
#include "time.hpp"

constexpr uint8_t OUT_CAP = 8;
constexpr uint8_t OUT_LEN = 8;

template <class Transport, class Spec>
bool Vesc::serviceRx() {
  uint8_t* buffer;
  while (true) {
    if (!transport.receivePayload(buffer, OUT_CAP, OUT_LEN))
      break;

    Values vals;
    spec.parsePayload(buffer, &vals);

    uint64_t now = getMs();

    lastCommandMs = now;

    switch (buffer[0])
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
}
template <class Transport, class Spec>
void Vesc::setCurrentCommand(float amps, uint32_t now_ms){
    cmdCurrentAmps = amps;
    lastCmdMs = now_ms;
}
