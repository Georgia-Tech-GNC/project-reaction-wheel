#pragma once
#include "vesc_types.hpp"
#include "vesc_transport_concepts.hpp"

template <class Transport, class Spec>
class Vesc {
  public:
    explicit Vesc(Transport& transport, Spec& spec, Config cfg = {});

    bool serviceRx();
    
    bool requestFirmware();
    bool requestValues();

    void setCurrentCommand(float amps, uint32_t now_ms);
    bool sendCurrent(uint32_t now_ms);

    void arm();
    void disarm();
    bool isArmed() const;

    bool readFirmware(FirmwareInfo& out);
    bool readValues(Values& out);

  private:
    Transport& transport;
    Spec& spec;
    Config cfg;

    bool armed = false;

    FirmwareInfo fwInfo;
    bool fwUpdated;
    Values vals;
    bool valsUpdated;

    float cmdCurrentAmps;
    uint32_t lastCmdMs;
    float lastSentAmps;
};