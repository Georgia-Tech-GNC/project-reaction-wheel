# pragma once 

#include <cstdint>

#include <pyro_concepts.hpp>


namespace drivers::pyro {
// --------------
// Relevant ENUM
// --------------

enum class ChannelState : uint8_t { Idle, Firing, Fired, Inhibited }; 

template <GpioOut Gpio, OneShotTimer Timer> 
struct Channel {
    Gpio* gpio = nullptr;
    ChannelState state = ChannelState::Idle;
    typename Timer::Handle off_handle{};
 }; 
 
 
using ChannelT = Channel<Gpio, Timer>;

// ------------
// Pyro Driver
// ------------

template <GpioOut Gpio, OneShotTimer Timer>
class Pyro {
public:
    //constructor
    Pyro(Timer& timer, Channel* channels, uint8_t n_channels); 
    //methods
    void set_armed(bool armed); 
    bool fire(uint8_t ch, uint32_t duration_ms); 
    void inhibit(uint8_t ch); 
    void abort_all(); 

    ChannelState status(uint8_t ch) const; 

    bool is_armed() const; 
    bool has_fired(uint8_t ch) const;   
private:
    static void off_cb(void* ctx);

    Timer& timer_;
    ChannelT* chans_;
    uint8_t n_;
    bool armed_ = false;
};


} // namespace drivers

#include "pyro.tpp"