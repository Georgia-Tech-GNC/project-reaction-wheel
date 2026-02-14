# pragma once 

#include <cstdint>

#include <pyro_concepts.hpp>


namespace drivers::pyro {
// --------------
// Relevant ENUM
// --------------

enum class ChannelState : uint8_t { Idle, Firing, Fired, Inhibited }; 

struct Channel {
    gpio* gpio = nullptr;
    ChannelState state = ChannelState::Idle;
    typename Timer::Handle off_handle{};
 }; 
// ------------
// Pyro Driver
// ------------
template <pyro::GpioOut Gpio, drivers::pyro::OneShotTimer Timer> 
class Pyro {
public:
    using ChannelT = Channel<Gpio, Timer>;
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
    Channel* chans_;
    uint8_t n_;
    bool armed_ = false;
}


} // namespace drivers

#include "pyro.tpp"