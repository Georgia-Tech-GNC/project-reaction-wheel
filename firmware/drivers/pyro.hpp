# pragma once 

#include <cstdint>

#include <pyro_concepts.hpp>


namespace drivers::pyro {
// --------------
// Relevant ENUM
// --------------

enum class ChannelState : uint8_t { Idle, Firing, Fired, Inhibited }; 

struct Channel {
    Gpio* gpio = nullptr;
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
    bo