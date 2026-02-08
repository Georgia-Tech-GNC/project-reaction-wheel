# pragma once 

#include <cstdint>

#include <pyro_concepts.hpp>


namespace drivers {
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
template <drivers::pyro::GpioOut Gpio, drivers::pyro::OneShotTimer Timer> 
class Pyro {
    using ChannelT = Channel<Gpio, Timer>;
public:
    //constructor
    Pyro(Timer& timer, Channel* channels, uint8_t n_channels); 
    //methods
    void set_armed(bool armed); 
   