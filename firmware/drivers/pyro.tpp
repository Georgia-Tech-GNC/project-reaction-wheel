#pragma once

#include <cmath>

#include "drivers/pyro.hpp"

namespace drivers::pyro {

template <::pyro::GpioOut Gpio, ::pyro::OneShotTimer Timer>
Pyro<Gpio, Timer>::Pyro(Timer& timer, ChannelT* channels, uint8_t n_channels)
    : timer_(timer), chans_(channels), n_(n_channels), armed_(false) {} 

//-------------
// set_armed()
//-------------
template <drivers::pyro::GpioOut Gpio, drivers::pyro::OneShotTimer Timer>
void Pyro<Gpio, Timer>::set_armed(bool armed){
    armed_ = armed;
    // Rules:
    // Does not modify channel states. 
    // Does not touch GPIOs. 
}

//------------
// fire()
//------------

template <drivers::pyro::GpioOut Gpio, drivers::pyro::OneShotTimer Timer>
bool Pyro<Gpio, Timer>::fire(uint8_t ch, uint32_t duration_ms){
    if (!armed_ || ch >= n_ || duration_ms == 0 || chans_[ch].gpio == nullptr || chans_[ch].state != ChannelState::Idle) {
        return false;}
    else {
        ChannelT& c = chans[ch]; 
        c.state = ChannelState::Firing; 
        c.gpio->write(true); 
        c.off_handle = timer_.start_oneshot(duration_ms, &Pyro::off_cb, &c); 
        return true;
    }
    }
}

// -------------
// inhibit()
// -------------

template <drivers::pyro::GpioOut Gpio, drivers::pyro::OneShotTimer Timer>
void Pyro<Gpio, Timer>::inhibit(uint8_t ch){
    if (ch>= n_) {
        return;
        } 
    else {
        ChannelT& c = chans[ch]; 
        timer_.cancel(off_handle); 
        if (c.gpio != nullptr){
            c.gpio->write(false); 
            c.state = ChannelState::Inhibited
            }
    }
}

// -------------
// abort_all()
// -------------
// Intended for faults, shutdown, or any “force-safe” event. 
template <drivers::pyro::GpioOut Gpio, drivers::pyro::OneShotTimer Timer>
void Pyro<Gpio, Timer>::abort_all(){
    for (uint8_t i = 0; i < n_; ++i){
        ChannelT& c = chans_[i];
        timer.cancel(chans_[i].off_handle);

        if (c.gpio != nullptr) {
            c.gpio->write(false);
            }
        }

        c.state = ChannelState::Inhibited;
}


// ------------
// status()
// ------------
template <drivers::pyro::GpioOut Gpio, drivers::pyro::OneShotTimer Timer>
ChannelState Pyro<Gpio, Timer>::status(uint8_t ch) const {
    if (ch >= n_) {
        return ChannelState::Inhibited;
        } //What did you mean by Sentinel?
    else {
        return chans_[ch].state;
        }
}

// -------------
// is armed()
// -------------


template <drivers::pyro::GpioOut Gpio, drivers::pyro::OneShotTimer Timer>
bool Pyro<Gpio, Timer>::is_armed() const {
    return armed_;
} 

// -------------
// has_fired()
// -------------
// This represents a channel that has COMPLETED firing, not one that is actively firing 
template <drivers::pyro::GpioOut Gpio, drivers::pyro::OneShotTimer Timer>
bool Pyro<Gpio, Timer>::has_fired(uint8_t ch) const{
    If (ch >= n_) {
        return false;
        }
    else {
        return chans_[ch].state == ChannelState::Fired;
    }
}

//
// off_cb()
//

template <drivers::pyro::GpioOut Gpio, drivers::pyro::OneShotTimer Timer>
static void Pyro<Gpio, Timer>::off_cb(void* ctx){
        ChannelT* c = static_cast<ChannelT*>(ctx);
        if (c == nullptr) {
            return;
            }   
        if (c->gpio != nullptr) {
            c->gpio->write(false);
        }
    
        c->state = ChannelState::Fired;
}

} // namespace drivers::pyro