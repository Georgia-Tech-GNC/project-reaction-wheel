#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <atomic>
#include "rocket_state.hpp"

class RocketStateBuffer {

private:
    RocketState buffers[2];
    std::atomic<RocketState*> frontBuffer;
    RocketState* backBuffer;                 

public:
    RocketStateBuffer() {
        frontBuffer = &buffers[0];
        backBuffer = &buffers[1];
    }
    
    void write(RocketState& newState) {
        *backBuffer = newState;
    }

    const RocketState* read() const {
        return frontBuffer.load(std::memory_order_acquire);
    }

    // RocketState* getBackBuffer() {
    //     return backBuffer;
    // }

    void swapBuffers() {
        RocketState* oldFront = frontBuffer.exchange(backBuffer, std::memory_order_acq_rel);
        backBuffer = oldFront;
    }

};

#endif