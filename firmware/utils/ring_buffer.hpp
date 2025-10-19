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
    RocketStateBuffer();
    
    void write(RocketState& newState);

    const RocketState* read() const;

    void swapBuffers();
};

#endif