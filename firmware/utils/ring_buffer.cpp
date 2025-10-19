#include "ring_buffer.hpp"

RocketStateBuffer::RocketStateBuffer() {
    frontBuffer = &buffers[0];
    backBuffer = &buffers[1];
}
    
void RocketStateBuffer::write(RocketState& newState) {
    *backBuffer = newState;
}

const RocketState* RocketStateBuffer::read() const {
    return frontBuffer.load(std::memory_order_acquire);
}

void RocketStateBuffer::swapBuffers() {
    RocketState* oldFront = frontBuffer.exchange(backBuffer, std::memory_order_acq_rel);
    backBuffer = oldFront;
}
