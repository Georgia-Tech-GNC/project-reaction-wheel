#include "RocketStateBuffer.hpp"

RocketStateBuffer::RocketStateBuffer() {
    frontBuffer.store(&buffers[0], std::memory_order_relaxed);
    backBuffer = &buffers[1];
}
    
void RocketStateBuffer::write(const RocketState& newState) {
    *backBuffer = newState;
}

const RocketState* RocketStateBuffer::read() const {
    return frontBuffer.load(std::memory_order_acquire);
}

void RocketStateBuffer::swapBuffers() {
    RocketState* oldFront = frontBuffer.exchange(backBuffer, std::memory_order_acq_rel);
    backBuffer = oldFront;
}
