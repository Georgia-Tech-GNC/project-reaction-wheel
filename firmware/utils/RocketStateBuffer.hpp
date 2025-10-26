#ifndef RocketStateBuffer_HPP
#define RocketStateBuffer_HPP

#include <atomic>
#include "RocketState.hpp"

class RocketStateBuffer {

private:
    RocketState buffers[2];
    std::atomic<RocketState*> frontBuffer;
    RocketState* backBuffer;                 

public:
    RocketStateBuffer();
    
    RocketStateBuffer(const RocketStateBuffer&) = delete;            // copy constructor

    RocketStateBuffer& operator=(const RocketStateBuffer&) = delete; // copy assignment

    RocketStateBuffer(RocketStateBuffer&&) = delete;                 // move constructor

    RocketStateBuffer& operator=(RocketStateBuffer&&) = delete;      // move assignment 

    void write(const RocketState& newState);

    const RocketState* read() const;

    void swapBuffers();
};

#endif