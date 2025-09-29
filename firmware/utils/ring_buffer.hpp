class RocketStateBuffer {

private:
    RocketState buffers[2];
    std::atomic<RocketState*> frontBuffer;
    RocketState* backBuffer;                 

public:
    RocketStateBuffer() {
        frontBuffer.store(&buffers[0]);
        backBuffer = &buffers[1];
    }
    
    void write(RocketState& newState) {
        *backBuffer = newState;
        buffer.swapBuffers();
    }

    const RocketState* read() const {
        return frontBuffer.load(std::memory_order_acquire);
    }

    // RocketState* getBackBuffer() {
    //     return backBuffer;
    // }

    void swapBuffers() {
        RocketState* oldFront = frontBuffer.load(std::memory_order_relaxed);
        RocketState* newFront = backBuffer;
        frontBuffer.store(newFront, std::memory_order_release);
        backBuffer = oldFront;
    }

};