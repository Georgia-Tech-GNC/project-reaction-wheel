#include "ring_buffer.hpp"

RingBuffer::RingBuffer(size_t capacity) : head(0), tail(0), capacity(capacity) {
    buffer = new char[capacity];
}

RingBuffer::~RingBuffer() {
    delete[] buffer;
}

void RingBuffer::push(char item) {
    buffer[head] = item;
    head = (head + 1) % capacity;
}

bool RingBuffer::pop(char* item) {
    if (tail == head) {
        return false;  // Buffer is empty
    }
    *item = buffer[tail];
    tail = (tail + 1) % capacity;
    return true;
}