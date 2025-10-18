#include <cstddef>

class RingBuffer {
  private:
    char* buffer;
    volatile size_t head;
    volatile size_t tail;
    size_t capacity;

  public:
    RingBuffer(size_t capacity);
    ~RingBuffer();

    void push(char item);
    bool pop(char* item);
    size_t size() const;
};