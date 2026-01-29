#include <cstdint>
#include <cstddef>
#include <concepts>

namespace drivers::qspi {

enum class Lines : uint8_t { x1=1, x2=2, x4=4 };
enum class Dir   : uint8_t { none, rx, tx };

struct Command {
    uint8_t instruction = 0;
    Lines   instr_lines = Lines::x1;

    bool     has_address = false;
    uint32_t address     = 0;
    uint8_t  address_bits= 24;      // 24 for W25Q32
    Lines    addr_lines  = Lines::x1;

    uint8_t dummy_cycles = 0;

    Dir      dir         = Dir::none;
    Lines    data_lines  = Lines::x1;
    uint32_t data_len    = 0;

    bool has_alt_bytes = false;
    uint32_t alt_bytes = 0;
    uint8_t alt_bits = 8;
    Lines alt_lines = Lines::x4;
};

template <class T>
concept FlashQspiDev = requires(T& dev, const Command& cmd,
                                const uint8_t* tx, uint8_t* rx,
                                std::size_t len, uint32_t timeout_ms)
{
    { dev.exec(cmd, tx, rx, len, timeout_ms) } -> std::same_as<bool>;
};

} // namespace drivers::qspi