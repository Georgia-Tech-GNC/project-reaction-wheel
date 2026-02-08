#pragma once

#include <concepts>
#include <cstdint>

namespace drivers::pyro {

// GPIO output concept for pyro firing lines.
// Requirement: a single method to drive the line active/inactive.
template <typename Gpio>
concept GpioOut =
  requires(Gpio g, bool level) {
    { g.write(level) } -> std::same_as<void>;
  };

// One-shot timer concept for enforcing a fixed pulse width without polling.
//
// Semantics expected by the pyro driver:
// - start_oneshot(delay_ms, cb, ctx) schedules cb(ctx) to run once after delay_ms.
// - cancel(handle) cancels a pending callback (no-op if invalid/expired is acceptable).
// - Handle is an opaque, copyable token.
template <typename Timer>
concept OneShotTimer =
  requires(Timer t, uint32_t delay_ms, void (*cb)(void*), void* ctx) {
    typename Timer::Handle;

    // Schedule a one-shot callback
    { t.start_oneshot(delay_ms, cb, ctx) } -> std::same_as<typename Timer::Handle>;

    // Cancel a scheduled callback
    { t.cancel(typename Timer::Handle{}) } -> std::same_as<void>;
  };

} // namespace drivers::pyro
