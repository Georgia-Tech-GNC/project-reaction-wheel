#include "tasks.hpp"
#include "utils/time.hpp"
#include <cstdio>
#include <cstdint>
#include <array>

// update these as needed
constexpr TickType_t period = frequencyToTickPeriod(10);
constexpr TickType_t freshnessWindow = pdMS_TO_TICKS(100);

struct Supervised {
  uint32_t   bit;        // notification bit the task sets
  const char* name;      // for debugging/logging
  TickType_t window;     // freshness window in ticks
  TickType_t lastSeen;   // (0 => never seen)
};

// add more supervised tasks here when needed
static std::array<Supervised, 2> supervised = {{
  { SPR_NOTIFY_CONTROL_BIT, "control", freshnessWindow, 0 },
  { SPR_NOTIFY_IMU_BIT,     "imu",     freshnessWindow, 0 },
}};

static void supervisorTask(void* /*pvParameters*/) {
  TickType_t lastWakeTime = xTaskGetTickCount();

  // Compute once at startup (runtime-once mask)
  uint32_t supervisorNotifyMask = 0;
  for (const auto& s : supervised) {
    supervisorNotifyMask |= s.bit;
  }

  while (true) {
    const TickType_t now = xTaskGetTickCount();

    /*
    EXPLANATION OF xTaskNotifyWait:
    - "notify_value" is a u32 internal to the supervisor task
    - first arg: bits to clear from notify_value on entry to this call
      - we don't want to clear any bits from notify_value yet, hence 0u
    - second arg: bits to clear from notify_value on exit from this call
      - we want to clear the mask bits from notify_value now; if the other
        tasks are working properly, they will repopulate these bits when
        calling "xTaskNotify"
    - third arg: between entry and exit, populate this variable with the
      current value of notify_value
      - this allows us to work with "notify_value" in the body of supervisorTask
        even after clearing "notify_value"
    - fourth arg: block time (time this call waits for a pending notification)
      - we don't want this call to block the task, hence 0s
    */
    uint32_t notifiedBits = 0;
    (void)xTaskNotifyWait(
      0u,                    
      supervisorNotifyMask,  
      &notifiedBits,
      0                      
    );

    // Update last-seen timestamps for any tasks that pinged.
    for (auto& s : supervised) {
      if (notifiedBits & s.bit) {
        s.lastSeen = now; // timestamp when supervisor observed the ping
      }
    }

    // Compute freshness for all supervised tasks.
    bool allFresh = true;
    for (const auto& s : supervised) {
      const bool fresh =
        (s.lastSeen != 0) &&
        ((now - s.lastSeen) <= s.window);
      allFresh &= fresh;
    }

    if (allFresh) {
      std::printf("Supervisor alive\n");
    }

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 1;

TaskHandle_t createSupervisorTask() {
  TaskHandle_t handle = nullptr;

  xTaskCreate(
    supervisorTask,
    "supervisor",
    stackSize,
    nullptr,
    priority,
    &handle
  );

  return handle;
}