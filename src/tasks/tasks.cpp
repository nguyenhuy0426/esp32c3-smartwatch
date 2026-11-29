#include "tasks/tasks.h"

#include <Arduino.h>

#include "config.h"
#include "debug/log.h"

namespace tasks {

namespace {

// The tasks keep pointers to these for their whole life.
PpgTaskArgs g_ppgArgs{};
ImuTaskArgs g_imuArgs{};

void spawn(TaskFunction_t fn, const char* name, uint32_t stack, void* arg, unsigned prio) {
    if (xTaskCreate(fn, name, stack, arg, prio, nullptr) != pdPASS) {
        Log.printf("[BOOT] Failed to start task '%s'\n", name);
    }
}

}  // namespace

void startAll(const PpgTaskArgs& ppg, const ImuTaskArgs& imu) {
    g_ppgArgs = ppg;
    g_imuArgs = imu;
    spawn(ppgTask, "ppg", cfg::kPpgTaskStack, &g_ppgArgs, cfg::kPpgTaskPrio);
    spawn(imuTask, "imu", cfg::kImuTaskStack, &g_imuArgs, cfg::kImuTaskPrio);
    spawn(uiTask, "ui", cfg::kUiTaskStack, nullptr, cfg::kUiTaskPrio);
}

}  // namespace tasks
