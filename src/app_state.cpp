#include "app_state.h"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace app {

namespace {
SemaphoreHandle_t g_mutex = nullptr;
AppState g_state;
}  // namespace

void initState() {
    if (!g_mutex) g_mutex = xSemaphoreCreateMutex();
    configASSERT(g_mutex);
}

void lockState() { xSemaphoreTake(g_mutex, portMAX_DELAY); }
void unlockState() { xSemaphoreGive(g_mutex); }
AppState& stateRef() { return g_state; }

AppState snapshot() {
    lockState();
    AppState copy = g_state;
    unlockState();
    return copy;
}

ppg::MotionMeasures motionMeasures() {
    lockState();
    const ppg::MotionMeasures m = g_state.imu.motion;
    unlockState();
    return m;
}

}  // namespace app
