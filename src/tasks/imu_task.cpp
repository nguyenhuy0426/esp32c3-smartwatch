// IMU task (accelerometer + gyroscope, 40 Hz): wrist-motion measures for the
// PPG quality gate (see motion.h), fall detection, and batched |a| over BLE.
// A lost IMU is re-initialised every second; meanwhile motion reads as still.
#include <Arduino.h>

#include <cmath>

#include "app_state.h"
#include "comm/ble_service.h"
#include "config.h"
#include "debug/diag.h"
#include "debug/log.h"
#include "drivers/i2c_bus.h"
#include "drivers/mpu6050.h"
#include "motion.h"
#include "sensor_health.h"
#include "tasks/tasks.h"

namespace tasks {

namespace {

constexpr uint32_t kBusLockMs = 5;
constexpr uint32_t kRestartBusLockMs = 100;  // begin() waits 50 ms for the clock

ppg::MotionDetectorConfig detectorConfig() {
    ppg::MotionDetectorConfig c;
    c.rateHz = 1000.0f / cfg::kImuPeriodMs;
    return c;
}

core::SensorHealthConfig healthConfig() {
    core::SensorHealthConfig c;
    c.maxErrors = 10;  // 250 ms
    c.retryMs = 1000;
    return c;
}

void setImuOk(bool ok) {
    app::update([&](AppState& s) {
        s.imu.ok = ok;
        if (!ok) s.imu.motion = ppg::MotionMeasures();
    });
}

void restartImu(Mpu6050* imu, core::SensorHealth& health, ppg::MotionDetector& detector, uint32_t nowMs) {
    bool ok = false;
    {
        i2c::Guard bus(kRestartBusLockMs);
        if (!bus.ok()) return;
        i2c::recover();
        ok = imu->begin();
    }
    health.onInit(ok, nowMs);
    if (!ok) return;
    detector.reset();
    setImuOk(true);
    if (health.losses() > 0) diag::sensorRecovered(diag::Dev::Imu);
    else Log.println("[MPU6050] OK (late start)");
}

struct BleBatch {
    float values[cfg::kImuBleBatch];
    int len = 0;
};

void useReading(const ppg::ImuReading& r, uint32_t nowMs, ppg::MotionDetector& detector, BleBatch& batch) {
    const float mag = std::sqrt(r.ax * r.ax + r.ay * r.ay + r.az * r.az);
    const ppg::MotionMeasures& motion = detector.update(r);

    bool fell = false;
    app::update([&](AppState& s) {
        s.imu.ok = true;
        s.imu.ax = r.ax;
        s.imu.ay = r.ay;
        s.imu.az = r.az;
        s.imu.mag = mag;
        s.imu.motion = motion;
        fell = s.fall.update(mag, nowMs);
    });
    if (fell) Log.printf("[FALL] Detected, |a|=%.2f g\n", mag);

    batch.values[batch.len++] = mag;
    if (batch.len == cfg::kImuBleBatch) {
        ble::sendMotion(batch.values, batch.len);
        batch.len = 0;
    }
}

}  // namespace

void imuTask(void* arg) {
    const auto* boot = static_cast<const ImuTaskArgs*>(arg);
    Mpu6050* imu = boot->sensor;
    core::SensorHealth health(healthConfig());
    health.onInit(boot->ok, millis());
    ppg::MotionDetector detector(detectorConfig());
    BleBatch batch;
    TickType_t lastWake = xTaskGetTickCount();
    diag::watch(diag::Task::Imu);

    for (;;) {
        diag::alive(diag::Task::Imu);
        const uint32_t now = millis();
        if (!health.ok() && health.retryDue(now)) restartImu(imu, health, detector, now);
        if (!health.ok()) {
            vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(cfg::kImuPeriodMs));
            continue;
        }

        ppg::ImuReading r;
        bool ok = false, locked = false;
        {
            i2c::Guard bus(kBusLockMs);
            locked = bus.ok();
            if (locked) ok = imu->read(r);
        }
        if (locked && !ok) diag::i2cError(diag::Dev::Imu, imu->lastError());
        if (locked && health.onRead(ok, 1, now) == core::SensorHealth::Event::Lost) {
            diag::sensorLost(diag::Dev::Imu, i2c::errorName(imu->lastError()));
            setImuOk(false);
        }
        if (ok) useReading(r, now, detector, batch);
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(cfg::kImuPeriodMs));
    }
}

}  // namespace tasks
