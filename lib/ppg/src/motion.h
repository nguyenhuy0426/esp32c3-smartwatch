// Wrist motion from a 6-axis IMU (accelerometer + gyroscope), and the motion
// levels the PPG pipeline gates on.
//
// |a| alone (the previous measure) misses most wrist movement: turning the
// wrist re-orients gravity without changing |a|, and finger/tendon movement
// barely changes it, yet both disturb the PPG. Instead:
//   accel: gravity is tracked per axis by a slow EMA; the norm of the
//          residual ("dynamic acceleration") sees translation AND turning.
//   gyro:  angular rate minus a per-axis offset estimate. The MPU6050
//          zero-rate offset is up to +-20 deg/s and drifts with temperature;
//          the estimate follows it quickly while the rate is small and only
//          very slowly during real rotation, so a turn does not leak into it.
// Both are peak-held with an exponential decay, so a short jolt is still
// seen by a consumer that samples at another rate (the 50 Hz PPG task).
// accelRef is the signed dynamic acceleration on the axis with the most
// motion energy: a periodic-motion (cadence) reference.
#pragma once

#include <cstdint>

namespace ppg {

enum class MotionLevel : uint8_t {
    Still = 0,   // usable for every measurement
    Light = 1,   // small movement: stricter heart-rate gate, no SpO2
    Active = 2,  // samples are mostly artefact: dropped
};

// Either measure reaching a threshold raises the level.
struct MotionThresholds {
    float lightG = 0.03f;
    float lightDps = 6.0f;
    float activeG = 0.15f;
    float activeDps = 40.0f;
};

MotionLevel classifyMotion(float accelG, float gyroDps, const MotionThresholds& t);
const char* motionName(MotionLevel level);  // "still" / "light" / "moving"

struct ImuReading {
    float ax = 0.0f, ay = 0.0f, az = 0.0f;  // g
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;  // deg/s
};

struct MotionMeasures {
    float accelG = 0.0f;    // dynamic acceleration, peak-held (g)
    float gyroDps = 0.0f;   // angular rate, offset removed, peak-held (deg/s)
    float accelRef = 0.0f;  // signed dynamic acceleration, dominant axis (g)
};

struct MotionDetectorConfig {
    float rateHz = 40.0f;
    float gravityTauSec = 0.5f;   // shorter = shorter tail after a turn
    float offsetTauSec = 2.0f;    // gyro offset tracking while calm
    float offsetSlowTauSec = 30.0f;  // ... and while rotating
    float offsetGateDps = 10.0f;  // "calm" for the offset estimate
    float holdTauSec = 0.5f;      // peak-hold decay
    float axisTauSec = 2.0f;      // energy averaging for the dominant axis
};

class MotionDetector {
public:
    explicit MotionDetector(const MotionDetectorConfig& cfg = MotionDetectorConfig());

    const MotionMeasures& update(const ImuReading& r);
    void reset();
    const MotionMeasures& measures() const { return out_; }

private:
    MotionDetectorConfig cfg_;
    float gravityAlpha_, offsetAlpha_, offsetSlowAlpha_, holdDecay_, axisAlpha_;
    bool seeded_ = false;
    float gravity_[3] = {};
    float offset_[3] = {};
    float energy_[3] = {};
    MotionMeasures out_;
};

}  // namespace ppg
