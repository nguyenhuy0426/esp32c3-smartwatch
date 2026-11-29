// FreeRTOS tasks:
//   ppg (prio 3, 50 Hz)  MAX30102 FIFO -> pipeline -> AGC -> shared state, BLE health
//   imu (prio 2, 40 Hz)  MPU6050 -> motion level, fall detection, BLE magnitudes
//   ui  (prio 1,  5 Hz)  buttons, serial console, OLED
// All three run on the task watchdog (see debug/diag.h). A sensor that failed
// at boot or is lost later is re-initialised by its task.
#pragma once

class Max30102;
class Mpu6050;

namespace tasks {

struct PpgTaskArgs {
    Max30102* sensor;
    bool ok;  // initialised at boot
};

struct ImuTaskArgs {
    Mpu6050* sensor;
    bool ok;
};

void startAll(const PpgTaskArgs& ppg, const ImuTaskArgs& imu);

void ppgTask(void* args);  // PpgTaskArgs*
void imuTask(void* args);  // ImuTaskArgs*
void uiTask(void* unused);

}  // namespace tasks
