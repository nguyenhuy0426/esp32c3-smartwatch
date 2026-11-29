#include "debug/diag.h"

#include <Arduino.h>
#include <esp_app_desc.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include <atomic>
#include <cstring>

#include "config.h"
#include "crash_streak.h"
#include "debug/log.h"
#include "drivers/i2c_bus.h"

namespace diag {

namespace {

constexpr uint32_t kMagic = 0x44494133;  // "DIA3": bump when Record changes
constexpr uint32_t kTaskWdtMs = 5000;
constexpr uint32_t kSoftStallMs = 30000;
constexpr uint32_t kRestartLogMs = 100;  // let the reason reach the console
constexpr uint32_t kLogIntervalMs = 1000;
constexpr size_t kTasks = static_cast<size_t>(Task::Count);
constexpr size_t kCoreTasks = static_cast<size_t>(Task::Ota);  // always running, on the task watchdog
                                                               // (from Ota on: the soft watchdog)
constexpr size_t kDevs = static_cast<size_t>(Dev::Count);
constexpr uint8_t kNoHang = 0xFF;

const char* const kStageNames[] = {"boot", "i2c", "display", "ble", "sensors", "tasks", "running"};
const char* const kTaskNames[] = {"ppg", "imu", "ui", "ota", "ble"};
const char* const kDevNames[] = {"MAX30102", "MPU6050", "OLED"};

struct Record {
    uint32_t magic;
    uint32_t boots;
    uint32_t uptimeMs;  // last heartbeat of any task, or the last stage change
    uint32_t build;     // firmware that wrote the record (see buildId())
    uint8_t stage;
    uint8_t bootBus;    // i2c::BusState
    uint8_t stalled;    // 1 + the Task the soft watchdog restarted for; 0: none
    uint8_t hangSetup;  // console "hangtest setup": hang in setup() at the next boot
    uint8_t crashStreak;  // core::crashStreakAtBoot; 0 once the firmware ran kStableRunMs
    uint32_t aliveMs[kTasks];
    uint32_t i2cErrors[kDevs];
    uint8_t lastError[kDevs];
    uint32_t losses[kDevs];
    uint32_t recoveries[kDevs];
};

static_assert(sizeof(Record) == 84, "Record layout changed: bump kMagic");

RTC_NOINIT_ATTR Record g_rec;  // survives every reset except power-on
Record g_prev;
bool g_prevValid = false;
esp_reset_reason_t g_reason = ESP_RST_UNKNOWN;
bool g_safeMode = false;
uint32_t g_lastLogMs[kDevs] = {};
uint32_t g_unlogged[kDevs] = {};
std::atomic<bool> g_ppgGlitch{false};
std::atomic<uint8_t> g_hangRequest{kNoHang};  // a Task
std::atomic<bool> g_softWatched[kTasks] = {};

const char* reasonText(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON: return "POWER-ON (cable plugged in, or the supply cut out completely)";
        case ESP_RST_BROWNOUT: return "BROWNOUT (3.3 V sagged: weak cable/port, loose power wire, current spike)";
        case ESP_RST_USB: return "USB host (port opened with reset / uploader)";
        case ESP_RST_TASK_WDT: return "TASK WATCHDOG (a task stalled)";
        case ESP_RST_INT_WDT: return "INTERRUPT WATCHDOG";
        case ESP_RST_WDT: return "WATCHDOG (other)";
        case ESP_RST_PANIC: return "CRASH (panic, backtrace was printed before the reset)";
        case ESP_RST_SW: return "software restart";
        case ESP_RST_EXT: return "reset pin";
        case ESP_RST_PWR_GLITCH: return "POWER GLITCH";
        case ESP_RST_CPU_LOCKUP: return "CPU lock-up";
        default: return "unknown";
    }
}

// Resets that count towards safe mode. A brownout is the supply's fault, not
// the firmware's, and the rest are deliberate.
bool crashed(esp_reset_reason_t r, const Record& prev, bool prevValid) {
    switch (r) {
        case ESP_RST_PANIC:
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:
        case ESP_RST_CPU_LOCKUP: return true;
        case ESP_RST_SW: return prevValid && prev.stalled != 0;  // the soft watchdog
        default: return false;
    }
}

// The first bytes of the firmware's ELF SHA-256: differs for every build.
uint32_t buildId() {
    uint32_t id = 0;
    memcpy(&id, esp_app_get_description()->app_elf_sha256, sizeof(id));
    return id;
}

const char* stageName(uint8_t s) {
    return s < static_cast<uint8_t>(Stage::Count) ? kStageNames[s] : "?";
}

void printDevices(const Record& r) {
    for (size_t d = 0; d < kDevs; ++d) {
        Log.printf("[DIAG]   %-8s I2C errors %lu (last: %s), lost %lux, recovered %lux\n", kDevNames[d],
                   static_cast<unsigned long>(r.i2cErrors[d]), i2c::errorName(r.lastError[d]),
                   static_cast<unsigned long>(r.losses[d]), static_cast<unsigned long>(r.recoveries[d]));
    }
}

void printHeartbeats(const Record& r) {
    Log.print("[DIAG]   last heartbeat, seconds before the end:");
    for (size_t t = 0; t < kTasks; ++t) {
        if (r.aliveMs[t] != 0) Log.printf(" %s %.1f", kTaskNames[t], (r.uptimeMs - r.aliveMs[t]) / 1000.0f);
        else if (t < kCoreTasks) Log.printf(" %s never", kTaskNames[t]);
    }
    Log.println();
}

const char* bootBusName(uint8_t s) {
    return s <= static_cast<uint8_t>(i2c::BusState::Stuck) ? i2c::busStateName(static_cast<i2c::BusState>(s)) : "?";
}

void printPrevious() {
    if (!g_prevValid) {
        Log.println("[DIAG] previous session: none recorded (power-on)");
        return;
    }
    Log.printf("[DIAG] previous session: up %.1f s, stopped at stage '%s', I2C bus at boot: %s\n",
               g_prev.uptimeMs / 1000.0f, stageName(g_prev.stage), bootBusName(g_prev.bootBus));
    if (g_prev.stalled > 0 && g_prev.stalled <= kTasks) {
        Log.printf("[DIAG]   restarted by the soft watchdog: task '%s' stalled\n", kTaskNames[g_prev.stalled - 1]);
    }
    printDevices(g_prev);
    printHeartbeats(g_prev);
}

void configureWatchdog() {
    esp_task_wdt_config_t c = {};
    c.timeout_ms = kTaskWdtMs;
    c.idle_core_mask = 1;  // keep watching the idle task (starvation)
    c.trigger_panic = true;
    esp_err_t err = esp_task_wdt_reconfigure(&c);
    if (err == ESP_ERR_INVALID_STATE) err = esp_task_wdt_init(&c);
    if (err != ESP_OK) Log.printf("[DIAG] task watchdog setup failed (%d)\n", err);
}

static_assert(static_cast<int>(Hang::Ppg) == static_cast<int>(Task::Ppg) &&
                  static_cast<int>(Hang::Imu) == static_cast<int>(Task::Imu) &&
                  static_cast<int>(Hang::Ui) == static_cast<int>(Task::Ui) &&
                  static_cast<int>(Hang::Ota) == static_cast<int>(Task::Ota) &&
                  static_cast<int>(Hang::Ble) == static_cast<int>(Task::Ble),
              "the task hangs share their values with Task");

bool isCore(Task t) { return static_cast<size_t>(t) < kCoreTasks; }

[[noreturn]] void hangHere(const char* what) {
    Log.printf("[TEST] %s hangs now - a watchdog must restart the chip\n", what);
    for (;;) vTaskDelay(portMAX_DELAY);
}

// Busy loop the optimiser keeps: an empty infinite loop is undefined in C++.
[[noreturn]] void spin() {
    volatile uint32_t n = 0;
    for (;;) n = n + 1;
}

void checkStalls(uint32_t now) {
    for (size_t i = kCoreTasks; i < kTasks; ++i) {
        // One read of the stamp: unwatch() may zero it between two reads, and
        // a zero stamp would look like a stall as long as the uptime.
        const uint32_t at = g_rec.aliveMs[i];
        if (!g_softWatched[i] || at == 0) continue;
        const int32_t age = static_cast<int32_t>(now - at);
        if (age <= static_cast<int32_t>(kSoftStallMs)) continue;
        g_rec.stalled = static_cast<uint8_t>(i + 1);
        Log.printf("[DIAG] task '%s' stalled for %ld s -> restarting\n", kTaskNames[i], static_cast<long>(age / 1000));
        delay(kRestartLogMs);
        esp_restart();
    }
}

void printCrashStreak() {
    const uint8_t n = g_rec.crashStreak;
    if (n == 0) return;
    Log.printf("[DIAG] crash %u in a row of this firmware (safe mode from %u)\n", n, cfg::kSafeModeCrashes);
    if (g_safeMode) {
        Log.printf("[DIAG] SAFE MODE: no sensors; consoles and WiFi maintenance mode only. Upload a fixed "
                   "firmware, or \"reboot\"; normal mode is tried again in %lu min.\n",
                   static_cast<unsigned long>(cfg::kSafeModeRetryMs / 60000));
    }
}

}  // namespace

void begin() {
    g_reason = esp_reset_reason();
    g_prevValid = g_reason != ESP_RST_POWERON && g_rec.magic == kMagic;
    const uint32_t boots = g_prevValid ? g_rec.boots + 1 : 1;
    if (g_prevValid) g_prev = g_rec;
    const uint32_t build = buildId();
    const core::BootRecord prev{g_prevValid, g_prev.build == build, g_prev.crashStreak};
    g_rec = Record{};
    g_rec.magic = kMagic;
    g_rec.boots = boots;
    g_rec.build = build;
    g_rec.crashStreak = core::crashStreakAtBoot(prev, crashed(g_reason, g_prev, g_prevValid));
    g_safeMode = core::safeModeFor(g_rec.crashStreak, cfg::kSafeModeCrashes);
    configureWatchdog();
    const esp_err_t err = esp_task_wdt_add(nullptr);  // setup(): see setupDone()
    if (err != ESP_OK) Log.printf("[DIAG] setup(): watchdog subscribe failed (%d)\n", err);

    Log.printf("[DIAG] boot #%lu since power-on, reset: %s\n", static_cast<unsigned long>(boots),
               reasonText(g_reason));
    printPrevious();
    printCrashStreak();
}

void setupDone() { esp_task_wdt_delete(nullptr); }

void feedSetup() { esp_task_wdt_reset(); }

bool safeMode() { return g_safeMode; }

void restart(const char* why) {
    g_rec.crashStreak = core::crashStreakForRetry(g_rec.crashStreak, cfg::kSafeModeCrashes);
    Log.printf("[DIAG] restarting: %s\n", why);
    delay(kRestartLogMs);
    esp_restart();
}

void stage(Stage s) {
    g_rec.stage = static_cast<uint8_t>(s);
    g_rec.uptimeMs = millis();
    esp_task_wdt_reset();  // setup() is watched until setupDone()
    if (s == Stage::Sensors && g_prevValid && g_prev.hangSetup) hangHere("setup()");  // once: g_rec has no flag
}

void bootBus(i2c::BusState s) { g_rec.bootBus = static_cast<uint8_t>(s); }

void watch(Task t) {
    const size_t i = static_cast<size_t>(t);
    g_rec.aliveMs[i] = millis();  // before the soft watchdog looks at it
    if (!isCore(t)) {
        uint8_t stale = static_cast<uint8_t>(t);  // a hangtest aimed at an earlier run of this task
        g_hangRequest.compare_exchange_strong(stale, kNoHang);
        g_softWatched[i] = true;
        return;
    }
    const esp_err_t err = esp_task_wdt_add(nullptr);
    if (err != ESP_OK) Log.printf("[DIAG] %s: watchdog subscribe failed (%d)\n", kTaskNames[i], err);
}

void unwatch(Task t) {
    const size_t i = static_cast<size_t>(t);
    g_softWatched[i] = false;
    g_rec.aliveMs[i] = 0;
}

void alive(Task t) {
    const size_t i = static_cast<size_t>(t);
    uint8_t target = static_cast<uint8_t>(t);
    if (g_hangRequest.compare_exchange_strong(target, kNoHang)) hangHere(kTaskNames[i]);
    if (isCore(t)) esp_task_wdt_reset();
    const uint32_t now = millis();
    g_rec.aliveMs[i] = now;
    g_rec.uptimeMs = now;
}

void poll() {
    const uint32_t now = millis();
    checkStalls(now);
    if (!g_safeMode && g_rec.crashStreak != 0 && now >= cfg::kStableRunMs) {
        Log.printf("[DIAG] up %lu s: crash streak over\n", static_cast<unsigned long>(now / 1000));
        g_rec.crashStreak = 0;
    }
}

bool tasksAlive(uint32_t maxAgeMs) {
    const uint32_t now = millis();
    for (size_t t = 0; t < kCoreTasks; ++t) {
        const uint32_t at = g_rec.aliveMs[t];
        // signed: a task may stamp a time just after `now` was read
        if (at == 0 || static_cast<int32_t>(now - at) > static_cast<int32_t>(maxAgeMs)) return false;
    }
    return true;
}

void i2cError(Dev d, uint8_t code) {
    const size_t i = static_cast<size_t>(d);
    ++g_rec.i2cErrors[i];
    g_rec.lastError[i] = code;
    const uint32_t now = millis();
    if (g_lastLogMs[i] != 0 && now - g_lastLogMs[i] < kLogIntervalMs) {
        ++g_unlogged[i];
        return;
    }
    Log.printf("[I2C] %s: %s (total %lu, %lu more since last report)\n", kDevNames[i], i2c::errorName(code),
               static_cast<unsigned long>(g_rec.i2cErrors[i]), static_cast<unsigned long>(g_unlogged[i]));
    g_lastLogMs[i] = now;
    g_unlogged[i] = 0;
}

void sensorLost(Dev d, const char* why) {
    const size_t i = static_cast<size_t>(d);
    ++g_rec.losses[i];
    Log.printf("[DIAG] %s lost: %s -> recovering\n", kDevNames[i], why);
}

void sensorRecovered(Dev d) {
    const size_t i = static_cast<size_t>(d);
    ++g_rec.recoveries[i];
    Log.printf("[DIAG] %s recovered\n", kDevNames[i]);
}

void printStatus() {
    Log.printf("[DIAG] boot #%lu, reset: %s, up %.1f s, stage '%s', I2C bus at boot: %s\n",
               static_cast<unsigned long>(g_rec.boots), reasonText(g_reason), millis() / 1000.0f,
               stageName(g_rec.stage), bootBusName(g_rec.bootBus));
    printCrashStreak();
    printDevices(g_rec);
    Log.print("[DIAG]   heartbeat age (s):");
    const uint32_t now = millis();
    for (size_t t = 0; t < kTasks; ++t) {
        if (g_rec.aliveMs[t] != 0) Log.printf(" %s %.2f", kTaskNames[t], (now - g_rec.aliveMs[t]) / 1000.0f);
        else if (t < kCoreTasks) Log.printf(" %s -", kTaskNames[t]);
    }
    Log.printf("\n[DIAG]   heap free %lu B (min %lu B)\n", static_cast<unsigned long>(ESP.getFreeHeap()),
               static_cast<unsigned long>(ESP.getMinFreeHeap()));
    printPrevious();
}

void requestPpgGlitch() { g_ppgGlitch.store(true); }
bool takePpgGlitchRequest() { return g_ppgGlitch.exchange(false); }

bool parseHang(const char* name, Hang& h) {
    static const char* const kNames[] = {"ppg", "imu", "ui", "ota", "ble", "spin", "irq", "setup"};
    for (size_t i = 0; i < sizeof(kNames) / sizeof(kNames[0]); ++i) {
        if (!strcmp(name, kNames[i])) {
            h = static_cast<Hang>(i);
            return true;
        }
    }
    return false;
}

bool provokeHang(Hang h) {
    switch (h) {
        case Hang::Spin:
            Log.println("[TEST] busy loop at top priority - the task watchdog must restart the chip");
            delay(kRestartLogMs);
            vTaskPrioritySet(nullptr, configMAX_PRIORITIES - 1);
            spin();
        case Hang::Irq:
            Log.println("[TEST] busy loop with interrupts off - the interrupt watchdog must restart the chip");
            delay(kRestartLogMs);
            portDISABLE_INTERRUPTS();
            spin();
        case Hang::Setup:
            g_rec.hangSetup = 1;
            Log.println("[TEST] restarting; the next boot hangs in setup()");
            delay(kRestartLogMs);
            esp_restart();
        default: {
            const Task t = static_cast<Task>(h);  // Ppg..Ble share their values with Task
            if (!isCore(t) && !g_softWatched[static_cast<size_t>(t)]) return false;
            g_hangRequest = static_cast<uint8_t>(t);
            return true;
        }
    }
}

}  // namespace diag
