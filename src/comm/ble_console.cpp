#include "comm/ble_console.h"

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <freertos/ringbuf.h>
#include <freertos/stream_buffer.h>

#include <algorithm>
#include <atomic>
#include <string>

#include "comm/ble_security.h"
#include "config.h"
#include "debug/log.h"

namespace ble_console {

namespace {

constexpr uint16_t kNoClient = BLE_HS_CONN_HANDLE_NONE;
constexpr size_t kTxBufBytes = 4096;  // ~1.5 s of "raw" output
constexpr size_t kRxBufBytes = 256;
constexpr uint16_t kAttHeader = 3;    // a notification carries MTU - 3 bytes
constexpr uint16_t kMinMtu = 23;
constexpr size_t kMaxPayload = cfg::kBleMtu - kAttHeader;
constexpr uint32_t kBatchMs = 20;     // let a burst of output share notifications
constexpr int kSendTries = 50;
constexpr uint32_t kSendRetryMs = 10;  // controller out of buffers: let the link drain

NimBLECharacteristic* g_tx = nullptr;
RingbufHandle_t g_txBuf = nullptr;
StreamBufferHandle_t g_rxBuf = nullptr;
TaskHandle_t g_txTask = nullptr;
std::atomic<uint16_t> g_client{kNoClient};
std::atomic<uint32_t> g_dropped{0};

size_t payloadSize(uint16_t client) {
    const uint16_t mtu = std::max(NimBLEDevice::getServer()->getPeerMTU(client), kMinMtu);
    return std::min(static_cast<size_t>(mtu - kAttHeader), kMaxPayload);
}

// Moves up to max bytes out of the ring buffer (two reads when the data wraps
// around its end).
size_t take(uint8_t* dst, size_t max) {
    size_t total = 0;
    while (total < max) {
        size_t n = 0;
        void* item = xRingbufferReceiveUpTo(g_txBuf, &n, 0, max - total);
        if (!item) break;
        memcpy(dst + total, item, n);
        vRingbufferReturnItem(g_txBuf, item);
        total += n;
    }
    return total;
}

// notify() to one peer goes out whether it subscribed or not, and past the
// link's security: g_client is the only gate - set only for a secured link.
bool send(const uint8_t* data, size_t len) {
    for (int i = 0; i < kSendTries; ++i) {
        const uint16_t client = g_client;
        if (client == kNoClient) return false;
        if (g_tx->notify(data, len, client)) return true;
        vTaskDelay(pdMS_TO_TICKS(kSendRetryMs));
    }
    return false;
}

void reportDropped() {
    const uint32_t dropped = g_dropped.exchange(0);
    if (dropped == 0) return;
    char note[64];
    const int len = snprintf(note, sizeof(note), "\n[CON] BLE too slow: %lu bytes of output dropped\n",
                             static_cast<unsigned long>(dropped));
    send(reinterpret_cast<const uint8_t*>(note), static_cast<size_t>(len));
}

// Output left over when a client goes is not for the next one.
void discardPending(uint8_t* scratch) {
    while (take(scratch, kMaxPayload) > 0) {
    }
    g_dropped = 0;
}

void txTask(void*) {
    uint8_t pkt[kMaxPayload];
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // output queued, or the client left
        vTaskDelay(pdMS_TO_TICKS(kBatchMs));
        for (;;) {
            const uint16_t client = g_client;
            if (client == kNoClient) {
                discardPending(pkt);
                break;
            }
            const size_t n = take(pkt, payloadSize(client));
            if (n == 0) break;
            if (!send(pkt, n) && g_client == client) g_dropped += n;  // a departed client lost nothing
        }
        reportDropped();
    }
}

void clientLeft(uint16_t handle) {
    uint16_t expected = handle;
    if (g_client.compare_exchange_strong(expected, kNoClient) && g_txTask) xTaskNotifyGive(g_txTask);
}

class TxCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(NimBLECharacteristic*, NimBLEConnInfo& info, uint16_t subValue) override {
        const uint16_t handle = info.getConnHandle();
        if (subValue & 0x0001) {  // notifications on
            // The CCCD itself needs a secured link; checked again here because
            // this output carries everything the console prints.
            if (!ble_security::secure(info)) {
                Log.println("[CON] BLE console subscription refused: link not paired");
                return;
            }
            g_client = handle;
            Log.printf("[CON] BLE console connected (fw " FW_VERSION ") - type help\n");
        } else {
            clientLeft(handle);
        }
    }
};

class RxCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
        if (!ble_security::secure(info)) {  // the characteristic already demands it
            Log.println("[CON] BLE input refused: link not paired");
            return;
        }
        const std::string val = c->getValue();
        // Whole writes only: a partial one would glue its head to the next command.
        if (xStreamBufferSpacesAvailable(g_rxBuf) < val.size()) {
            Log.println("[CON] BLE input dropped: console busy");
            return;
        }
        xStreamBufferSend(g_rxBuf, val.data(), val.size(), 0);  // single writer: it fits
    }
};

}  // namespace

void begin(NimBLEServer* server) {
    g_txBuf = xRingbufferCreate(kTxBufBytes, RINGBUF_TYPE_BYTEBUF);
    g_rxBuf = xStreamBufferCreate(kRxBufBytes, 1);
    configASSERT(g_txBuf && g_rxBuf);

    NimBLEService* svc = server->createService(cfg::kConsoleServiceUuid);
    NimBLECharacteristic* rx =
        svc->createCharacteristic(cfg::kConsoleRxUuid, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR |
                                                           NIMBLE_PROPERTY::WRITE_ENC | NIMBLE_PROPERTY::WRITE_AUTHEN);
    rx->setCallbacks(new RxCallbacks());
    g_tx = svc->createCharacteristic(cfg::kConsoleTxUuid, NIMBLE_PROPERTY::NOTIFY);
    g_tx->setCallbacks(new TxCallbacks());

    if (xTaskCreate(txTask, "blecon", cfg::kBleConsoleTaskStack, nullptr, cfg::kBleConsoleTaskPrio, &g_txTask) !=
        pdPASS) {
        Log.println("[BOOT] Failed to start task 'blecon'");
        g_txTask = nullptr;
    }
}

void onDisconnect(uint16_t connHandle) { clientLeft(connHandle); }

void write(const uint8_t* data, size_t len) {
    if (g_client == kNoClient || !g_txTask || len == 0) return;
    if (xRingbufferSend(g_txBuf, data, len, 0) != pdTRUE) g_dropped += len;
    xTaskNotifyGive(g_txTask);
}

size_t read(char* buf, size_t max) {
    return g_rxBuf ? xStreamBufferReceive(g_rxBuf, buf, max, 0) : 0;
}

bool active() { return g_client != kNoClient; }

}  // namespace ble_console
