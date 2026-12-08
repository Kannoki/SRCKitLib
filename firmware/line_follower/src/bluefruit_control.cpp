#include "bluefruit_control.h"

#if ENABLE_BLUEFRUIT

#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <string.h>

namespace bluefruit {
namespace {

// Nordic UART Service, as the Bluefruit LE Connect app expects it.
constexpr const char *ServiceUuid = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
constexpr const char *RxUuid = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";  // App -> car.
constexpr const char *TxUuid = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";  // Car -> app.

// One write of the app. Packets and short UART lines fit in one ATT payload.
constexpr size_t MaxWrite = 20;
// Default ATT MTU of 23 leaves 20 bytes per notification.
constexpr size_t NotifyChunk = 20;

struct Message {
    enum class Kind : uint8_t { Data, Connected, Disconnected } kind;
    uint8_t length;
    char data[MaxWrite];
};

QueueHandle_t inbox = nullptr;
BLECharacteristic *txCharacteristic = nullptr;
volatile bool isConnected = false;

// Text of the last UART write, handed out one character per poll.
char pendingText[MaxWrite];
uint8_t pendingLength = 0;
uint8_t pendingIndex = 0;

void post(Message::Kind kind, const char *data, size_t length) {
    if (!inbox) return;
    Message message{};
    message.kind = kind;
    message.length = static_cast<uint8_t>(length > MaxWrite ? MaxWrite : length);
    if (data && message.length) memcpy(message.data, data, message.length);
    // Never block the BLE task. A full inbox drops the write.
    xQueueSend(inbox, &message, 0);
}

class ServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer *) override {
        isConnected = true;
        post(Message::Kind::Connected, nullptr, 0);
    }
    void onDisconnect(BLEServer *server) override {
        isConnected = false;
        post(Message::Kind::Disconnected, nullptr, 0);
        server->startAdvertising();
    }
};

class RxCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *characteristic) override {
        // std::string on core 2.x, String on core 3.x: both have c_str/length.
        const auto value = characteristic->getValue();
        post(Message::Kind::Data, value.c_str(), value.length());
    }
};

// "!B" + button + state + checksum, where the checksum is the inverted sum
// of the bytes before it.
bool parseButtonPacket(const Message &message, Event &event) {
    if (message.length < 5 || message.data[0] != '!' || message.data[1] != 'B') return false;
    uint8_t sum = 0;
    for (int index = 0; index < 4; ++index) sum += static_cast<uint8_t>(message.data[index]);
    if (static_cast<uint8_t>(~sum) != static_cast<uint8_t>(message.data[4])) return false;
    const int button = message.data[2] - '0';
    if (button < 1 || button > 8) return false;
    event.type = Event::Type::Button;
    event.button = static_cast<Button>(button);
    event.pressed = message.data[3] == '1';
    return true;
}

}  // namespace

void begin(const char *name) {
    inbox = xQueueCreate(16, sizeof(Message));

    BLEDevice::init(name);
    BLEServer *server = BLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());

    BLEService *service = server->createService(ServiceUuid);
    txCharacteristic = service->createCharacteristic(TxUuid, BLECharacteristic::PROPERTY_NOTIFY);
    txCharacteristic->addDescriptor(new BLE2902());
    BLECharacteristic *rx = service->createCharacteristic(
        RxUuid, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
    rx->setCallbacks(new RxCallbacks());
    service->start();

    BLEAdvertising *advertising = BLEDevice::getAdvertising();
    advertising->addServiceUUID(ServiceUuid);
    advertising->setScanResponse(true);
    BLEDevice::startAdvertising();
}

bool connected() {
    return isConnected;
}

bool poll(Event &event) {
    for (;;) {
        if (pendingIndex < pendingLength) {
            event.type = Event::Type::Text;
            event.text = pendingText[pendingIndex++];
            return true;
        }

        Message message;
        if (!inbox || xQueueReceive(inbox, &message, 0) != pdTRUE) return false;

        switch (message.kind) {
            case Message::Kind::Connected:
                event.type = Event::Type::Connected;
                return true;
            case Message::Kind::Disconnected:
                pendingLength = pendingIndex = 0;
                event.type = Event::Type::Disconnected;
                return true;
            case Message::Kind::Data:
                // Controller packets start with '!'. Other packet types
                // (colour, sensors) are ignored rather than read as text.
                if (message.length > 0 && message.data[0] == '!') {
                    if (parseButtonPacket(message, event)) return true;
                    continue;
                }
                memcpy(pendingText, message.data, message.length);
                pendingLength = message.length;
                pendingIndex = 0;
                continue;
        }
    }
}

void print(const char *text) {
    if (!isConnected || !txCharacteristic) return;
    size_t remaining = strlen(text);
    while (remaining > 0) {
        const size_t chunk = remaining > NotifyChunk ? NotifyChunk : remaining;
        txCharacteristic->setValue(reinterpret_cast<uint8_t *>(const_cast<char *>(text)), chunk);
        txCharacteristic->notify();
        text += chunk;
        remaining -= chunk;
    }
}

}  // namespace bluefruit

#else  // ENABLE_BLUEFRUIT

namespace bluefruit {
void begin(const char *) {}
bool connected() { return false; }
bool poll(Event &) { return false; }
void print(const char *) {}
}  // namespace bluefruit

#endif  // ENABLE_BLUEFRUIT
