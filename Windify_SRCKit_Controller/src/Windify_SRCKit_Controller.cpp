#include "Windify_SRCKit_Controller.h"

#include <Arduino.h>
#include <esp_bt_main.h>
#include <esp_gap_bt_api.h>
#include <esp_hidh_api.h>
#include <Preferences.h>
#include <string.h>
#include <Windify_SRCKit_Core.h>
#include <Windify_SRCKit_DS4.h>

#if !defined(CONFIG_BT_HID_HOST_ENABLED)
#error "The SRC Kit controller requires the Windify ESP32 Classic HID SDK."
#elif ESP_ARDUINO_VERSION != ESP_ARDUINO_VERSION_VAL(3, 1, 3)
#error "The SRC Kit controller requires Arduino ESP32 3.1.3 with the Windify Classic HID SDK."
#endif

namespace {

using namespace WindifySrcKitPins;

// The neutral value of a stick.
constexpr uint8_t StickCentre = 128;

// The number of steps the sticks take to reach their target.
int accelerationSteps = 1;

WindifySrcKitControllerState state = {false, 0, 0, StickCentre, StickCentre,
                                      StickCentre, StickCentre};

// The smoothed stick values, 0..255.
int axes[4] = {StickCentre, StickCentre, StickCentre, StickCentre};

// True when the button events are dispatched by the poll instead of by the
// report handler.
bool automaticMode = false;
bool dispatching = false;
uint16_t pendingButtons = 0;
uint16_t dispatchButtons = 0;
void (*buttonHandler)() = nullptr;

bool started = false;

// The Bluetooth address of the controller that is paired with the board.
esp_bd_addr_t controllerAddress = {};
bool controllerKnown = false;
bool controllerFound = false;
bool controllerConnecting = false;
bool controllerConnected = false;
uint8_t controllerHandle = 0;
bool inquiryActive = false;
uint32_t connectStartedMs = 0;
constexpr uint32_t CONNECT_TIMEOUT_MS = 8000;

/**
 * Smooth the sticks towards the values of the last report.
 *
 * The Y axis of a stick grows downwards, while the editor expects a value
 * that grows upwards, so the Y axis is mirrored here.
 * @param leftX Raw value of the left stick, X.
 * @param leftY Raw value of the left stick, Y.
 * @param rightX Raw value of the right stick, X.
 * @param rightY Raw value of the right stick, Y.
 */
void updateAxes(uint8_t leftX, uint8_t leftY, uint8_t rightX, uint8_t rightY) {
    state.leftX = leftX;
    state.leftY = leftY;
    state.rightX = rightX;
    state.rightY = rightY;

    const int targets[4] = {
        static_cast<int>(leftX),
        255 - static_cast<int>(leftY),
        static_cast<int>(rightX),
        255 - static_cast<int>(rightY),
    };
    const int step = (200 + accelerationSteps - 1) / accelerationSteps;
    for (size_t index = 0; index < 4; ++index) {
        const int delta = targets[index] - axes[index];
        if (delta > step) {
            axes[index] += step;
        } else if (delta < -step) {
            axes[index] -= step;
        } else {
            axes[index] = targets[index];
        }
    }
}

/**
 * Forget everything the controller reported, so a reconnect starts clean.
 */
void resetController() {
    state.connected = false;
    state.buttons = 0;
    state.pressed = 0;
    state.leftX = StickCentre;
    state.leftY = StickCentre;
    state.rightX = StickCentre;
    state.rightY = StickCentre;
    for (size_t index = 0; index < 4; ++index) {
        axes[index] = StickCentre;
    }
    pendingButtons = 0;
    dispatchButtons = 0;
}

/**
 * Persist the paired controller address so a reboot reconnects instantly,
 * without a new discovery.
 */
void saveControllerAddress() {
    Preferences prefs;
    if (!prefs.begin("ds4", false)) return;
    prefs.putBytes("addr", controllerAddress, ESP_BD_ADDR_LEN);
    prefs.end();
    Serial.printf("Controller: saved address %02x:%02x:%02x:%02x:%02x:%02x\n",
                  controllerAddress[0], controllerAddress[1], controllerAddress[2],
                  controllerAddress[3], controllerAddress[4], controllerAddress[5]);
}

bool loadControllerAddress() {
    Preferences prefs;
    if (!prefs.begin("ds4", true)) return false;
    const size_t read = prefs.getBytes("addr", controllerAddress, ESP_BD_ADDR_LEN);
    prefs.end();
    if (read != ESP_BD_ADDR_LEN) return false;
    controllerKnown = true;
    Serial.printf("Controller: remembered address %02x:%02x:%02x:%02x:%02x:%02x\n",
                  controllerAddress[0], controllerAddress[1], controllerAddress[2],
                  controllerAddress[3], controllerAddress[4], controllerAddress[5]);
    return true;
}

/**
 * Start (or restart) the inquiry for the controller.
 */
void scanForController() {
    if (inquiryActive || controllerConnecting || controllerConnected) return;
    controllerFound = false;
    inquiryActive = true;
    if (esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 8, 0) != ESP_OK) {
        inquiryActive = false;
        Serial.println("Controller: Bluetooth inquiry could not start");
    }
}

/**
 * True when the name of a device is the name of a DualShock 4.
 * @param name Name of the device.
 * @param length Length of the name.
 * @return True when the device is a DualShock 4.
 */
bool isDualShockName(const uint8_t *name, size_t length) {
    static constexpr char expected[] = "Wireless Controller";
    const size_t expectedLength = sizeof(expected) - 1;
    return name && (length == expectedLength || (length == sizeof(expected) && !name[expectedLength]))
        && memcmp(name, expected, expectedLength) == 0;
}

/**
 * Handle a report of the controller.
 * @param data Received report.
 * @param size Length of the report.
 */
void handleReport(const uint8_t *data, size_t size) {
    WindifyDs4Report report;
    if (!windifyDs4ParseReport(data, size, report)) return;

    const uint16_t pressed =
        state.connected ? static_cast<uint16_t>(report.buttons & ~state.buttons) : 0;

    state.connected = true;
    state.buttons = report.buttons;
    state.pressed = pressed;

    updateAxes(report.leftX, report.leftY, report.rightX, report.rightY);

    if (!automaticMode) {
        pendingButtons = static_cast<uint16_t>(pendingButtons | pressed);
    }
}

/**
 * Run the button handler for the buttons that went down.
 */
void dispatchPendingButtons() {
    if (!pendingButtons || !buttonHandler || dispatching) return;
    dispatchButtons = pendingButtons;
    pendingButtons = 0;
    dispatching = true;
    buttonHandler();
    dispatching = false;
}

/**
 * Poll the controller.
 *
 * The Bluetooth stack calls the report handler on its own task, so the poll
 * only dispatches the button events to the handler of the sketch.
 */
void pollController() {
    // esp_bt_hid_host_connect() can return ESP_OK and then never emit an OPEN
    // event (controller out of range, half-paired). Without a timeout the
    // state machine wedges in "connecting" forever and pairing looks dead.
    if (controllerConnecting &&
        static_cast<uint32_t>(millis() - connectStartedMs) > CONNECT_TIMEOUT_MS) {
        controllerConnecting = false;
        Serial.println("Controller: connect timed out, rescanning");
        scanForController();
    }
    dispatchPendingButtons();
}

/**
 * Handle the events of the Bluetooth HID host.
 * @param event Event of the host.
 * @param param Parameters of the event.
 */
void handleHidEvent(esp_hidh_cb_event_t event, esp_hidh_cb_param_t *param) {
    switch (event) {
        case ESP_HIDH_INIT_EVT:
            Serial.printf("Controller: HID host init status=%d\n", (int)param->init.status);
            if (param->init.status == ESP_HIDH_OK) {
                if (controllerKnown) {
                    // Reconnect the remembered controller directly.
                    Serial.println("Controller: reconnecting remembered controller");
                    controllerConnecting = true;
                    connectStartedMs = millis();
                    if (esp_bt_hid_host_connect(controllerAddress) != ESP_OK) {
                        controllerConnecting = false;
                        scanForController();
                    }
                } else {
                    Serial.println("Controller: hold SHARE and PS to pair a DualShock 4");
                    scanForController();
                }
            } else {
                Serial.println("Controller: Bluetooth HID host initialization failed");
            }
            break;
        case ESP_HIDH_OPEN_EVT:
            controllerConnecting = false;
            Serial.printf("Controller: HID open status=%d handle=%d\n", (int)param->open.status,
                          param->open.handle);
            if (param->open.status != ESP_HIDH_OK) {
                if (!controllerConnected) scanForController();
                break;
            }
            if (!controllerKnown) {
                // First pairing: adopt whoever opened successfully.
                memcpy(controllerAddress, param->open.bd_addr, ESP_BD_ADDR_LEN);
                controllerKnown = true;
                saveControllerAddress();
            } else if (memcmp(param->open.bd_addr, controllerAddress, ESP_BD_ADDR_LEN) != 0) {
                // A different controller is trying to connect, so it is
                // refused. The board only talks to the one it paired with.
                esp_bt_hid_host_disconnect(param->open.bd_addr);
                break;
            }
            controllerHandle = param->open.handle;
            controllerConnected = true;
            inquiryActive = false;
            esp_bt_gap_cancel_discovery();
            resetController();
            Serial.println("Controller: connected");
            break;
        case ESP_HIDH_CLOSE_EVT:
            Serial.printf("Controller: HID close status=%d handle=%d\n", (int)param->close.status,
                          param->close.handle);
            if (controllerConnected && param->close.handle == controllerHandle) {
                controllerConnected = false;
                resetController();
                // The controller may come back, so the inquiry starts again.
                scanForController();
            }
            break;
        case ESP_HIDH_DATA_IND_EVT:
            if (controllerConnected && param->data_ind.handle == controllerHandle &&
                param->data_ind.status == ESP_HIDH_OK) {
                handleReport(param->data_ind.data, param->data_ind.len);
            }
            break;
        default:
            break;
    }
}

/**
 * Handle the events of the Bluetooth stack that are not about the HID host.
 * @param event Event of the stack.
 * @param param Parameters of the event.
 */
void handleGapEvent(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param) {
    if (event == ESP_BT_GAP_CFM_REQ_EVT) {
        Serial.println("Controller: SSP confirm request");
        // Accept a first pairing, and a reconnect of the remembered one. The
        // old code also re-set the IO capability here, mid-pairing, which
        // derails the SSP negotiation and makes pairing look dead.
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
    } else if (event == ESP_BT_GAP_PIN_REQ_EVT) {
        Serial.println("Controller: PIN request");
        esp_bt_pin_code_t pin = {'0', '0', '0', '0'};
        esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_VARIABLE, 4, pin);
    } else if (event == ESP_BT_GAP_DISC_RES_EVT && !controllerFound && !controllerConnecting &&
               !controllerConnected) {
        for (int index = 0; index < param->disc_res.num_prop; ++index) {
            const auto &prop = param->disc_res.prop[index];
            const auto *name = static_cast<const uint8_t *>(prop.val);
            size_t nameLength = prop.len;
            if (prop.type == ESP_BT_GAP_DEV_PROP_EIR) {
                uint8_t length = 0;
                auto *eir = static_cast<uint8_t *>(prop.val);
                name = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &length);
                nameLength = length;
            } else if (prop.type != ESP_BT_GAP_DEV_PROP_BDNAME) {
                continue;
            }
            if (!isDualShockName(name, nameLength)) continue;
            memcpy(controllerAddress, param->disc_res.bda, ESP_BD_ADDR_LEN);
            controllerKnown = true;
            controllerFound = true;
            saveControllerAddress();
            inquiryActive = false;
            esp_bt_gap_cancel_discovery();
            break;
        }
    } else if (event == ESP_BT_GAP_DISC_STATE_CHANGED_EVT) {
        inquiryActive = param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED;
        if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED && !controllerConnected &&
            !controllerConnecting) {
            if (controllerFound) {
                Serial.println("Controller: connecting to found controller");
                controllerConnecting = true;
                connectStartedMs = millis();
                if (esp_bt_hid_host_connect(controllerAddress) != ESP_OK) {
                    controllerConnecting = false;
                    scanForController();
                }
            } else {
                scanForController();
            }
        }
    }
}

}  // namespace

bool windifySrcKitControllerBegin() {
    if (started) return true;

    if (!btStartMode(BT_MODE_CLASSIC_BT)) {
        Serial.println("Controller: failed to start Bluetooth Classic");
        return false;
    }

    esp_bt_io_cap_t io = ESP_BT_IO_CAP_NONE;
    if (esp_bluedroid_init() != ESP_OK || esp_bluedroid_enable() != ESP_OK ||
        esp_bt_gap_register_callback(handleGapEvent) != ESP_OK ||
        esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &io, sizeof(io)) != ESP_OK ||
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE) != ESP_OK ||
        esp_bt_hid_host_register_callback(handleHidEvent) != ESP_OK ||
        esp_bt_hid_host_init() != ESP_OK) {
        Serial.println("Controller: failed to configure Bluetooth Classic HID");
        return false;
    }

    // Remembered before init so INIT_EVT can reconnect without discovery.
    loadControllerAddress();
    started = true;
    // The button events are dispatched from the poll of the board, so the
    // handler of the sketch runs on the main loop and not on the Bluetooth
    // task.
    windifySrcKitAddInputPoll(pollController);
    return true;
}

void windifySrcKitControllerSetAccelerationSteps(int steps) {
    if (steps < 1) steps = 1;
    if (steps > 200) steps = 200;
    accelerationSteps = steps;
}

void windifySrcKitControllerSetAutomatic(bool automatic) {
    automaticMode = automatic;
    if (automatic) pendingButtons = 0;
}

void windifySrcKitControllerSetHandler(void (*handler)()) {
    buttonHandler = handler;
}

const WindifySrcKitControllerState &windifySrcKitControllerState() {
    return state;
}

bool windifySrcKitControllerHeld(uint16_t button) {
    return (state.buttons & button) != 0;
}

bool windifySrcKitControllerPressed(uint16_t button) {
    return ((dispatching ? dispatchButtons : state.pressed) & button) != 0;
}

int windifySrcKitControllerAxis(bool right, bool vertical, int sign) {
    const size_t index = (right ? 2u : 0u) + (vertical ? 1u : 0u);
    const int raw = axes[index];
    const int percent = windifyDs4StickPercent(raw, WINDIFY_DS4_STICK_DEAD_BAND);
    const int signedValue = percent * (sign < 0 ? -1 : 1);
    return signedValue > 0 ? signedValue : 0;
}
