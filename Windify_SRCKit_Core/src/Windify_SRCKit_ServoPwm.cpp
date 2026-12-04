#include "Windify_SRCKit_ServoPwm.h"
#include "Windify_SRCKit_Pins.h"

#include <algorithm>
#include <cmath>
#include <driver/mcpwm_prelude.h>

namespace {
using namespace WindifySrcKitPins;
constexpr Pin pins[] = {Servo1Signal, Servo2Signal, Servo3Signal, Servo4Signal};

struct Output {
    mcpwm_cmpr_handle_t comparator = nullptr;
    mcpwm_gen_handle_t generator = nullptr;
    const WindifySrcKitServoPwm *owner = nullptr;
};

Output outputs[4];
mcpwm_timer_handle_t timer = nullptr;
mcpwm_oper_handle_t operators[2] = {};

bool startTimer() {
    if (timer) return true;
    mcpwm_timer_config_t config = {};
    config.group_id = 0;
    config.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
    config.resolution_hz = 1000000;
    config.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
    config.period_ticks = 20000;
    if (mcpwm_new_timer(&config, &timer) != ESP_OK) return false;
    if (mcpwm_timer_enable(timer) == ESP_OK) {
        if (mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP) == ESP_OK) return true;
        mcpwm_timer_disable(timer);
    }
    mcpwm_del_timer(timer);
    timer = nullptr;
    return false;
}

bool configureOutput(int port) {
    Output &output = outputs[port];
    if (output.generator) return true;
    if (!startTimer()) return false;

    // Each operator has two independently adjustable outputs on the same timer.
    mcpwm_oper_handle_t &op = operators[port / 2];
    if (!op) {
        mcpwm_operator_config_t config = {};
        config.group_id = 0;
        if (mcpwm_new_operator(&config, &op) != ESP_OK) return false;
        if (mcpwm_operator_connect_timer(op, timer) != ESP_OK) {
            mcpwm_del_operator(op);
            op = nullptr;
            return false;
        }
    }

    mcpwm_comparator_config_t compareConfig = {};
    compareConfig.flags.update_cmp_on_tez = true;
    if (mcpwm_new_comparator(op, &compareConfig, &output.comparator) != ESP_OK) return false;
    mcpwm_generator_config_t genConfig = {};
    genConfig.gen_gpio_num = pins[port];
    if (mcpwm_new_generator(op, &genConfig, &output.generator) == ESP_OK &&
        mcpwm_generator_set_force_level(output.generator, 0, true) == ESP_OK &&
        mcpwm_generator_set_action_on_timer_event(output.generator,
            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)) == ESP_OK &&
        mcpwm_generator_set_action_on_compare_event(output.generator,
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, output.comparator, MCPWM_GEN_ACTION_LOW)) == ESP_OK) {
        return true;
    }
    if (output.generator) mcpwm_del_generator(output.generator);
    mcpwm_del_comparator(output.comparator);
    output = {};
    return false;
}

bool setPulse(const Output &output, float pulseUs) {
    if (!std::isfinite(pulseUs)) return false;
    const float bounded = std::min(2500.0f, std::max(500.0f, pulseUs));
    return mcpwm_comparator_set_compare_value(output.comparator, std::lround(bounded)) == ESP_OK;
}
}  // namespace

WindifySrcKitServoPwm::~WindifySrcKitServoPwm() {
    release();
}

bool WindifySrcKitServoPwm::begin(WindifySrcKitServoPort port, float pulseUs) {
    const int index = static_cast<int>(port);
    if (index == port_) return true;
    if (index >= static_cast<int>(sizeof(pins) / sizeof(pins[0]))) return false;
    Output &output = outputs[index];
    if (output.owner || !configureOutput(index) || !setPulse(output, pulseUs)) return false;
    if (mcpwm_generator_set_force_level(output.generator, -1, true) != ESP_OK) return false;
    release();
    output.owner = this;
    port_ = index;
    return true;
}

bool WindifySrcKitServoPwm::writeMicroseconds(float pulseUs) {
    return port_ >= 0 && setPulse(outputs[port_], pulseUs);
}

void WindifySrcKitServoPwm::release() {
    if (port_ < 0) return;
    Output &output = outputs[port_];
    mcpwm_generator_set_force_level(output.generator, 0, true);
    output.owner = nullptr;
    port_ = -1;
}
