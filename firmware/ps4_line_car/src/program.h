#pragma once

#include <stdint.h>

namespace program {

enum class Result : uint8_t { Running, Done, Failed };

bool start(uint32_t nowMs);
Result step(uint32_t nowMs, float dtSeconds);
void stop();
const char *stopReason();

}  // namespace program
