#include "Windify_SRCKit_Core.h"

namespace {
void (*polls[4])() = {};
unsigned int pollCount = 0;
}

void windifySrcKitAddInputPoll(void (*poll)()) {
    if (!poll) return;
    if (pollCount >= sizeof(polls) / sizeof(polls[0])) return;
    polls[pollCount++] = poll;
}

void windifySrcKitRunInputPolls() {
    for (unsigned int index = 0; index < pollCount; ++index) {
        polls[index]();
    }
}
