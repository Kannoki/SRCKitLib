#pragma once

// Host stub of the SRC Kit Core scheduler. The line sensor only needs the
// input poll registration, so the stub keeps the last registered poll and
// lets the test run it on demand.

void windifySrcKitAddInputPoll(void (*poll)());
void windifySrcKitRunInputPolls();
