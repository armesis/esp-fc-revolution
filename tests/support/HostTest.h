#pragma once

// Host test support: Arduino API stubs plus a *controllable* clock.
//
// The SITL entry point (src/sitl_fake_bootstrap.cpp) advances micros() by a
// fixed 1000 us on every call, which is fine for running the firmware but
// useless for testing a controller — a test needs to say "now advance 100 ms"
// and have every subsequent micros() agree. This provides that.

#include <cstdint>

namespace HostTest {

// Install the Arduino API stubs. Call once, first thing in main().
void begin();

// Absolute time control. All firmware calls to micros()/millis() read this.
void setMicros(uint64_t us);
void advanceMicros(uint64_t us);
void advanceMillis(uint64_t ms);
uint64_t nowMicros();

}
