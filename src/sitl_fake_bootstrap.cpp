#include "Device/SerialUdp.h"

#include <ArduinoFake.h>

#include <cstdint>
#include <ctime>

using namespace fakeit;

namespace {

// Microseconds since the first call. POSIX clock_gettime rather than
// <chrono>, because Arduino.h defines round() and abs() as macros and those
// break the chrono headers.
uint64_t hostMonotonicMicros()
{
  timespec ts{};
  ::clock_gettime(CLOCK_MONOTONIC, &ts);
  const uint64_t now = static_cast<uint64_t>(ts.tv_sec) * 1000000ull
                     + static_cast<uint64_t>(ts.tv_nsec) / 1000ull;
  static const uint64_t origin = now;
  return now - origin;
}

// Configure minimal host-side Arduino behavior before other global constructors.
struct SitlFakeBootstrap
{
  SitlFakeBootstrap()
  {
    // Real monotonic time, anchored at process start.
    //
    // These used to be call counters — micros() advanced 1000 us on *every
    // call* and millis() 1 ms, so the firmware's notion of time ran at an
    // arbitrary multiple of real time set by how often the code happened to
    // ask. Every dt, loop rate, filter cutoff and telemetry interval in SITL
    // was wrong by that factor, and nothing measured in simulation could
    // transfer to hardware (issue M2).
    When(Method(ArduinoFake(), millis)).AlwaysDo([]() {
      return static_cast<unsigned long>(hostMonotonicMicros() / 1000ull);
    });

    When(Method(ArduinoFake(), micros)).AlwaysDo([]() {
      return static_cast<unsigned long>(hostMonotonicMicros());
    });

    When(Method(ArduinoFake(), delay)).AlwaysReturn();
    When(Method(ArduinoFake(), delayMicroseconds)).AlwaysReturn();

    When(Method(ArduinoFake(), pinMode)).AlwaysReturn();
    When(Method(ArduinoFake(), digitalWrite)).AlwaysReturn();
    When(Method(ArduinoFake(), digitalRead)).AlwaysReturn(0);
    When(Method(ArduinoFake(), analogRead)).AlwaysReturn(0);
    When(Method(ArduinoFake(), analogReference)).AlwaysReturn();
    When(Method(ArduinoFake(), analogWrite)).AlwaysReturn();

    When(Method(ArduinoFake(), pulseIn)).AlwaysReturn(0ul);
    When(Method(ArduinoFake(), pulseInLong)).AlwaysReturn(0ul);
    When(Method(ArduinoFake(), shiftOut)).AlwaysReturn();
    When(Method(ArduinoFake(), shiftIn)).AlwaysReturn(static_cast<uint8_t>(0));
    When(Method(ArduinoFake(), detachInterrupt)).AlwaysReturn();
    When(Method(ArduinoFake(), attachInterrupt)).AlwaysReturn();
    When(Method(ArduinoFake(), cli)).AlwaysReturn();
    When(Method(ArduinoFake(), sei)).AlwaysReturn();
    When(Method(ArduinoFake(), tone)).AlwaysReturn();
    When(Method(ArduinoFake(), noTone)).AlwaysReturn();
    When(Method(ArduinoFake(), randomSeed)).AlwaysReturn();
    When(Method(ArduinoFake(), map)).AlwaysDo([](long v, long inMin, long inMax, long outMin, long outMax) {
      if(inMax == inMin) return outMin;
      return (v - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
    });
    When(Method(ArduinoFake(), yield)).AlwaysReturn();

    // Register our generic Stream/Print proxies so ArduinoFake's lookup doesn't crash
    getArduinoFakeContext()->Mapping[(Stream*)&Espfc::Device::sitlSerial0] = getArduinoFakeContext()->Stream();
    getArduinoFakeContext()->Mapping[(Print*)&Espfc::Device::sitlSerial0]  = getArduinoFakeContext()->Print();
  }
};

__attribute__((init_priority(101))) static SitlFakeBootstrap bootstrap;

}
