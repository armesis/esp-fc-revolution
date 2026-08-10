#include "HostTest.h"

#include <ArduinoFake.h>

using namespace fakeit;

namespace {

uint64_t g_micros = 0;

}

namespace HostTest {

void begin()
{
  When(Method(ArduinoFake(), micros)).AlwaysDo([]() {
    return static_cast<unsigned long>(g_micros);
  });

  When(Method(ArduinoFake(), millis)).AlwaysDo([]() {
    return static_cast<unsigned long>(g_micros / 1000ull);
  });

  When(Method(ArduinoFake(), delay)).AlwaysDo([](unsigned long ms) {
    g_micros += static_cast<uint64_t>(ms) * 1000ull;
  });

  When(Method(ArduinoFake(), delayMicroseconds)).AlwaysDo([](unsigned int us) {
    g_micros += us;
  });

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
  When(Method(ArduinoFake(), yield)).AlwaysReturn();
  When(Method(ArduinoFake(), map)).AlwaysDo([](long v, long inMin, long inMax, long outMin, long outMax) {
    if(inMax == inMin) return outMin;
    return (v - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
  });
}

void setMicros(uint64_t us) { g_micros = us; }
void advanceMicros(uint64_t us) { g_micros += us; }
void advanceMillis(uint64_t ms) { g_micros += ms * 1000ull; }
uint64_t nowMicros() { return g_micros; }

}
