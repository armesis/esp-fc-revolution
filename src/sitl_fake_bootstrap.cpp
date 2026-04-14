#include "Device/SerialUdp.h"

#include <ArduinoFake.h>

using namespace fakeit;

namespace {

// Configure minimal host-side Arduino behavior before other global constructors.
struct SitlFakeBootstrap
{
  SitlFakeBootstrap()
  {
    When(Method(ArduinoFake(), millis)).AlwaysDo([]() {
      static unsigned long t = 0;
      return t++;
    });

    When(Method(ArduinoFake(), micros)).AlwaysDo([]() {
      static unsigned long t = 0;
      t += 1000;
      return t;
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
