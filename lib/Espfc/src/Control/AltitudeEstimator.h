#pragma once

#include "Model.h"

namespace Espfc {

namespace Control {

// Height and climb-rate estimator.
//
// Two-state complementary filter. The prediction step integrates world-frame
// vertical acceleration on every control tick; the correction step pulls both
// states toward the barometer continuously, using a zero-order hold on the
// most recent baro sample.
//
// Correcting continuously rather than only on baro samples matters here: the
// barometer runs at 20-50 Hz against a 1-4 kHz control loop, so a filter that
// only moves when a baro sample lands produces a staircase, and differentiating
// that staircase produces the velocity spikes that the original altitude hold
// was riding on.
//
// Sign convention (see tests/test_altitude_estimator.cpp): accel.adc is
// specific force in m/s^2, body frame, reading +ACCEL_G on the Z axis when
// level and stationary. Vertical inertial acceleration is therefore the
// world-frame Z component minus one g. Both outputs are positive up.
class AltitudeEstimator
{
public:
  explicit AltitudeEstimator(Model& model);

  void begin();

  // Run one prediction/correction step. Call once per control tick.
  void update();

  // Drop the estimate and re-capture the ground reference.
  void reset();

private:
  float verticalAcceleration() const;

  Model& _model;
  uint32_t _lastUpdateUs;
  uint32_t _lastBaroSample;
  float _reference;          // baro altitude at the reference point [m]
  int32_t _referenceSamples; // counts down while the reference converges
  float _baroHeld;           // last baro height relative to reference [m]
};

}

}
