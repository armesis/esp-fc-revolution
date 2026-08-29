#pragma once

#include "Model.h"

namespace Espfc {

namespace Control {

class AltController
{
public:
  explicit AltController(Model& model);

  // Reset integrator, D-term history, vzSp. Call on arm, enable, or disable.
  void init();

  // Run both control loops. Call every main loop tick from altHoldLoop().
  // altTarget: desired altitude in metres (baro-frame, adjusted by stick).
  void update(float altTarget);

  // Throttle command, in the pipeline's [-1, +1] units (centre stick is 0,
  // idle -1, full +1). Clamped to +/-0.8. Written straight to
  // setpoint.rate[AXIS_THRUST] — there is no baseline to add.
  float getThrottleDelta() const;

  // Measured interval between the last two update() calls, seeded from the loop
  // rate. Used by altHoldLoop() for stick rate integration.
  float getDt() const;

private:
  Model&   _model;
  float    _vzSp;           // current velocity setpoint [m/s]
  float    _integral;       // accumulated I-term
  float    _prevVz;         // previous velocity measurement for the D-term
  float    _throttleDelta;  // last computed throttle correction
  uint32_t _lastOuterUs;    // timestamp of last outer loop execution
  uint32_t _lastUpdateUs;   // timestamp of last update(), for measured dt
  float    _dt;             // 1 / loopTimer.rate, set in init()
};

}

}
