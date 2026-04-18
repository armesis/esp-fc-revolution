#pragma once

#include "Model.h"

namespace Espfc {

namespace Control {

class AltController
{
public:
  explicit AltController(Model& model);

  // Reset integrator, prevErr, vzSp. Call on arm, enable, or disable.
  void init();

  // Run both control loops. Call every main loop tick from altHoldLoop().
  // altTarget: desired altitude in metres (baro-frame, adjusted by stick).
  void update(float altTarget);

  // Throttle correction output. Range [-0.4, +0.4]. Add to 0.5f for final throttle.
  float getThrottleDelta() const;

  // Inner loop dt = 1 / loopTimer.rate. Used by altHoldLoop() for stick rate integration.
  float getDt() const;

private:
  Model&   _model;
  float    _vzSp;           // current velocity setpoint [m/s]
  float    _integral;       // accumulated I-term
  float    _prevErr;        // previous velocity error for D-term
  float    _throttleDelta;  // last computed throttle correction
  uint32_t _lastOuterUs;    // timestamp of last outer loop execution
  float    _dt;             // 1 / loopTimer.rate, set in init()
};

}

}
