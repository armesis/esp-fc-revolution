#include "Control/AltController.h"
#include "Utils/Math.hpp"

namespace Espfc {

namespace Control {

namespace {

// A missed tick must not turn into a huge derivative or integration step.
// Same bounds as AltitudeEstimator, for the same reason.
constexpr float DT_MIN = 0.0001f;
constexpr float DT_MAX = 0.02f;

}

AltController::AltController(Model& model)
  : _model(model)
  , _vzSp(0.f)
  , _integral(0.f)
  , _prevVz(0.f)
  , _throttleDelta(0.f)
  , _lastOuterUs(0)
  , _lastUpdateUs(0)
  , _dt(0.001f)
{}

void AltController::init()
{
  _vzSp          = 0.f;
  _integral      = 0.f;
  _prevVz        = 0.f;
  _throttleDelta = 0.f;
  _lastOuterUs   = 0;
  _lastUpdateUs  = 0;
  // Seed only: the first update() replaces this with a measured interval.
  _dt = _model.state.loopTimer.rate > 0u
          ? 1.0f / static_cast<float>(_model.state.loopTimer.rate)
          : 0.001f;
}

void AltController::update(float altTarget)
{
  const auto& baro = _model.state.baro;
  const auto& est = _model.state.altEst;
  const uint32_t now = micros();

  // Measured dt, not the nominal loop period (issue A5). The estimator advances
  // vz over the interval that actually elapsed; dividing that by a nominal
  // period the loop does not really keep makes the D term a ratio of two
  // different clocks. It is not a rounding error — in SITL the mismatch is large
  // enough that D alone drives the output between both authority clamps every
  // tick, and a guided takeoff bangs full-throttle/idle all the way up.
  if(_lastUpdateUs != 0)
  {
    _dt = Utils::clamp((now - _lastUpdateUs) * 0.000001f, DT_MIN, DT_MAX);
  }
  _lastUpdateUs = now;

  // Outer loop: ~10 Hz, altitude error → velocity setpoint
  // Gate on the estimator declaring itself valid and a 100 ms interval.
  if(est.valid && (now - _lastOuterUs) >= 100000u)
  {
    _vzSp = baro.altKp * (altTarget - est.z);
    _vzSp = Utils::clamp(_vzSp, -2.0f, 2.0f);
    _lastOuterUs = now;
  }

  // Inner loop: every tick, velocity error → throttle delta
  const float err   = _vzSp - est.vz;
  const float pTerm = baro.altKpVz * err;

  // D on the *measurement*, not the error. The outer loop steps _vzSp at 10 Hz,
  // and differentiating a step across one 1-4 kHz tick multiplies it by the loop
  // rate: with altKdVz = 0.1 at 1 kHz, a 0.01 m/s setpoint step alone produces a
  // 1.0 throttle command, past the 0.8 authority clamp.
  //
  // Symmetric kicks average out, which is why stick-driven hold looked clean and
  // this went unnoticed. A sustained error makes them one-sided, and a guided
  // takeoff to 4 m then bangs between full and idle at 10 Hz with a mean above
  // hover — the aircraft climbs away from a target it is nominally tracking.
  // Derivative on measurement removes the setpoint term entirely (issue A10).
  const float dTerm = -baro.altKdVz * (est.vz - _prevVz) / _dt;

  // Authority limit, in the pipeline's [-1, +1] throttle units: +/-0.8 spans
  // roughly 10%..90% throttle around centre stick.
  constexpr float AUTHORITY = 0.8f;

  // Anti-windup: freeze the integrator once the output would leave the clamp.
  const float outputPreClamp = pTerm + _integral + dTerm;
  if(fabsf(outputPreClamp) <= AUTHORITY)
  {
    _integral += baro.altKiVz * err * _dt;
  }

  _throttleDelta = Utils::clamp(pTerm + _integral + dTerm, -AUTHORITY, AUTHORITY);
  _prevVz = est.vz;
}

float AltController::getThrottleDelta() const
{
  return _throttleDelta;
}

float AltController::getDt() const
{
  return _dt;
}

}

}
