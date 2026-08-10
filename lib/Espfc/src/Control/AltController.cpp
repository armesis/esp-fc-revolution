#include "Control/AltController.h"
#include "Utils/Math.hpp"

namespace Espfc {

namespace Control {

AltController::AltController(Model& model)
  : _model(model)
  , _vzSp(0.f)
  , _integral(0.f)
  , _prevErr(0.f)
  , _throttleDelta(0.f)
  , _lastOuterUs(0)
  , _dt(0.001f)
{}

void AltController::init()
{
  _vzSp          = 0.f;
  _integral      = 0.f;
  _prevErr       = 0.f;
  _throttleDelta = 0.f;
  _lastOuterUs   = 0;
  _dt = _model.state.loopTimer.rate > 0u
          ? 1.0f / static_cast<float>(_model.state.loopTimer.rate)
          : 0.001f;
}

void AltController::update(float altTarget)
{
  const auto& baro = _model.state.baro;
  const auto& est = _model.state.altEst;
  const uint32_t now = micros();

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
  const float dTerm = baro.altKdVz * (err - _prevErr) / _dt;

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
  _prevErr = err;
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
