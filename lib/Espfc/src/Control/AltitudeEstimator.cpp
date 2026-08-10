#include "Control/AltitudeEstimator.h"
#include "Utils/Math.hpp"

namespace Espfc {

namespace Control {

namespace {

// Observer bandwidth. Critically damped: kPos = 2*w, kVel = w^2.
constexpr float OBSERVER_FREQ = 2.0f; // rad/s
constexpr float K_POS = 2.0f * OBSERVER_FREQ;
constexpr float K_VEL = OBSERVER_FREQ * OBSERVER_FREQ;

// Number of baro samples averaged to establish the ground reference.
constexpr int32_t REFERENCE_SAMPLES = 40;

// A missed tick must not turn into a large integration step.
constexpr float DT_MIN = 0.0001f;
constexpr float DT_MAX = 0.02f;

}

AltitudeEstimator::AltitudeEstimator(Model& model)
  : _model(model)
  , _lastUpdateUs(0)
  , _lastBaroSample(0)
  , _reference(0.f)
  , _referenceSamples(REFERENCE_SAMPLES)
  , _baroHeld(0.f)
{}

void AltitudeEstimator::begin()
{
  reset();
}

void AltitudeEstimator::reset()
{
  _lastUpdateUs = 0;
  _lastBaroSample = _model.state.baro.sampleCount;
  _reference = 0.f;
  _referenceSamples = REFERENCE_SAMPLES;
  _baroHeld = 0.f;
  _model.state.altEst.z = 0.f;
  _model.state.altEst.vz = 0.f;
  _model.state.altEst.valid = false;
}

float AltitudeEstimator::verticalAcceleration() const
{
  const VectorFloat accelWorld = _model.state.accel.adc.getRotated(_model.state.attitude.quaternion);
  return accelWorld.z - ACCEL_G;
}

void FAST_CODE_ATTR AltitudeEstimator::update()
{
  if(!_model.state.baro.present) return;

  const uint32_t now = micros();

  // Consume any new barometer sample first, so the correction below works
  // against the freshest height available.
  const uint32_t sample = _model.state.baro.sampleCount;
  if(sample != _lastBaroSample)
  {
    _lastBaroSample = sample;
    const float raw = _model.state.baro.altitudeRaw;

    if(_referenceSamples > 0)
    {
      // Converge the ground reference over the first samples, then start
      // producing output. Same idea as upstream's altitudeBias, but owned by
      // the estimator so it also works when altitude arrives over MAVLink and
      // BaroSensor never runs.
      const float alpha = 1.0f / static_cast<float>(REFERENCE_SAMPLES - _referenceSamples + 1);
      _reference += (raw - _reference) * alpha;
      _referenceSamples--;
      if(_referenceSamples == 0)
      {
        _baroHeld = 0.f;
        _model.state.altEst.z = 0.f;
        _model.state.altEst.vz = 0.f;
        _model.state.altEst.valid = true;
      }
    }
    else
    {
      _baroHeld = raw - _reference;
    }
  }

  if(_lastUpdateUs == 0)
  {
    _lastUpdateUs = now;
    return;
  }

  const float dt = Utils::clamp((now - _lastUpdateUs) * 0.000001f, DT_MIN, DT_MAX);
  _lastUpdateUs = now;

  if(!_model.state.altEst.valid) return;

  const float az = verticalAcceleration();

  float z  = _model.state.altEst.z;
  float vz = _model.state.altEst.vz;

  // Predict.
  z  += vz * dt + 0.5f * az * dt * dt;
  vz += az * dt;

  // Correct toward the held barometer height.
  const float err = _baroHeld - z;
  z  += K_POS * err * dt;
  vz += K_VEL * err * dt;

  _model.state.altEst.z = z;
  _model.state.altEst.vz = vz;
}

}

}
