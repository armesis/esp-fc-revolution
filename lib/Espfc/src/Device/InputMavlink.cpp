#include "Device/InputMavlink.h"

namespace Espfc::Device {

InputMavlink::InputMavlink(Model& model): _model(model), _lastFrameCount(0)
{
}

InputStatus InputMavlink::update()
{
  auto& rc = _model.state.mavlink.rc;
  if(!rc.valid)
  {
    return INPUT_IDLE;
  }

  if(rc.frameCount != _lastFrameCount)
  {
    _lastFrameCount = rc.frameCount;
    return INPUT_RECEIVED;
  }

  const uint32_t age = micros() - rc.lastUpdate;
  if(age > RX_TIMEOUT_US)
  {
    return INPUT_LOST;
  }

  return INPUT_IDLE;
}

uint16_t InputMavlink::get(uint8_t channel) const
{
  if(channel >= 18) return 1500;
  const uint16_t value = _model.state.mavlink.rc.channels[channel];
  if(value == 0)
  {
    if(channel == AXIS_THRUST || channel >= AXIS_AUX_1) return 1000;
    return 1500;
  }
  return value;
}

void InputMavlink::get(uint16_t * data, size_t len) const
{
  for(size_t i = 0; i < len; i++)
  {
    data[i] = get(i);
  }
}

size_t InputMavlink::getChannelCount() const
{
  const auto& rc = _model.state.mavlink.rc;
  const size_t n = rc.channelCount > 0 ? (size_t)rc.channelCount : INPUT_CHANNELS;
  return n < INPUT_CHANNELS ? n : INPUT_CHANNELS;
}

bool InputMavlink::needAverage() const
{
  return false;
}

}
