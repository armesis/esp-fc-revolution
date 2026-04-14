#ifndef _ESPFC_DEVICE_INPUT_MAVLINK_H_
#define _ESPFC_DEVICE_INPUT_MAVLINK_H_

#include "Device/InputDevice.h"
#include "Model.h"

namespace Espfc::Device {

class InputMavlink: public InputDevice
{
public:
  explicit InputMavlink(Model& model);

  InputStatus update() override;
  uint16_t get(uint8_t channel) const override;
  void get(uint16_t * data, size_t len) const override;
  size_t getChannelCount() const override;
  bool needAverage() const override;

private:
  Model& _model;
  uint32_t _lastFrameCount;

  static constexpr uint32_t RX_TIMEOUT_US = 300000;
};

}

#endif
