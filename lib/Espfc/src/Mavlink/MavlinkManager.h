#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "Device/SerialDevice.h"
#include "Mavlink/MavlinkCodec.h"
#include "Mavlink/MavlinkParser.h"
#include "Model.h"

namespace Espfc::Mavlink {

class MavlinkManager
{
public:
  explicit MavlinkManager(Model& model);

  void begin();

  int process(size_t portIndex, Device::SerialDevice& stream);

private:
  struct ChannelState
  {
    Parser parser;
    uint8_t txSequence = 0;
    bool pendingAck = false;
    CommandAckMessage ack;
    bool pendingParamValue = false;
    ParamValueMessage paramValue;
    bool paramStreamActive = false;
    uint16_t paramStreamIndex = 0;
    uint32_t lastParamValueUs = 0;
  };

  void handleFrame(size_t portIndex, const Frame& frame);

  void handleHilSensor(const HilSensorMessage& msg);

  void handleParamRequestList(size_t portIndex, const ParamRequestListMessage& msg);

  void handleParamRequestRead(size_t portIndex, const ParamRequestReadMessage& msg);

  void handleParamSet(size_t portIndex, const ParamSetMessage& msg);

  void handleRcChannels(const RcChannelsMessage& msg);

  void handleManualControl(const ManualControlMessage& msg);

  void handleCommandInt(size_t portIndex, const Frame& frame, const CommandIntMessage& msg);

  void handleCommandLong(size_t portIndex, const Frame& frame, const CommandLongMessage& msg);

  uint8_t handleTakeoffCommand(float targetRelativeAltitudeM, int32_t& resultParam2);

  void updateTakeoff();

  // abortAltHold: also drop altitude hold. False when a pilot takes the sticks —
  // they should keep height hold, they are only taking over guidance.
  void stopTakeoff(bool abortAltHold = true);

  bool buildParamValueByIndex(uint16_t index, ParamValueMessage& out) const;

  bool findParamIndexById(const char paramId[16], uint16_t& index) const;

  void queueParamValue(size_t portIndex, uint16_t index);

  void publish(size_t portIndex, Device::SerialDevice& stream);

  float outputToMavlinkControl(size_t outputIndex) const;

  Model& _model;
  std::array<ChannelState, SERIAL_UART_COUNT> _channels;

  static constexpr uint32_t HEARTBEAT_INTERVAL_DEFAULT_US = 1000000;
  static constexpr uint32_t SYS_STATUS_INTERVAL_DEFAULT_US = 500000;
  static constexpr uint32_t ATTITUDE_INTERVAL_DEFAULT_US = 20000;
  static constexpr uint32_t ACTUATOR_INTERVAL_DEFAULT_US = 4000;
  static constexpr uint32_t PARAM_VALUE_INTERVAL_US = 10000;
  static constexpr uint32_t BARO_TELEMETRY_INTERVAL_US = 100000; // 10 Hz
  static constexpr uint32_t PID_TELEMETRY_INTERVAL_US = 20000; // 50 Hz
  static constexpr uint32_t RC_TIMEOUT_US = 300000;
  static constexpr uint32_t HIL_TIMEOUT_US = 300000;
  static constexpr float TAKEOFF_DEFAULT_ALTITUDE_M = 1.5f;
  static constexpr float TAKEOFF_MIN_ALTITUDE_M = 0.5f;
  static constexpr float TAKEOFF_MAX_ALTITUDE_M = 20.0f;
  static constexpr float TAKEOFF_ALT_TOLERANCE_M = 0.15f;
  // How long the error must stay inside tolerance before takeoff is "reached".
  static constexpr uint32_t TAKEOFF_SETTLE_US = 1000000;
};

}
