#include "Mavlink/MavlinkManager.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace Espfc::Mavlink {

namespace {

constexpr size_t PARAM_COUNT = 18;

const char * paramNameByIndex(uint16_t index)
{
  switch(index)
  {
    case 0: return "SYSID_THISMAV";
    case 1: return "MAV_HB_INT_US";
    case 2: return "MAV_SYS_INT_US";
    case 3: return "MAV_ATT_INT_US";
    case 4: return "MAV_ACT_INT_US";
    case 5: return "FC_R_P";
    case 6: return "FC_R_I";
    case 7: return "FC_R_D";
    case 8: return "FC_P_P";
    case 9: return "FC_P_I";
    case 10: return "FC_P_D";
    case 11: return "FC_Y_P";
    case 12: return "FC_Y_I";
    case 13: return "FC_Y_D";
    case 14: return "FC_ALT_P";
    case 15: return "FC_ALT_I";
    case 16: return "FC_ALT_D";
    case 17: return "FC_ALT_EN";
    default: return nullptr;
  }
}

}

MavlinkManager::MavlinkManager(Model& model): _model(model)
{
}

void MavlinkManager::begin()
{
  _model.state.mavlink.heartbeatIntervalUs = HEARTBEAT_INTERVAL_DEFAULT_US;
  _model.state.mavlink.sysStatusIntervalUs = SYS_STATUS_INTERVAL_DEFAULT_US;
  _model.state.mavlink.attitudeIntervalUs = ATTITUDE_INTERVAL_DEFAULT_US;
  _model.state.mavlink.actuatorIntervalUs = ACTUATOR_INTERVAL_DEFAULT_US;
  _model.state.mavlink.lastHeartbeatUs = 0;
  _model.state.mavlink.lastSysStatusUs = 0;
  _model.state.mavlink.lastAttitudeUs = 0;
  _model.state.mavlink.lastActuatorUs = 0;
  _model.state.mavlink.lastBaroTelemetryUs = 0;
  // Initialize the shared IIR filter at HIL nominal rate (250 Hz).
  // BaroSensor::begin() will re-initialize it at the real rate if hardware is present.
  _model.state.baro.altitudeIirFilter.begin(FilterConfig(FILTER_PT1, 2), 250);
  _model.state.mavlink.receivedFrames = 0;
  _model.state.mavlink.commandArmSwitch = false;
  _model.state.mavlink.rc.valid = false;
  _model.state.mavlink.rc.fresh = false;
  _model.state.mavlink.hilSensor.valid = false;
  _model.state.mavlink.hilSensor.fresh = false;
  _model.state.mavlink.takeoff.active = false;
  _model.state.mavlink.takeoff.baseAltitude = 0.f;
  _model.state.mavlink.takeoff.targetAltitude = 0.f;
  _model.state.mavlink.takeoff.targetRelative = 0.f;
  _model.state.mavlink.takeoff.lastError = 0.f;
  _model.state.mavlink.takeoff.integralError = 0.f;
  _model.state.mavlink.takeoff.startUs = 0;
  _model.state.mavlink.takeoff.lastControlUs = 0;
  _model.state.mavlink.takeoff.throttleUs = 1000;

  for(auto& ch: _channels)
  {
    ch.parser.reset();
    ch.pendingAck = false;
    ch.pendingParamValue = false;
    ch.paramStreamActive = false;
    ch.paramStreamIndex = 0;
    ch.lastParamValueUs = 0;
  }
}

int MavlinkManager::process(size_t portIndex, Device::SerialDevice& stream)
{
  uint8_t buff[128];
  size_t available = stream.available();
  while(available > 0)
  {
    const size_t readLen = std::min(available, sizeof(buff));
    const size_t got = stream.readMany(buff, readLen);
    for(size_t i = 0; i < got; i++)
    {
      Frame frame;
      if(_channels[portIndex].parser.parse(buff[i], frame))
      {
        handleFrame(portIndex, frame);
      }
    }
    available = stream.available();
  }

  const uint32_t now = micros();
  if(_model.state.mavlink.hilSensor.valid && (now - _model.state.mavlink.hilSensor.lastUpdate) > HIL_TIMEOUT_US)
  {
    _model.state.mavlink.hilSensor.valid = false;
    _model.state.mavlink.hilSensor.fresh = false;
  }
  if(_model.state.mavlink.rc.valid && (now - _model.state.mavlink.rc.lastUpdate) > RC_TIMEOUT_US)
  {
    _model.state.mavlink.rc.fresh = false;
  }

  updateTakeoffControl();
  publish(portIndex, stream);
  return 1;
}

void MavlinkManager::handleFrame(size_t portIndex, const Frame& frame)
{
  _model.state.mavlink.receivedFrames++;
  _model.state.mavlink.lastSourceSysid = frame.sysid;
  _model.state.mavlink.lastSourceCompid = frame.compid;

  ParamRequestListMessage paramRequestList;
  if(decodeParamRequestList(frame, paramRequestList))
  {
    handleParamRequestList(portIndex, paramRequestList);
    return;
  }

  ParamRequestReadMessage paramRequestRead;
  if(decodeParamRequestRead(frame, paramRequestRead))
  {
    handleParamRequestRead(portIndex, paramRequestRead);
    return;
  }

  ParamSetMessage paramSet;
  if(decodeParamSet(frame, paramSet))
  {
    handleParamSet(portIndex, paramSet);
    return;
  }

  HilSensorMessage hilSensor;
  if(decodeHilSensor(frame, hilSensor))
  {
    handleHilSensor(hilSensor);
    return;
  }

  RcChannelsMessage rcChannels;
  if(decodeRcChannels(frame, rcChannels))
  {
    handleRcChannels(rcChannels);
    return;
  }

  ManualControlMessage manualControl;
  if(decodeManualControl(frame, manualControl))
  {
    handleManualControl(manualControl);
    return;
  }

  CommandLongMessage commandLong;
  if(decodeCommandLong(frame, commandLong))
  {
    handleCommandLong(portIndex, frame, commandLong);
    return;
  }

  CommandIntMessage commandInt;
  if(decodeCommandInt(frame, commandInt))
  {
    handleCommandInt(portIndex, frame, commandInt);
    return;
  }
}

void MavlinkManager::handleParamRequestList(size_t portIndex, const ParamRequestListMessage& msg)
{
  if(msg.targetSystem != 0 && msg.targetSystem != _model.state.mavlink.sysid) return;
  if(msg.targetComponent != 0 && msg.targetComponent != _model.state.mavlink.compid) return;

  auto& ch = _channels[portIndex];
  ch.paramStreamActive = true;
  ch.paramStreamIndex = 0;
}

void MavlinkManager::handleParamRequestRead(size_t portIndex, const ParamRequestReadMessage& msg)
{
  if(msg.targetSystem != 0 && msg.targetSystem != _model.state.mavlink.sysid) return;
  if(msg.targetComponent != 0 && msg.targetComponent != _model.state.mavlink.compid) return;

  if(msg.paramIndex >= 0)
  {
    queueParamValue(portIndex, static_cast<uint16_t>(msg.paramIndex));
    return;
  }

  uint16_t index = 0;
  if(findParamIndexById(msg.paramId, index))
  {
    queueParamValue(portIndex, index);
  }
}

void MavlinkManager::handleParamSet(size_t portIndex, const ParamSetMessage& msg)
{
  if(msg.targetSystem != 0 && msg.targetSystem != _model.state.mavlink.sysid) return;
  if(msg.targetComponent != 0 && msg.targetComponent != _model.state.mavlink.compid) return;
  if(msg.paramType != MAV_PARAM_TYPE_REAL32) return;

  uint16_t index = 0;
  if(!findParamIndexById(msg.paramId, index)) return;

  switch(index)
  {
    case 0:
      _model.state.mavlink.sysid = static_cast<uint8_t>(Utils::clamp(lrintf(msg.paramValue), 1l, 255l));
      break;
    case 1:
      _model.state.mavlink.heartbeatIntervalUs = Utils::clamp(static_cast<uint32_t>(std::max(msg.paramValue, 0.f)), 0u, 2000000u);
      break;
    case 2:
      _model.state.mavlink.sysStatusIntervalUs = Utils::clamp(static_cast<uint32_t>(std::max(msg.paramValue, 0.f)), 0u, 2000000u);
      break;
    case 3:
      _model.state.mavlink.attitudeIntervalUs = Utils::clamp(static_cast<uint32_t>(std::max(msg.paramValue, 0.f)), 0u, 2000000u);
      break;
    case 4:
      _model.state.mavlink.actuatorIntervalUs = Utils::clamp(static_cast<uint32_t>(std::max(msg.paramValue, 0.f)), 0u, 2000000u);
      break;
    case 5:
      _model.config.pid[FC_PID_ROLL].P = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      break;
    case 6:
      _model.config.pid[FC_PID_ROLL].I = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      break;
    case 7:
      _model.config.pid[FC_PID_ROLL].D = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      break;
    case 8:
      _model.config.pid[FC_PID_PITCH].P = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      break;
    case 9:
      _model.config.pid[FC_PID_PITCH].I = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      break;
    case 10:
      _model.config.pid[FC_PID_PITCH].D = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      break;
    case 11:
      _model.config.pid[FC_PID_YAW].P = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      break;
    case 12:
      _model.config.pid[FC_PID_YAW].I = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      break;
    case 13:
      _model.config.pid[FC_PID_YAW].D = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      break;
    case 14:
      _model.config.pid[FC_PID_ALT].P = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      _model.state.outerPid[AXIS_THRUST].Kp = (float)_model.config.pid[FC_PID_ALT].P * ALT_PTERM_SCALE;
      break;
    case 15:
      _model.config.pid[FC_PID_ALT].I = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      _model.state.outerPid[AXIS_THRUST].Ki = (float)_model.config.pid[FC_PID_ALT].I * ALT_ITERM_SCALE;
      break;
    case 16:
      _model.config.pid[FC_PID_ALT].D = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      _model.state.outerPid[AXIS_THRUST].Kd = (float)_model.config.pid[FC_PID_ALT].D * ALT_DTERM_SCALE;
      break;
    case 17:
      _model.state.baro.altHoldEnabled = (msg.paramValue >= 0.5f);
      break;
    default:
      return;
  }

  queueParamValue(portIndex, index);
}

void MavlinkManager::handleHilSensor(const HilSensorMessage& msg)
{
  auto& hil = _model.state.mavlink.hilSensor;
  hil.valid = true;
  hil.fresh = true;
  hil.timeUsec = msg.timeUsec;
  hil.lastUpdate = micros();
  hil.frameCount++;
  hil.id = msg.id;
  hil.fieldsUpdated = msg.fieldsUpdated;
  hil.accel = VectorFloat(msg.xacc, msg.yacc, msg.zacc);
  hil.gyro = VectorFloat(msg.xgyro, msg.ygyro, msg.zgyro);
  hil.mag = VectorFloat(msg.xmag, msg.ymag, msg.zmag);
  hil.absPressure = msg.absPressure;
  hil.diffPressure = msg.diffPressure;
  hil.pressureAlt = msg.pressureAlt;
  hil.temperature = msg.temperature;

  _model.state.baro.pressureRaw = msg.absPressure;
  _model.state.baro.pressure = msg.absPressure;
  _model.state.baro.temperatureRaw = msg.temperature;
  _model.state.baro.temperature = msg.temperature;
  _model.state.baro.altitudeRaw = msg.pressureAlt;
  _model.state.baro.altitude = msg.pressureAlt;
  _model.state.baro.altitudeFiltered = _model.state.baro.altitudeIirFilter.update(msg.pressureAlt);
  _model.state.baro.present = true;
}

void MavlinkManager::handleRcChannels(const RcChannelsMessage& msg)
{
  auto& rc = _model.state.mavlink.rc;
  rc.valid = true;
  rc.fresh = true;
  rc.lastUpdate = micros();
  rc.frameCount++;
  rc.channelCount = std::min<size_t>(msg.chanCount, 18);
  rc.rssi = msg.rssi;
  for(size_t i = 0; i < 18; i++)
  {
    rc.channels[i] = msg.channels[i];
  }
}

void MavlinkManager::handleManualControl(const ManualControlMessage& msg)
{
  if(msg.target != 0 && msg.target != _model.state.mavlink.sysid) return;

  auto mapSignedAxis = [](int16_t value) -> uint16_t {
    const int32_t clamped = std::clamp<int32_t>(value, -1000, 1000);
    return static_cast<uint16_t>(1500 + (clamped / 2));
  };
  auto mapThrottle = [](int16_t value) -> uint16_t {
    const int32_t clamped = std::clamp<int32_t>(value, 0, 1000);
    return static_cast<uint16_t>(1000 + clamped);
  };

  auto& rc = _model.state.mavlink.rc;
  rc.valid = true;
  rc.fresh = true;
  rc.lastUpdate = micros();
  rc.frameCount++;
  rc.channelCount = std::max<uint8_t>(rc.channelCount, 5);
  // Write to the position that Input.cpp will READ from after applying input.channel[i].map.
  // Without this, the AETR swap (map[YAW=2]=3, map[THRUST=3]=2) would re-swap the values.
  rc.channels[_model.config.input.channel[AXIS_ROLL].map]   = mapSignedAxis(msg.x);
  rc.channels[_model.config.input.channel[AXIS_PITCH].map]  = mapSignedAxis(msg.y);
  rc.channels[_model.config.input.channel[AXIS_THRUST].map] = mapThrottle(msg.z);
  rc.channels[_model.config.input.channel[AXIS_YAW].map]    = mapSignedAxis(msg.r);

  // Manual stick input should take control over scripted takeoff behavior.
  const int16_t absX = msg.x < 0 ? -msg.x : msg.x;
  const int16_t absY = msg.y < 0 ? -msg.y : msg.y;
  const int16_t absR = msg.r < 0 ? -msg.r : msg.r;
  if(_model.state.mavlink.takeoff.active &&
    (absX > 120 || absY > 120 || absR > 120 || msg.z > 700))
  {
    stopTakeoffControl();
  }
}

void MavlinkManager::handleCommandInt(size_t portIndex, const Frame& frame, const CommandIntMessage& msg)
{
  CommandLongMessage cmd;
  cmd.param1 = msg.param1;
  cmd.param2 = msg.param2;
  cmd.param3 = msg.param3;
  cmd.param4 = msg.param4;
  cmd.param5 = static_cast<float>(msg.x);
  cmd.param6 = static_cast<float>(msg.y);
  cmd.param7 = msg.z;
  cmd.command = msg.command;
  cmd.targetSystem = msg.targetSystem;
  cmd.targetComponent = msg.targetComponent;
  cmd.confirmation = 0;
  handleCommandLong(portIndex, frame, cmd);
}

uint8_t MavlinkManager::handleTakeoffCommand(float targetRelativeAltitudeM, int32_t& resultParam2)
{
  resultParam2 = 0;
  if(!_model.state.mavlink.hilMode) return MAV_RESULT_UNSUPPORTED;
  if(!_model.state.mavlink.hilSensor.valid) return MAV_RESULT_TEMPORARILY_REJECTED;

  if(!std::isfinite(targetRelativeAltitudeM) || targetRelativeAltitudeM <= 0.f)
  {
    targetRelativeAltitudeM = TAKEOFF_DEFAULT_ALTITUDE_M;
  }
  targetRelativeAltitudeM = std::clamp(targetRelativeAltitudeM, TAKEOFF_MIN_ALTITUDE_M, TAKEOFF_MAX_ALTITUDE_M);

  uint32_t blocking = _model.state.mode.armingDisabledFlags;
  const uint32_t bypassMask =
    ARMING_DISABLED_FAILSAFE |
    ARMING_DISABLED_RX_FAILSAFE |
    ARMING_DISABLED_THROTTLE |
    ARMING_DISABLED_BOXFAILSAFE |
    ARMING_DISABLED_ARM_SWITCH;
  blocking &= ~bypassMask;
  if(blocking != 0)
  {
    resultParam2 = static_cast<int32_t>(blocking);
    return MAV_RESULT_DENIED;
  }

  _model.state.mavlink.commandArmSwitch = true;

  auto& takeoff = _model.state.mavlink.takeoff;
  takeoff.active = true;
  takeoff.baseAltitude = _model.state.baro.altitude;
  takeoff.targetRelative = targetRelativeAltitudeM;
  takeoff.targetAltitude = takeoff.baseAltitude + targetRelativeAltitudeM;
  takeoff.lastError = takeoff.targetAltitude - _model.state.baro.altitude;
  takeoff.integralError = 0.f;
  takeoff.startUs = micros();
  takeoff.lastControlUs = 0;
  takeoff.throttleUs = static_cast<uint16_t>(
    std::clamp(
      lrintf(std::max<float>(TAKEOFF_HOVER_THRUST_US, static_cast<float>(_model.config.output.minThrottle + 200))),
      1000l,
      2000l));

  return MAV_RESULT_ACCEPTED;
}

void MavlinkManager::stopTakeoffControl()
{
  auto& takeoff = _model.state.mavlink.takeoff;
  takeoff.active = false;
  takeoff.lastControlUs = 0;
  takeoff.lastError = 0.f;
  takeoff.integralError = 0.f;
}

void MavlinkManager::updateTakeoffControl()
{
  auto& takeoff = _model.state.mavlink.takeoff;
  if(!takeoff.active) return;
  if(!_model.state.mavlink.hilMode)
  {
    stopTakeoffControl();
    return;
  }
  if(!_model.state.mavlink.commandArmSwitch)
  {
    stopTakeoffControl();
    return;
  }
  if(!_model.state.mavlink.hilSensor.valid)
  {
    return;
  }

  const uint32_t now = micros();
  if(takeoff.lastControlUs != 0 && (now - takeoff.lastControlUs) < TAKEOFF_CONTROL_INTERVAL_US)
  {
    return;
  }

  const float dt = takeoff.lastControlUs == 0 ?
    (TAKEOFF_CONTROL_INTERVAL_US * 0.000001f) :
    std::max((now - takeoff.lastControlUs) * 0.000001f, 0.001f);
  const float currentAltitude = _model.state.baro.altitude;
  const float error = takeoff.targetAltitude - currentAltitude;
  const float errorRate = (error - takeoff.lastError) / dt;

  const float minThrottleUs = std::max<float>(_model.config.output.minThrottle + 120, 1200.f);
  const float maxThrottleUs = std::min<float>(_model.config.output.maxThrottle - 120, 1850.f);
  const float hoverThrottleUs = std::max<float>(TAKEOFF_HOVER_THRUST_US, minThrottleUs + 120.f);

  // PI+D hold around target altitude. Integral term trims hover-throttle mismatch.
  const float pGain = std::fabs(error) < TAKEOFF_ALT_TOLERANCE_M ?
    (TAKEOFF_P_GAIN_US_PER_M * 0.45f) :
    TAKEOFF_P_GAIN_US_PER_M;

  const float proposedIntegral = takeoff.integralError + (error * dt);
  const float boundedIntegral = std::clamp(proposedIntegral, -8.f, 8.f);
  const float boundedITerm = std::clamp(
    TAKEOFF_I_GAIN_US_PER_M_S * boundedIntegral,
    -TAKEOFF_I_MAX_US,
    TAKEOFF_I_MAX_US);

  const float throttleUnclamped =
    hoverThrottleUs +
    (pGain * error) +
    (TAKEOFF_D_GAIN_US_PER_MS * errorRate) +
    boundedITerm;

  float throttleUs = std::clamp(throttleUnclamped, minThrottleUs, maxThrottleUs);

  // Anti-windup: do not integrate further into saturation.
  const bool saturatedHigh = throttleUnclamped > maxThrottleUs;
  const bool saturatedLow = throttleUnclamped < minThrottleUs;
  if((saturatedHigh && error <= 0.f) || (saturatedLow && error >= 0.f) || (!saturatedHigh && !saturatedLow))
  {
    takeoff.integralError = boundedIntegral;
  }

  takeoff.throttleUs = static_cast<uint16_t>(lrintf(throttleUs));
  takeoff.lastError = error;
  takeoff.lastControlUs = now;

  auto& rc = _model.state.mavlink.rc;
  rc.valid = true;
  rc.fresh = true;
  rc.lastUpdate = now;
  rc.frameCount++;
  rc.channelCount = std::max<uint8_t>(rc.channelCount, 5);
  rc.channels[AXIS_ROLL] = 1500;
  rc.channels[AXIS_PITCH] = 1500;
  rc.channels[AXIS_THRUST] = takeoff.throttleUs;
  rc.channels[AXIS_YAW] = 1500;
  rc.channels[AXIS_AUX_1] = 1800; // arm + angle + airmode in SITL default mapping
}

void MavlinkManager::handleCommandLong(size_t portIndex, const Frame& frame, const CommandLongMessage& msg)
{
  if(msg.targetSystem != 0 && msg.targetSystem != _model.state.mavlink.sysid) return;
  if(msg.targetComponent != 0 && msg.targetComponent != _model.state.mavlink.compid) return;

  auto queueAck = [&](uint8_t result, int32_t resultParam2 = 0) {
    auto& ch = _channels[portIndex];
    ch.pendingAck = true;
    ch.ack.command = msg.command;
    ch.ack.result = result;
    ch.ack.progress = 0;
    ch.ack.resultParam2 = resultParam2;
    ch.ack.targetSystem = frame.sysid;
    ch.ack.targetComponent = frame.compid;
  };

  if(msg.command == MAV_CMD_SET_MESSAGE_INTERVAL)
  {
    const uint32_t messageId = static_cast<uint32_t>(msg.param1);
    const int32_t intervalUs = static_cast<int32_t>(msg.param2);

    auto sanitizeInterval = [](int32_t interval, uint32_t defaultValue) {
      if(interval < 0) return static_cast<uint32_t>(0);
      if(interval == 0) return defaultValue;
      return static_cast<uint32_t>(interval);
    };

    if(messageId == MSG_HIL_ACTUATOR_CONTROLS)
    {
      _model.state.mavlink.actuatorIntervalUs = sanitizeInterval(intervalUs, ACTUATOR_INTERVAL_DEFAULT_US);
      queueAck(MAV_RESULT_ACCEPTED);
      return;
    }
    if(messageId == MSG_HEARTBEAT)
    {
      _model.state.mavlink.heartbeatIntervalUs = sanitizeInterval(intervalUs, HEARTBEAT_INTERVAL_DEFAULT_US);
      queueAck(MAV_RESULT_ACCEPTED);
      return;
    }
    if(messageId == MSG_SYS_STATUS)
    {
      _model.state.mavlink.sysStatusIntervalUs = sanitizeInterval(intervalUs, SYS_STATUS_INTERVAL_DEFAULT_US);
      queueAck(MAV_RESULT_ACCEPTED);
      return;
    }
    if(messageId == MSG_ATTITUDE)
    {
      _model.state.mavlink.attitudeIntervalUs = sanitizeInterval(intervalUs, ATTITUDE_INTERVAL_DEFAULT_US);
      queueAck(MAV_RESULT_ACCEPTED);
      return;
    }

    queueAck(MAV_RESULT_UNSUPPORTED);
    return;
  }

  if(msg.command == MAV_CMD_NAV_TAKEOFF)
  {
    int32_t resultParam2 = 0;
    const uint8_t result = handleTakeoffCommand(msg.param7, resultParam2);
    queueAck(result, resultParam2);
    return;
  }

  if(msg.command == MAV_CMD_COMPONENT_ARM_DISARM)
  {
    const bool arm = msg.param1 > 0.5f;
    const bool force = static_cast<uint16_t>(msg.param2) == MAV_ARM_AUTHORIZATION_FORCE;

    if(arm)
    {
      uint32_t blocking = _model.state.mode.armingDisabledFlags;
      if(_model.state.mavlink.hilMode)
      {
        // For SITL/HIL GCS arming, ignore RC/failsafe/throttle switch-only blockers.
        const uint32_t bypassMask =
          ARMING_DISABLED_FAILSAFE |
          ARMING_DISABLED_RX_FAILSAFE |
          ARMING_DISABLED_THROTTLE |
          ARMING_DISABLED_BOXFAILSAFE |
          ARMING_DISABLED_ARM_SWITCH;
        blocking &= ~bypassMask;
      }
      const bool canArm = blocking == 0;

      if(canArm || force)
      {
        _model.state.mavlink.commandArmSwitch = true;
        queueAck(MAV_RESULT_ACCEPTED);
      }
      else
      {
        // Return remaining arming blockers to aid GCS-side diagnostics.
        queueAck(MAV_RESULT_DENIED, static_cast<int32_t>(blocking));
      }
      return;
    }

    _model.state.mavlink.commandArmSwitch = false;
    stopTakeoffControl();
    if(_model.isModeActive(MODE_ARMED))
    {
      _model.disarm(DISARM_REASON_SWITCH);
    }
    queueAck(MAV_RESULT_ACCEPTED);
    return;
  }

  queueAck(MAV_RESULT_UNSUPPORTED);
}

bool MavlinkManager::buildParamValueByIndex(uint16_t index, ParamValueMessage& out) const
{
  if(index >= PARAM_COUNT) return false;

  const char * name = paramNameByIndex(index);
  if(!name) return false;

  out.paramCount = PARAM_COUNT;
  out.paramIndex = index;
  out.paramType = MAV_PARAM_TYPE_REAL32;
  std::memset(out.paramId, 0, sizeof(out.paramId));
  std::strncpy(out.paramId, name, sizeof(out.paramId));

  switch(index)
  {
    case 0:
      out.paramValue = static_cast<float>(_model.state.mavlink.sysid);
      return true;
    case 1:
      out.paramValue = static_cast<float>(_model.state.mavlink.heartbeatIntervalUs);
      return true;
    case 2:
      out.paramValue = static_cast<float>(_model.state.mavlink.sysStatusIntervalUs);
      return true;
    case 3:
      out.paramValue = static_cast<float>(_model.state.mavlink.attitudeIntervalUs);
      return true;
    case 4:
      out.paramValue = static_cast<float>(_model.state.mavlink.actuatorIntervalUs);
      return true;
    case 5:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ROLL].P);
      return true;
    case 6:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ROLL].I);
      return true;
    case 7:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ROLL].D);
      return true;
    case 8:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_PITCH].P);
      return true;
    case 9:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_PITCH].I);
      return true;
    case 10:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_PITCH].D);
      return true;
    case 11:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_YAW].P);
      return true;
    case 12:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_YAW].I);
      return true;
    case 13:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_YAW].D);
      return true;
    case 14:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ALT].P);
      return true;
    case 15:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ALT].I);
      return true;
    case 16:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ALT].D);
      return true;
    case 17:
      out.paramValue = _model.state.baro.altHoldEnabled ? 1.f : 0.f;
      return true;
    default:
      return false;
  }
}

bool MavlinkManager::findParamIndexById(const char paramId[16], uint16_t& index) const
{
  size_t inLen = 16;
  while(inLen > 0 && (paramId[inLen - 1] == '\0' || paramId[inLen - 1] == ' '))
  {
    inLen--;
  }

  for(uint16_t i = 0; i < PARAM_COUNT; i++)
  {
    const char * name = paramNameByIndex(i);
    if(!name) continue;
    const size_t nameLen = std::min<size_t>(16, std::strlen(name));
    if(nameLen != inLen) continue;
    if(std::memcmp(paramId, name, nameLen) == 0)
    {
      index = i;
      return true;
    }
  }

  return false;
}

void MavlinkManager::queueParamValue(size_t portIndex, uint16_t index)
{
  ParamValueMessage msg;
  if(!buildParamValueByIndex(index, msg)) return;
  auto& ch = _channels[portIndex];
  ch.pendingParamValue = true;
  ch.paramValue = msg;
}

void MavlinkManager::publish(size_t portIndex, Device::SerialDevice& stream)
{
  if(!_model.state.mavlink.enabled) return;

  uint8_t frame[300] = {0};
  uint32_t now = micros();

  auto& ch = _channels[portIndex];
  if(ch.pendingAck)
  {
    const size_t frameLen = encodeCommandAck(ch.ack, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0)
    {
      stream.write(frame, frameLen);
    }
    ch.pendingAck = false;
  }

  if(_model.state.mavlink.heartbeatIntervalUs > 0 &&
    (now - _model.state.mavlink.lastHeartbeatUs) >= _model.state.mavlink.heartbeatIntervalUs)
  {
    HeartbeatMessage heartbeat;
    heartbeat.autopilot = MAV_AUTOPILOT_PX4;
    heartbeat.customMode = _model.isModeActive(MODE_ARMED) ?
      (_model.state.mavlink.takeoff.active ? PX4_CUSTOM_MODE_AUTO_TAKEOFF : PX4_CUSTOM_MODE_AUTO_LOITER) :
      PX4_CUSTOM_MODE_AUTO_READY;
    heartbeat.baseMode =
      MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
      MAV_MODE_FLAG_GUIDED_ENABLED |
      MAV_MODE_FLAG_STABILIZE_ENABLED |
      MAV_MODE_FLAG_MANUAL_INPUT_ENABLED |
      (_model.isModeActive(MODE_ARMED) ? MAV_MODE_FLAG_SAFETY_ARMED : 0);
    heartbeat.systemStatus = _model.isModeActive(MODE_ARMED) ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY;
    const size_t frameLen = encodeHeartbeat(heartbeat, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0)
    {
      stream.write(frame, frameLen);
      _model.state.mavlink.lastHeartbeatUs = now;
    }
  }

  if(_model.state.mavlink.sysStatusIntervalUs > 0 &&
    (now - _model.state.mavlink.lastSysStatusUs) >= _model.state.mavlink.sysStatusIntervalUs)
  {
    SysStatusMessage status;
    uint32_t sensors = 0;
    if(_model.state.gyro.present) sensors |= MAV_SYS_STATUS_SENSOR_3D_GYRO;
    if(_model.state.accel.present) sensors |= MAV_SYS_STATUS_SENSOR_3D_ACCEL;
    if(_model.state.mag.present) sensors |= MAV_SYS_STATUS_SENSOR_3D_MAG;
    if(_model.state.baro.present) sensors |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
    if(_model.state.gps.present) sensors |= MAV_SYS_STATUS_SENSOR_GPS;
    status.sensorsPresent = sensors;
    status.sensorsEnabled = sensors;
    status.sensorsHealth = sensors;

    if(_model.state.battery.voltage > 0.f)
    {
      status.voltageBattery = static_cast<uint16_t>(Utils::clamp(static_cast<long>(_model.state.battery.voltage * 1000.f), 0l, 65534l));
      status.currentBattery = static_cast<int16_t>(Utils::clamp(static_cast<long>(_model.state.battery.current * 100.f), -32000l, 32000l));
      status.batteryRemaining = static_cast<int8_t>(Utils::clamp(static_cast<long>(_model.state.battery.percentage), 0l, 100l));
    }

    const size_t frameLen = encodeSysStatus(status, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0)
    {
      stream.write(frame, frameLen);
      _model.state.mavlink.lastSysStatusUs = now;
    }
  }

  if(_model.state.mavlink.attitudeIntervalUs > 0 &&
    (now - _model.state.mavlink.lastAttitudeUs) >= _model.state.mavlink.attitudeIntervalUs)
  {
    AttitudeMessage attitude;
    attitude.timeBootMs = now / 1000u;
    attitude.roll = _model.state.attitude.euler.x;
    attitude.pitch = _model.state.attitude.euler.y;
    attitude.yaw = _model.state.attitude.euler.z;
    attitude.rollspeed = _model.state.attitude.rate.x;
    attitude.pitchspeed = _model.state.attitude.rate.y;
    attitude.yawspeed = _model.state.attitude.rate.z;

    const size_t frameLen = encodeAttitude(attitude, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0)
    {
      stream.write(frame, frameLen);
      _model.state.mavlink.lastAttitudeUs = now;
    }
  }

  if((now - ch.lastParamValueUs) >= PARAM_VALUE_INTERVAL_US)
  {
    if(ch.pendingParamValue)
    {
      const size_t frameLen = encodeParamValue(ch.paramValue, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
      if(frameLen > 0)
      {
        stream.write(frame, frameLen);
        ch.lastParamValueUs = now;
      }
      ch.pendingParamValue = false;
    }
    else if(ch.paramStreamActive)
    {
      ParamValueMessage next;
      if(buildParamValueByIndex(ch.paramStreamIndex, next))
      {
        const size_t frameLen = encodeParamValue(next, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
        if(frameLen > 0)
        {
          stream.write(frame, frameLen);
          ch.lastParamValueUs = now;
        }
      }

      ch.paramStreamIndex++;
      if(ch.paramStreamIndex >= PARAM_COUNT)
      {
        ch.paramStreamActive = false;
      }
    }
  }

  if(_model.state.baro.present &&
    (now - _model.state.mavlink.lastBaroTelemetryUs) >= BARO_TELEMETRY_INTERVAL_US)
  {
    NamedValueFloatMessage nvf;
    nvf.timeBootMs = now / 1000u;

    std::strncpy(nvf.name, "BARO_RAW_M", sizeof(nvf.name));
    nvf.value = _model.state.baro.altitudeRaw - _model.state.baro.altitudeBias;
    size_t frameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0) stream.write(frame, frameLen);

    std::strncpy(nvf.name, "BARO_FILT", sizeof(nvf.name));
    nvf.value = _model.state.baro.altitudeFiltered;
    frameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0) stream.write(frame, frameLen);

    std::strncpy(nvf.name, "ALT_TARGET", sizeof(nvf.name));
    nvf.value = _model.state.baro.altHoldEnabled ? _model.state.baro.altHoldTarget : _model.state.baro.altitudeFiltered;
    frameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0) stream.write(frame, frameLen);

    std::strncpy(nvf.name, "VZ_EST", sizeof(nvf.name));
    nvf.value = _model.state.baro.vzEst;
    frameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0) stream.write(frame, frameLen);

    _model.state.mavlink.lastBaroTelemetryUs = now;
  }

  if((now - _model.state.mavlink.lastPidTelemetryUs) >= PID_TELEMETRY_INTERVAL_US)
  {
    NamedValueFloatMessage nvf;
    nvf.timeBootMs = now / 1000u;

    const float toDeg = Utils::toDeg(1.0f);

    size_t pidFrameLen = 0;

    std::strncpy(nvf.name, "RRATE_SP", sizeof(nvf.name));
    nvf.value = _model.state.setpoint.rate[AXIS_ROLL] * toDeg;
    pidFrameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(pidFrameLen > 0) stream.write(frame, pidFrameLen);

    std::strncpy(nvf.name, "PRATE_SP", sizeof(nvf.name));
    nvf.value = _model.state.setpoint.rate[AXIS_PITCH] * toDeg;
    pidFrameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(pidFrameLen > 0) stream.write(frame, pidFrameLen);

    std::strncpy(nvf.name, "YRATE_SP", sizeof(nvf.name));
    nvf.value = _model.state.setpoint.rate[AXIS_YAW] * toDeg;
    pidFrameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(pidFrameLen > 0) stream.write(frame, pidFrameLen);

    std::strncpy(nvf.name, "ROLL_SP", sizeof(nvf.name));
    nvf.value = _model.state.setpoint.angle[AXIS_ROLL] * toDeg;
    pidFrameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(pidFrameLen > 0) stream.write(frame, pidFrameLen);

    std::strncpy(nvf.name, "PITCH_SP", sizeof(nvf.name));
    nvf.value = _model.state.setpoint.angle[AXIS_PITCH] * toDeg;
    pidFrameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(pidFrameLen > 0) stream.write(frame, pidFrameLen);

    std::strncpy(nvf.name, "RPID_OUT", sizeof(nvf.name));
    nvf.value = _model.state.output.ch[AXIS_ROLL];
    pidFrameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(pidFrameLen > 0) stream.write(frame, pidFrameLen);

    std::strncpy(nvf.name, "PPID_OUT", sizeof(nvf.name));
    nvf.value = _model.state.output.ch[AXIS_PITCH];
    pidFrameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(pidFrameLen > 0) stream.write(frame, pidFrameLen);

    std::strncpy(nvf.name, "YPID_OUT", sizeof(nvf.name));
    nvf.value = _model.state.output.ch[AXIS_YAW];
    pidFrameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(pidFrameLen > 0) stream.write(frame, pidFrameLen);

    _model.state.mavlink.lastPidTelemetryUs = now;
  }

  if(_model.state.mavlink.actuatorIntervalUs == 0) return;
  if((now - _model.state.mavlink.lastActuatorUs) < _model.state.mavlink.actuatorIntervalUs) return;

  HilActuatorControlsMessage controls;
  controls.timeUsec = static_cast<uint64_t>(micros());
  controls.flags = 0;
  controls.mode = _model.isModeActive(MODE_ARMED) ? MAV_MODE_FLAG_SAFETY_ARMED : 0;
  for(size_t i = 0; i < 16; i++)
  {
    controls.controls[i] = (i < OUTPUT_CHANNELS) ? outputToMavlinkControl(i) : 0.f;
  }

  size_t frameLen = encodeHilActuatorControls(controls, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
  if(frameLen > 0)
  {
    stream.write(frame, frameLen);
    _model.state.mavlink.lastActuatorUs = now;
  }
}

float MavlinkManager::outputToMavlinkControl(size_t outputIndex) const
{
  const float minUs = static_cast<float>(_model.config.output.minCommand);
  const float maxUs = std::max(minUs + 1.f, static_cast<float>(_model.config.output.maxThrottle));
  const float us = static_cast<float>(_model.state.output.us[outputIndex]);
  const float normalized = std::clamp((us - minUs) / (maxUs - minUs), 0.f, 1.f);
  return normalized * 2.f - 1.f;
}

}
