#pragma once

#include <cstddef>
#include <cstdint>
#include "Mavlink/MavlinkProtocol.h"

namespace Espfc::Mavlink {

bool decodeHilSensor(const Frame& frame, HilSensorMessage& msg);

bool decodeParamRequestList(const Frame& frame, ParamRequestListMessage& msg);

bool decodeParamRequestRead(const Frame& frame, ParamRequestReadMessage& msg);

bool decodeParamSet(const Frame& frame, ParamSetMessage& msg);

bool decodeRcChannels(const Frame& frame, RcChannelsMessage& msg);

bool decodeManualControl(const Frame& frame, ManualControlMessage& msg);

bool decodeCommandInt(const Frame& frame, CommandIntMessage& msg);

bool decodeCommandLong(const Frame& frame, CommandLongMessage& msg);

size_t encodeHeartbeat(const HeartbeatMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen);

size_t encodeSysStatus(const SysStatusMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen);

size_t encodeAttitude(const AttitudeMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen);

size_t encodeParamValue(const ParamValueMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen);

size_t encodeCommandAck(const CommandAckMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen);

size_t encodeHilActuatorControls(const HilActuatorControlsMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen);

size_t encodeNamedValueFloat(const NamedValueFloatMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen);

}
