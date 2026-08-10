#include "Mavlink/MavlinkCodec.h"
#include <algorithm>
#include <cstring>

namespace Espfc::Mavlink {

namespace {

size_t encodeFrameV2(uint32_t msgid, uint8_t crcExtra, const uint8_t* payload, uint8_t payloadLen,
  uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen)
{
  static constexpr size_t HEADER_LEN = 10; // includes magic
  static constexpr size_t CRC_LEN = 2;
  const size_t frameLen = HEADER_LEN + payloadLen + CRC_LEN;
  if(outLen < frameLen)
  {
    return 0;
  }

  out[0] = STX_V2;
  out[1] = payloadLen;
  out[2] = 0; // incompat flags
  out[3] = 0; // compat flags
  out[4] = sequence++;
  out[5] = sysid;
  out[6] = compid;
  out[7] = static_cast<uint8_t>(msgid & 0xFFu);
  out[8] = static_cast<uint8_t>((msgid >> 8) & 0xFFu);
  out[9] = static_cast<uint8_t>((msgid >> 16) & 0xFFu);

  if(payloadLen > 0)
  {
    std::memcpy(out + HEADER_LEN, payload, payloadLen);
  }

  uint16_t crc = crcCalculate(out + 1, HEADER_LEN - 1 + payloadLen);
  crc = crcAccumulate(crcExtra, crc);
  out[HEADER_LEN + payloadLen] = static_cast<uint8_t>(crc & 0xFFu);
  out[HEADER_LEN + payloadLen + 1] = static_cast<uint8_t>((crc >> 8) & 0xFFu);

  return frameLen;
}

}

// MAVLink 2 truncates trailing zero bytes from a payload, so an inbound message
// is routinely shorter than its full definition — a HIL_SENSOR from pymavlink or
// PX4 arrives as 62 bytes rather than 65 whenever its id and the high bytes of
// fields_updated are zero. Parser::finish() zero-extends every frame's payload
// to the full buffer, so decoders below read fixed offsets unconditionally and
// a truncated field correctly reads back as zero.
//
// Rejecting short payloads here (which is what this file used to do) silently
// drops messages from every standards-compliant sender. See issue M1.

bool decodeHilSensor(const Frame& frame, HilSensorMessage& msg)
{
  if(frame.msgid != MSG_HIL_SENSOR) return false;

  const uint8_t* p = frame.payload.data();
  msg.timeUsec = readU64(p + 0);
  msg.xacc = readF32(p + 8);
  msg.yacc = readF32(p + 12);
  msg.zacc = readF32(p + 16);
  msg.xgyro = readF32(p + 20);
  msg.ygyro = readF32(p + 24);
  msg.zgyro = readF32(p + 28);
  msg.xmag = readF32(p + 32);
  msg.ymag = readF32(p + 36);
  msg.zmag = readF32(p + 40);
  msg.absPressure = readF32(p + 44);
  msg.diffPressure = readF32(p + 48);
  msg.pressureAlt = readF32(p + 52);
  msg.temperature = readF32(p + 56);
  msg.fieldsUpdated = readU32(p + 60);
  msg.id = frame.payload_len > 64 ? p[64] : 0;
  return true;
}

bool decodeParamRequestList(const Frame& frame, ParamRequestListMessage& msg)
{
  if(frame.msgid != MSG_PARAM_REQUEST_LIST) return false;

  const uint8_t* p = frame.payload.data();
  msg.targetSystem = p[0];
  msg.targetComponent = p[1];
  return true;
}

bool decodeParamRequestRead(const Frame& frame, ParamRequestReadMessage& msg)
{
  if(frame.msgid != MSG_PARAM_REQUEST_READ) return false;

  const uint8_t* p = frame.payload.data();
  msg.paramIndex = readI16(p + 0);
  msg.targetSystem = p[2];
  msg.targetComponent = p[3];
  std::memcpy(msg.paramId, p + 4, 16);
  return true;
}

bool decodeParamSet(const Frame& frame, ParamSetMessage& msg)
{
  if(frame.msgid != MSG_PARAM_SET) return false;

  const uint8_t* p = frame.payload.data();
  msg.paramValue = readF32(p + 0);
  msg.targetSystem = p[4];
  msg.targetComponent = p[5];
  std::memcpy(msg.paramId, p + 6, 16);
  msg.paramType = p[22];
  return true;
}

bool decodeRcChannels(const Frame& frame, RcChannelsMessage& msg)
{
  if(frame.msgid != MSG_RC_CHANNELS) return false;

  const uint8_t* p = frame.payload.data();
  msg.timeBootMs = readU32(p + 0);
  for(size_t i = 0; i < 18; i++)
  {
    msg.channels[i] = readU16(p + 4 + (i * 2));
  }
  msg.chanCount = p[40];
  msg.rssi = p[41];
  return true;
}

bool decodeManualControl(const Frame& frame, ManualControlMessage& msg)
{
  if(frame.msgid != MSG_MANUAL_CONTROL) return false;

  const uint8_t* p = frame.payload.data();
  msg.x = readI16(p + 0);
  msg.y = readI16(p + 2);
  msg.z = readI16(p + 4);
  msg.r = readI16(p + 6);
  msg.buttons = readU16(p + 8);
  msg.target = p[10];
  return true;
}

bool decodeCommandInt(const Frame& frame, CommandIntMessage& msg)
{
  if(frame.msgid != MSG_COMMAND_INT) return false;

  const uint8_t* p = frame.payload.data();
  msg.param1 = readF32(p + 0);
  msg.param2 = readF32(p + 4);
  msg.param3 = readF32(p + 8);
  msg.param4 = readF32(p + 12);
  msg.x = static_cast<int32_t>(readU32(p + 16));
  msg.y = static_cast<int32_t>(readU32(p + 20));
  msg.z = readF32(p + 24);
  msg.command = readU16(p + 28);
  msg.targetSystem = p[30];
  msg.targetComponent = p[31];
  msg.frame = p[32];
  msg.current = p[33];
  msg.autoContinue = p[34];
  return true;
}

bool decodeCommandLong(const Frame& frame, CommandLongMessage& msg)
{
  if(frame.msgid != MSG_COMMAND_LONG) return false;

  const uint8_t* p = frame.payload.data();
  msg.param1 = readF32(p + 0);
  msg.param2 = readF32(p + 4);
  msg.param3 = readF32(p + 8);
  msg.param4 = readF32(p + 12);
  msg.param5 = readF32(p + 16);
  msg.param6 = readF32(p + 20);
  msg.param7 = readF32(p + 24);
  msg.command = readU16(p + 28);
  msg.targetSystem = p[30];
  msg.targetComponent = p[31];
  msg.confirmation = p[32];
  return true;
}

size_t encodeHeartbeat(const HeartbeatMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen)
{
  uint8_t payload[9] = {0};
  writeU32(payload + 0, msg.customMode);
  payload[4] = msg.type;
  payload[5] = msg.autopilot;
  payload[6] = msg.baseMode;
  payload[7] = msg.systemStatus;
  payload[8] = 3; // MAVLink v2
  return encodeFrameV2(MSG_HEARTBEAT, MSG_HEARTBEAT_CRC, payload, sizeof(payload), sysid, compid, sequence, out, outLen);
}

size_t encodeSysStatus(const SysStatusMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen)
{
  uint8_t payload[31] = {0};
  writeU32(payload + 0, msg.sensorsPresent);
  writeU32(payload + 4, msg.sensorsEnabled);
  writeU32(payload + 8, msg.sensorsHealth);
  writeU16(payload + 12, msg.load);
  writeU16(payload + 14, msg.voltageBattery);
  writeI16(payload + 16, msg.currentBattery);
  writeU16(payload + 18, msg.dropRateComm);
  writeU16(payload + 20, msg.errorsComm);
  writeU16(payload + 22, msg.errorsCount1);
  writeU16(payload + 24, msg.errorsCount2);
  writeU16(payload + 26, msg.errorsCount3);
  writeU16(payload + 28, msg.errorsCount4);
  payload[30] = static_cast<uint8_t>(msg.batteryRemaining);
  return encodeFrameV2(MSG_SYS_STATUS, MSG_SYS_STATUS_CRC, payload, sizeof(payload), sysid, compid, sequence, out, outLen);
}

size_t encodeAttitude(const AttitudeMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen)
{
  uint8_t payload[28] = {0};
  writeU32(payload + 0, msg.timeBootMs);
  writeF32(payload + 4, msg.roll);
  writeF32(payload + 8, msg.pitch);
  writeF32(payload + 12, msg.yaw);
  writeF32(payload + 16, msg.rollspeed);
  writeF32(payload + 20, msg.pitchspeed);
  writeF32(payload + 24, msg.yawspeed);
  return encodeFrameV2(MSG_ATTITUDE, MSG_ATTITUDE_CRC, payload, sizeof(payload), sysid, compid, sequence, out, outLen);
}

size_t encodeParamValue(const ParamValueMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen)
{
  uint8_t payload[25] = {0};
  writeF32(payload + 0, msg.paramValue);
  writeU16(payload + 4, msg.paramCount);
  writeU16(payload + 6, msg.paramIndex);
  std::memcpy(payload + 8, msg.paramId, 16);
  payload[24] = msg.paramType;
  return encodeFrameV2(MSG_PARAM_VALUE, MSG_PARAM_VALUE_CRC, payload, sizeof(payload), sysid, compid, sequence, out, outLen);
}

size_t encodeCommandAck(const CommandAckMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen)
{
  uint8_t payload[10] = {0};
  writeU16(payload + 0, msg.command);
  payload[2] = msg.result;
  payload[3] = msg.progress;
  writeU32(payload + 4, static_cast<uint32_t>(msg.resultParam2));
  payload[8] = msg.targetSystem;
  payload[9] = msg.targetComponent;
  return encodeFrameV2(MSG_COMMAND_ACK, MSG_COMMAND_ACK_CRC, payload, sizeof(payload), sysid, compid, sequence, out, outLen);
}

size_t encodeHilActuatorControls(const HilActuatorControlsMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen)
{
  uint8_t payload[81] = {0};
  writeU64(payload + 0, msg.timeUsec);
  writeU64(payload + 8, msg.flags);
  for(size_t i = 0; i < 16; i++)
  {
    writeF32(payload + 16 + (i * 4), msg.controls[i]);
  }
  payload[80] = msg.mode;
  return encodeFrameV2(MSG_HIL_ACTUATOR_CONTROLS, MSG_HIL_ACTUATOR_CONTROLS_CRC, payload, sizeof(payload), sysid, compid, sequence, out, outLen);
}

size_t encodeNamedValueFloat(const NamedValueFloatMessage& msg, uint8_t sysid, uint8_t compid, uint8_t& sequence, uint8_t* out, size_t outLen)
{
  uint8_t payload[18] = {0};
  writeU32(payload + 0, msg.timeBootMs);
  writeF32(payload + 4, msg.value);
  std::memcpy(payload + 8, msg.name, 10);
  return encodeFrameV2(MSG_NAMED_VALUE_FLOAT, MSG_NAMED_VALUE_FLOAT_CRC, payload, sizeof(payload), sysid, compid, sequence, out, outLen);
}

}
