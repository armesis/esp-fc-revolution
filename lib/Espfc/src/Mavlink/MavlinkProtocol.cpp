#include "Mavlink/MavlinkProtocol.h"

namespace Espfc::Mavlink {

bool getCrcExtra(uint32_t msgid, uint8_t& crcExtra)
{
  switch(msgid)
  {
    case MSG_HEARTBEAT:
      crcExtra = MSG_HEARTBEAT_CRC;
      return true;
    case MSG_SYS_STATUS:
      crcExtra = MSG_SYS_STATUS_CRC;
      return true;
    case MSG_PARAM_REQUEST_READ:
      crcExtra = MSG_PARAM_REQUEST_READ_CRC;
      return true;
    case MSG_PARAM_REQUEST_LIST:
      crcExtra = MSG_PARAM_REQUEST_LIST_CRC;
      return true;
    case MSG_PARAM_VALUE:
      crcExtra = MSG_PARAM_VALUE_CRC;
      return true;
    case MSG_PARAM_SET:
      crcExtra = MSG_PARAM_SET_CRC;
      return true;
    case MSG_ATTITUDE:
      crcExtra = MSG_ATTITUDE_CRC;
      return true;
    case MSG_RC_CHANNELS:
      crcExtra = MSG_RC_CHANNELS_CRC;
      return true;
    case MSG_MANUAL_CONTROL:
      crcExtra = MSG_MANUAL_CONTROL_CRC;
      return true;
    case MSG_COMMAND_INT:
      crcExtra = MSG_COMMAND_INT_CRC;
      return true;
    case MSG_COMMAND_ACK:
      crcExtra = MSG_COMMAND_ACK_CRC;
      return true;
    case MSG_COMMAND_LONG:
      crcExtra = MSG_COMMAND_LONG_CRC;
      return true;
    case MSG_HIL_ACTUATOR_CONTROLS:
      crcExtra = MSG_HIL_ACTUATOR_CONTROLS_CRC;
      return true;
    case MSG_HIL_SENSOR:
      crcExtra = MSG_HIL_SENSOR_CRC;
      return true;
    case MSG_NAMED_VALUE_FLOAT:
      crcExtra = MSG_NAMED_VALUE_FLOAT_CRC;
      return true;
    default:
      crcExtra = 0;
      return false;
  }
}

uint16_t crcAccumulate(uint8_t data, uint16_t crc)
{
  uint8_t tmp = data ^ static_cast<uint8_t>(crc & 0xFFu);
  tmp ^= static_cast<uint8_t>(tmp << 4);
  return (crc >> 8) ^ (static_cast<uint16_t>(tmp) << 8) ^ (static_cast<uint16_t>(tmp) << 3) ^ (static_cast<uint16_t>(tmp) >> 4);
}

uint16_t crcCalculate(const uint8_t* data, size_t len)
{
  uint16_t crc = 0xFFFFu;
  for(size_t i = 0; i < len; i++)
  {
    crc = crcAccumulate(data[i], crc);
  }
  return crc;
}

}
