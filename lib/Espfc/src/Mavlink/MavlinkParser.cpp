#include "Mavlink/MavlinkParser.h"

namespace Espfc::Mavlink {

Parser::Parser()
{
  reset();
}

void Parser::reset()
{
  _state = WAIT_MAGIC;
  _magic = STX_V2;
  _headerExpected = 0;
  _headerPos = 0;
  _payloadLen = 0;
  _payloadPos = 0;
  _rxCrc = 0;
  _signaturePos = 0;
}

bool Parser::parse(uint8_t c, Frame& out)
{
  switch(_state)
  {
    case WAIT_MAGIC:
      if(c == STX_V2 || c == STX_V1)
      {
        _magic = c;
        _headerExpected = (_magic == STX_V2) ? 9 : 5;
        _headerPos = 0;
        _payloadPos = 0;
        _signaturePos = 0;
        _state = READ_HEADER;
      }
      break;

    case READ_HEADER:
      _header[_headerPos++] = c;
      if(_headerPos >= _headerExpected)
      {
        _payloadLen = _header[0];
        if(_payloadLen > MAX_PAYLOAD_LEN)
        {
          reset();
          return false;
        }
        _payloadPos = 0;
        _state = _payloadLen ? READ_PAYLOAD : READ_CRC_1;
      }
      break;

    case READ_PAYLOAD:
      _payload[_payloadPos++] = c;
      if(_payloadPos >= _payloadLen)
      {
        _state = READ_CRC_1;
      }
      break;

    case READ_CRC_1:
      _rxCrc = c;
      _state = READ_CRC_2;
      break;

    case READ_CRC_2:
      _rxCrc |= static_cast<uint16_t>(c) << 8;
      if(_magic == STX_V2 && (_header[1] & INCOMPAT_FLAG_SIGNED))
      {
        _signaturePos = 0;
        _state = READ_SIGNATURE;
        break;
      }
      return finish(out);

    case READ_SIGNATURE:
      _signaturePos++;
      if(_signaturePos >= SIGNATURE_LEN)
      {
        return finish(out);
      }
      break;
  }

  return false;
}

bool Parser::finish(Frame& out)
{
  const uint32_t msgid = (_magic == STX_V2) ?
    (static_cast<uint32_t>(_header[6]) |
     (static_cast<uint32_t>(_header[7]) << 8) |
     (static_cast<uint32_t>(_header[8]) << 16)) :
    static_cast<uint32_t>(_header[4]);

  uint8_t crcExtra = 0;
  if(!getCrcExtra(msgid, crcExtra))
  {
    reset();
    return false;
  }

  uint16_t crc = 0xFFFFu;
  for(uint8_t i = 0; i < _headerExpected; i++)
  {
    crc = crcAccumulate(_header[i], crc);
  }
  for(uint8_t i = 0; i < _payloadLen; i++)
  {
    crc = crcAccumulate(_payload[i], crc);
  }
  crc = crcAccumulate(crcExtra, crc);

  if(crc != _rxCrc)
  {
    reset();
    return false;
  }

  out.magic = _magic;
  out.payload_len = _payloadLen;
  out.msgid = msgid;
  if(_magic == STX_V2)
  {
    out.sequence = _header[3];
    out.sysid = _header[4];
    out.compid = _header[5];
  }
  else
  {
    out.sequence = _header[1];
    out.sysid = _header[2];
    out.compid = _header[3];
  }
  for(uint8_t i = 0; i < _payloadLen; i++)
  {
    out.payload[i] = _payload[i];
  }
  // MAVLink 2 senders drop trailing zero bytes from the payload, so a message
  // arrives shorter than its full definition whenever its last fields are
  // zero. The protocol requires the receiver to zero-extend before decoding.
  // Doing it here means every decoder can read its fields at fixed offsets
  // without each one having to know the truncation rule (issue M1).
  for(size_t i = _payloadLen; i < out.payload.size(); i++)
  {
    out.payload[i] = 0;
  }

  reset();
  return true;
}

}
