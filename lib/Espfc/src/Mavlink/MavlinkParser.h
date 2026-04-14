#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "Mavlink/MavlinkProtocol.h"

namespace Espfc::Mavlink {

class Parser
{
public:
  Parser();

  bool parse(uint8_t c, Frame& out);

  void reset();

private:
  enum State {
    WAIT_MAGIC,
    READ_HEADER,
    READ_PAYLOAD,
    READ_CRC_1,
    READ_CRC_2,
    READ_SIGNATURE
  };

  bool finish(Frame& out);

  State _state;
  uint8_t _magic;
  uint8_t _headerExpected;
  uint8_t _headerPos;
  std::array<uint8_t, 9> _header{};
  uint8_t _payloadLen;
  uint8_t _payloadPos;
  std::array<uint8_t, MAX_PAYLOAD_LEN> _payload{};
  uint16_t _rxCrc;
  uint8_t _signaturePos;
};

}
