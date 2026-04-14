#pragma once

#include "Device/SerialDevice.h"

#if defined(ESPFC_SITL)

#include <cstdint>
#include <deque>
#include <netinet/in.h>
#include <vector>

namespace Espfc::Device {

class SerialUdp: public SerialDevice
{
public:
  SerialUdp();
  ~SerialUdp();

  void begin(const SerialDeviceConfig& conf) override;
  void updateBaudRate(int baud) override;
  int available() override;
  int read() override;
  size_t readMany(uint8_t * c, size_t l) override;
  int peek() override;
  void flush() override;
  size_t write(uint8_t c) override;
  size_t write(const uint8_t * c, size_t l) override;
  int availableForWrite() override;
  bool isTxFifoEmpty() override;
  bool isSoft() const override;
  operator bool() const override;

  size_t read(uint8_t * c, size_t l);

private:
  static bool samePeer(const sockaddr_in& a, const sockaddr_in& b);
  void addPeer(const sockaddr_in& peer);
  void pollReceive();
  uint16_t envU16(const char * name, uint16_t fallback) const;

  int _fd;
  bool _started;
  std::deque<uint8_t> _rx;
  std::vector<sockaddr_in> _peers;
  uint16_t _bindPort;
  uint16_t _remotePort;
};

extern SerialUdp sitlSerial0;

}

#endif
