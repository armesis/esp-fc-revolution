#pragma once

#include "Device/SerialDevice.h"

#if defined(ESPFC_SITL)

#include <cstdint>
#include <deque>
#include <string>

namespace Espfc::Device {

class SerialPty: public SerialDevice
{
public:
  SerialPty();
  ~SerialPty();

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
  void pollReceive();
  const char * envOrDefault(const char * name, const char * fallback) const;
  void createSymlink(const char * slavePath);

  int _masterFd;
  bool _started;
  std::deque<uint8_t> _rx;
  std::string _slavePath;
  std::string _linkPath;
  bool _linkCreated;
};

extern SerialPty sitlSerial1;

}

#endif
