#include "Device/SerialPty.h"

#if defined(ESPFC_SITL)

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

namespace Espfc::Device {

SerialPty sitlSerial1;

SerialPty::SerialPty():
  _masterFd(-1),
  _started(false),
  _linkCreated(false)
{
}

SerialPty::~SerialPty()
{
  if(_masterFd >= 0)
  {
    ::close(_masterFd);
    _masterFd = -1;
  }

  if(_linkCreated && !_linkPath.empty())
  {
    ::unlink(_linkPath.c_str());
  }
}

const char * SerialPty::envOrDefault(const char * name, const char * fallback) const
{
  const char * value = std::getenv(name);
  if(!value || !*value) return fallback;
  return value;
}

void SerialPty::createSymlink(const char * slavePath)
{
  _linkPath = envOrDefault("ESPFC_SITL_MSP_LINK", "/tmp/espfc_msp");
  if(_linkPath.empty()) return;

  ::unlink(_linkPath.c_str());
  if(::symlink(slavePath, _linkPath.c_str()) == 0)
  {
    _linkCreated = true;
  }
}

void SerialPty::begin(const SerialDeviceConfig& conf)
{
  (void)conf;
  if(_started) return;

  _masterFd = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
  if(_masterFd < 0) return;

  if(::grantpt(_masterFd) != 0 || ::unlockpt(_masterFd) != 0)
  {
    ::close(_masterFd);
    _masterFd = -1;
    return;
  }

  char slaveName[128] = {0};
  if(::ptsname_r(_masterFd, slaveName, sizeof(slaveName)) != 0 || slaveName[0] == '\0')
  {
    ::close(_masterFd);
    _masterFd = -1;
    return;
  }

  _slavePath = slaveName;
  createSymlink(_slavePath.c_str());
  _started = true;
}

void SerialPty::updateBaudRate(int baud)
{
  (void)baud;
}

void SerialPty::pollReceive()
{
  if(_masterFd < 0) return;

  uint8_t buff[512];
  while(true)
  {
    const ssize_t len = ::read(_masterFd, buff, sizeof(buff));
    if(len <= 0)
    {
      if(errno == EAGAIN || errno == EWOULDBLOCK)
      {
        break;
      }
      break;
    }

    for(ssize_t i = 0; i < len; i++)
    {
      _rx.push_back(buff[i]);
    }
  }
}

int SerialPty::available()
{
  pollReceive();
  return static_cast<int>(_rx.size());
}

int SerialPty::read()
{
  pollReceive();
  if(_rx.empty()) return -1;
  const uint8_t value = _rx.front();
  _rx.pop_front();
  return value;
}

size_t SerialPty::read(uint8_t * c, size_t l)
{
  return readMany(c, l);
}

size_t SerialPty::readMany(uint8_t * c, size_t l)
{
  pollReceive();
  const size_t count = std::min(l, _rx.size());
  for(size_t i = 0; i < count; i++)
  {
    c[i] = _rx.front();
    _rx.pop_front();
  }
  return count;
}

int SerialPty::peek()
{
  pollReceive();
  if(_rx.empty()) return -1;
  return _rx.front();
}

void SerialPty::flush()
{
}

size_t SerialPty::write(uint8_t c)
{
  return write(&c, 1);
}

size_t SerialPty::write(const uint8_t * c, size_t l)
{
  if(_masterFd < 0 || !c || l == 0) return 0;
  const ssize_t sent = ::write(_masterFd, c, l);
  return sent > 0 ? static_cast<size_t>(sent) : 0;
}

int SerialPty::availableForWrite()
{
  return 1024;
}

bool SerialPty::isTxFifoEmpty()
{
  return true;
}

bool SerialPty::isSoft() const
{
  return false;
}

SerialPty::operator bool() const
{
  return _masterFd >= 0;
}

}

#endif
