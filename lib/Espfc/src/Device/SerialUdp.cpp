#include "Device/SerialUdp.h"

#if defined(ESPFC_SITL)

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace Espfc::Device {

SerialUdp sitlSerial0;

SerialUdp::SerialUdp():
  _fd(-1),
  _started(false),
  _bindPort(14560),
  _remotePort(14540)
{
}

SerialUdp::~SerialUdp()
{
  if(_fd >= 0)
  {
    ::close(_fd);
    _fd = -1;
  }
}

uint16_t SerialUdp::envU16(const char * name, uint16_t fallback) const
{
  const char * value = std::getenv(name);
  if(!value || !*value) return fallback;
  const long parsed = std::strtol(value, nullptr, 10);
  if(parsed <= 0 || parsed > 65535) return fallback;
  return static_cast<uint16_t>(parsed);
}

void SerialUdp::begin(const SerialDeviceConfig& conf)
{
  (void)conf;
  if(_started) return;

  _bindPort = envU16("ESPFC_SITL_UDP_BIND", 14560);
  _remotePort = envU16("ESPFC_SITL_UDP_REMOTE_PORT", 14540);

  _fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if(_fd < 0)
  {
    std::fprintf(stderr, "[espfc_sitl] SerialUdp socket() failed: %s\n", std::strerror(errno));
    return;
  }

  int flags = fcntl(_fd, F_GETFL, 0);
  if(flags >= 0)
  {
    fcntl(_fd, F_SETFL, flags | O_NONBLOCK);
  }

  sockaddr_in bindAddr{};
  bindAddr.sin_family = AF_INET;
  bindAddr.sin_addr.s_addr = htonl(INADDR_ANY);
  bindAddr.sin_port = htons(_bindPort);
  if(::bind(_fd, reinterpret_cast<const sockaddr*>(&bindAddr), sizeof(bindAddr)) < 0)
  {
    std::fprintf(stderr, "[espfc_sitl] SerialUdp bind(%u) failed: %s\n", static_cast<unsigned>(_bindPort), std::strerror(errno));
    ::close(_fd);
    _fd = -1;
    return;
  }

  const char * remoteHost = std::getenv("ESPFC_SITL_UDP_REMOTE_HOST");
  if(remoteHost && *remoteHost)
  {
    sockaddr_in peer{};
    peer.sin_family = AF_INET;
    peer.sin_port = htons(_remotePort);
    if(inet_pton(AF_INET, remoteHost, &peer.sin_addr) == 1)
    {
      addPeer(peer);
    }
    else
    {
      std::fprintf(stderr, "[espfc_sitl] SerialUdp invalid ESPFC_SITL_UDP_REMOTE_HOST: %s\n", remoteHost);
    }
  }

  _started = true;
  std::fprintf(stderr, "[espfc_sitl] SerialUdp listening on UDP %u\n", static_cast<unsigned>(_bindPort));
}

bool SerialUdp::samePeer(const sockaddr_in& a, const sockaddr_in& b)
{
  return a.sin_family == b.sin_family &&
    a.sin_port == b.sin_port &&
    a.sin_addr.s_addr == b.sin_addr.s_addr;
}

void SerialUdp::addPeer(const sockaddr_in& peer)
{
  if(peer.sin_family != AF_INET) return;
  for(const auto& p : _peers)
  {
    if(samePeer(p, peer))
    {
      return;
    }
  }
  // Keep a small fanout list to support SITL bridge + GCS.
  if(_peers.size() >= 8)
  {
    _peers.erase(_peers.begin());
  }
  _peers.push_back(peer);
}

void SerialUdp::updateBaudRate(int baud)
{
  (void)baud;
}

void SerialUdp::pollReceive()
{
  if(_fd < 0) return;

  uint8_t buff[1500];
  while(true)
  {
    sockaddr_in src{};
    socklen_t srcLen = sizeof(src);
    const int len = ::recvfrom(_fd, buff, sizeof(buff), 0, reinterpret_cast<sockaddr*>(&src), &srcLen);
    if(len <= 0)
    {
      if(errno == EAGAIN || errno == EWOULDBLOCK)
      {
        break;
      }
      break;
    }

    addPeer(src);

    for(int i = 0; i < len; i++)
    {
      _rx.push_back(buff[i]);
    }
  }
}

int SerialUdp::available()
{
  pollReceive();
  return static_cast<int>(_rx.size());
}

int SerialUdp::read()
{
  pollReceive();
  if(_rx.empty()) return -1;
  const uint8_t value = _rx.front();
  _rx.pop_front();
  return value;
}

size_t SerialUdp::read(uint8_t * c, size_t l)
{
  return readMany(c, l);
}

size_t SerialUdp::readMany(uint8_t * c, size_t l)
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

int SerialUdp::peek()
{
  pollReceive();
  if(_rx.empty()) return -1;
  return _rx.front();
}

void SerialUdp::flush()
{
}

size_t SerialUdp::write(uint8_t c)
{
  return write(&c, 1);
}

size_t SerialUdp::write(const uint8_t * c, size_t l)
{
  if(_fd < 0 || !c || l == 0 || _peers.empty()) return 0;

  size_t sentCount = 0;
  for(const auto& peer : _peers)
  {
    const ssize_t sent = ::sendto(_fd, c, l, 0, reinterpret_cast<const sockaddr*>(&peer), sizeof(peer));
    if(sent > 0)
    {
      sentCount++;
    }
  }
  return sentCount > 0 ? l : 0;
}

int SerialUdp::availableForWrite()
{
  return 1024;
}

bool SerialUdp::isTxFifoEmpty()
{
  return true;
}

bool SerialUdp::isSoft() const
{
  return false;
}

SerialUdp::operator bool() const
{
  return _fd >= 0;
}

}

#endif
