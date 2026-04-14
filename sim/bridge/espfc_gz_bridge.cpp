#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <unistd.h>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/transport/Node.hh>

namespace {

using Clock = std::chrono::steady_clock;
static std::atomic<bool> gRunning{true};

constexpr uint8_t MAVLINK_STX_V2 = 0xFD;
constexpr uint32_t MAVLINK_MSG_HEARTBEAT = 0;
constexpr uint32_t MAVLINK_MSG_RC_CHANNELS = 65;
constexpr uint32_t MAVLINK_MSG_HIL_ACTUATOR_CONTROLS = 93;
constexpr uint32_t MAVLINK_MSG_HIL_SENSOR = 107;

constexpr uint8_t CRC_EXTRA_HEARTBEAT = 50;
constexpr uint8_t CRC_EXTRA_RC_CHANNELS = 118;
constexpr uint8_t CRC_EXTRA_HIL_ACTUATOR_CONTROLS = 47;
constexpr uint8_t CRC_EXTRA_HIL_SENSOR = 108;

constexpr uint32_t HIL_SENSOR_UPDATED_XACC = 1u << 0;
constexpr uint32_t HIL_SENSOR_UPDATED_YACC = 1u << 1;
constexpr uint32_t HIL_SENSOR_UPDATED_ZACC = 1u << 2;
constexpr uint32_t HIL_SENSOR_UPDATED_XGYRO = 1u << 3;
constexpr uint32_t HIL_SENSOR_UPDATED_YGYRO = 1u << 4;
constexpr uint32_t HIL_SENSOR_UPDATED_ZGYRO = 1u << 5;
constexpr uint32_t HIL_SENSOR_UPDATED_XMAG = 1u << 6;
constexpr uint32_t HIL_SENSOR_UPDATED_YMAG = 1u << 7;
constexpr uint32_t HIL_SENSOR_UPDATED_ZMAG = 1u << 8;
constexpr uint32_t HIL_SENSOR_UPDATED_ABS_PRESSURE = 1u << 9;
constexpr uint32_t HIL_SENSOR_UPDATED_DIFF_PRESSURE = 1u << 10;
constexpr uint32_t HIL_SENSOR_UPDATED_PRESSURE_ALT = 1u << 11;
constexpr uint32_t HIL_SENSOR_UPDATED_TEMPERATURE = 1u << 12;

struct Config
{
  std::string imuTopic = "/world/default/model/my_drone/link/base_link/sensor/imu_sensor/imu";
  std::string magTopic = "/world/default/model/my_drone/link/base_link/sensor/magnetometer_sensor/magnetometer";
  std::string pressureTopic = "/world/default/model/my_drone/link/base_link/sensor/air_pressure_sensor/air_pressure";
  std::string motorTopic = "/my_drone/command/motor_speed";

  std::string fcHost = "127.0.0.1";
  uint16_t fcPort = 14560;
  uint16_t localPort = 14540;

  int hilRateHz = 250;
  int rcRateHz = 50;
  bool sendRc = true;
  double motorMaxRadS = 1000.0;
  double autoArmAfterSec = -1.0;
  uint16_t autoArmAux1Us = 1800;

  std::array<uint16_t, 18> rcChannels {
    1500, 1500, 1000, 1500,
    1000, 1000, 1000, 1000,
    1000, 1000, 1000, 1000,
    1000, 1000, 1000, 1000,
    1000, 1000
  };

  uint8_t rcRssi = 200;
};

struct SensorState
{
  bool imuValid = false;
  bool magValid = false;
  bool pressureValid = false;

  double gyroX = 0.0;
  double gyroY = 0.0;
  double gyroZ = 0.0;

  double accelX = 0.0;
  double accelY = 0.0;
  double accelZ = 9.80665;

  double magX = 0.0;
  double magY = 0.0;
  double magZ = 0.0;

  double pressurePa = 101325.0;
  double temperatureC = 20.0;
};

struct ParsedFrame
{
  uint32_t msgid = 0;
  uint8_t payloadLen = 0;
  const uint8_t *payload = nullptr;
};

uint64_t monotonicMicros()
{
  return std::chrono::duration_cast<std::chrono::microseconds>(Clock::now().time_since_epoch()).count();
}

uint16_t crcAccumulate(uint8_t data, uint16_t crc)
{
  uint8_t tmp = data ^ static_cast<uint8_t>(crc & 0xFFu);
  tmp ^= static_cast<uint8_t>(tmp << 4);
  return (crc >> 8) ^ (static_cast<uint16_t>(tmp) << 8) ^ (static_cast<uint16_t>(tmp) << 3) ^ (static_cast<uint16_t>(tmp) >> 4);
}

uint8_t crcExtraForMsg(uint32_t msgid)
{
  switch(msgid)
  {
    case MAVLINK_MSG_HEARTBEAT: return CRC_EXTRA_HEARTBEAT;
    case MAVLINK_MSG_RC_CHANNELS: return CRC_EXTRA_RC_CHANNELS;
    case MAVLINK_MSG_HIL_ACTUATOR_CONTROLS: return CRC_EXTRA_HIL_ACTUATOR_CONTROLS;
    case MAVLINK_MSG_HIL_SENSOR: return CRC_EXTRA_HIL_SENSOR;
    default: return 0;
  }
}

void writeU16(std::vector<uint8_t>& out, size_t pos, uint16_t v)
{
  out[pos] = static_cast<uint8_t>(v & 0xFFu);
  out[pos + 1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

void writeU32(std::vector<uint8_t>& out, size_t pos, uint32_t v)
{
  out[pos] = static_cast<uint8_t>(v & 0xFFu);
  out[pos + 1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  out[pos + 2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
  out[pos + 3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

void writeU64(std::vector<uint8_t>& out, size_t pos, uint64_t v)
{
  writeU32(out, pos, static_cast<uint32_t>(v & 0xFFFFFFFFu));
  writeU32(out, pos + 4, static_cast<uint32_t>((v >> 32) & 0xFFFFFFFFu));
}

void writeF32(std::vector<uint8_t>& out, size_t pos, float v)
{
  std::memcpy(out.data() + pos, &v, sizeof(float));
}

float readF32(const uint8_t *p)
{
  float out = 0.f;
  std::memcpy(&out, p, sizeof(float));
  return out;
}

std::vector<uint8_t> encodeMavlinkV2Frame(uint32_t msgid, uint8_t sysid, uint8_t compid, uint8_t& sequence,
  const uint8_t *payload, uint8_t payloadLen)
{
  const size_t headerLen = 10u;
  const size_t crcLen = 2u;
  const size_t payloadLenSz = static_cast<size_t>(payloadLen);
  const size_t frameLen = headerLen + payloadLenSz + crcLen;
  std::vector<uint8_t> frame(frameLen, 0);

  frame[0] = MAVLINK_STX_V2;
  frame[1] = payloadLen;
  frame[2] = 0;
  frame[3] = 0;
  frame[4] = sequence++;
  frame[5] = sysid;
  frame[6] = compid;
  frame[7] = static_cast<uint8_t>(msgid & 0xFFu);
  frame[8] = static_cast<uint8_t>((msgid >> 8) & 0xFFu);
  frame[9] = static_cast<uint8_t>((msgid >> 16) & 0xFFu);

  if(payloadLen > 0 && payload != nullptr)
  {
    std::memcpy(frame.data() + 10, payload, payloadLen);
  }

  uint16_t crc = 0xFFFFu;
  for(size_t i = 1; i < headerLen + payloadLenSz; i++)
  {
    crc = crcAccumulate(frame[i], crc);
  }
  crc = crcAccumulate(crcExtraForMsg(msgid), crc);
  frame[headerLen + payloadLenSz] = static_cast<uint8_t>(crc & 0xFFu);
  frame[headerLen + payloadLenSz + 1] = static_cast<uint8_t>((crc >> 8) & 0xFFu);

  return frame;
}

bool parseOneV2Frame(const uint8_t *data, size_t len, size_t& offset, ParsedFrame& frame)
{
  while(offset < len && data[offset] != MAVLINK_STX_V2)
  {
    offset++;
  }
  if(offset + 12 > len)
  {
    return false;
  }

  const uint8_t payloadLen = data[offset + 1];
  const uint8_t incompatFlags = data[offset + 2];
  const bool signedFrame = (incompatFlags & 0x01u) != 0;
  const size_t sigLen = signedFrame ? 13u : 0u;
  const size_t frameLen = 10u + payloadLen + 2u + sigLen;
  if(offset + frameLen > len)
  {
    return false;
  }

  const uint32_t msgid = static_cast<uint32_t>(data[offset + 7]) |
    (static_cast<uint32_t>(data[offset + 8]) << 8) |
    (static_cast<uint32_t>(data[offset + 9]) << 16);
  const uint8_t crcExtra = crcExtraForMsg(msgid);
  if(crcExtra == 0)
  {
    offset += frameLen;
    return false;
  }

  uint16_t crc = 0xFFFFu;
  for(size_t i = offset + 1; i < offset + 10 + payloadLen; i++)
  {
    crc = crcAccumulate(data[i], crc);
  }
  crc = crcAccumulate(crcExtra, crc);

  const uint16_t rxCrc = static_cast<uint16_t>(data[offset + 10 + payloadLen]) |
    (static_cast<uint16_t>(data[offset + 11 + payloadLen]) << 8);
  if(crc != rxCrc)
  {
    offset += frameLen;
    return false;
  }

  frame.msgid = msgid;
  frame.payloadLen = payloadLen;
  frame.payload = data + offset + 10;
  offset += frameLen;
  return true;
}

double pressureToAltitudeMeters(double pressurePa)
{
  if(pressurePa <= 1.0)
  {
    return 0.0;
  }
  return 44330.0 * (1.0 - std::pow(pressurePa / 101325.0, 0.190295));
}

void signalHandler(int)
{
  gRunning = false;
}

void printUsage(const char *argv0)
{
  std::cout
    << "Usage: " << argv0 << " [options]\n"
    << "  --imu-topic <topic>\n"
    << "  --mag-topic <topic>\n"
    << "  --pressure-topic <topic>\n"
    << "  --motor-topic <topic>\n"
    << "  --fc-host <ip>                (default 127.0.0.1)\n"
    << "  --fc-port <port>              (default 14560)\n"
    << "  --local-port <port>           (default 14540)\n"
    << "  --hil-rate <hz>               (default 250)\n"
    << "  --rc-rate <hz>                (default 50)\n"
    << "  --no-rc                       (disable bridge RC_CHANNELS publishing)\n"
    << "  --motor-max-rad-s <value>     (default 1000)\n"
    << "  --rc-roll <us>                (default 1500)\n"
    << "  --rc-pitch <us>               (default 1500)\n"
    << "  --rc-throttle <us>            (default 1000)\n"
    << "  --rc-yaw <us>                 (default 1500)\n"
    << "  --rc-aux1 <us>                (default 1000)\n"
    << "  --rc-aux2 <us>                (default 1000)\n"
    << "  --rc-aux3 <us>                (default 1000)\n"
    << "  --rc-aux4 <us>                (default 1000)\n"
    << "  --auto-arm-after <sec>        (default disabled, e.g. 4)\n"
    << "  --auto-arm-aux1 <us>          (default 1800)\n"
    << "  --help\n";
}

bool parseArgs(int argc, char **argv, Config& cfg, bool& wantsHelp)
{
  wantsHelp = false;
  auto requireValue = [&](int& i, std::string& out) -> bool {
    if(i + 1 >= argc)
    {
      std::cerr << "Missing value for " << argv[i] << "\n";
      return false;
    }
    out = argv[++i];
    return true;
  };

  auto parseInt = [&](const std::string& s, int& out) -> bool {
    try
    {
      out = std::stoi(s);
      return true;
    }
    catch(...)
    {
      return false;
    }
  };

  auto parseDouble = [&](const std::string& s, double& out) -> bool {
    try
    {
      out = std::stod(s);
      return true;
    }
    catch(...)
    {
      return false;
    }
  };

  for(int i = 1; i < argc; i++)
  {
    const std::string arg = argv[i];
    std::string value;

    if(arg == "--help")
    {
      printUsage(argv[0]);
      wantsHelp = true;
      return true;
    }
    if(arg == "--imu-topic")
    {
      if(!requireValue(i, cfg.imuTopic)) return false;
    }
    else if(arg == "--mag-topic")
    {
      if(!requireValue(i, cfg.magTopic)) return false;
    }
    else if(arg == "--pressure-topic")
    {
      if(!requireValue(i, cfg.pressureTopic)) return false;
    }
    else if(arg == "--motor-topic")
    {
      if(!requireValue(i, cfg.motorTopic)) return false;
    }
    else if(arg == "--fc-host")
    {
      if(!requireValue(i, cfg.fcHost)) return false;
    }
    else if(arg == "--fc-port")
    {
      int parsed = 0;
      if(!requireValue(i, value) || !parseInt(value, parsed)) return false;
      if(parsed <= 0 || parsed > 65535) return false;
      cfg.fcPort = static_cast<uint16_t>(parsed);
    }
    else if(arg == "--local-port")
    {
      int parsed = 0;
      if(!requireValue(i, value) || !parseInt(value, parsed)) return false;
      if(parsed <= 0 || parsed > 65535) return false;
      cfg.localPort = static_cast<uint16_t>(parsed);
    }
    else if(arg == "--hil-rate")
    {
      if(!requireValue(i, value) || !parseInt(value, cfg.hilRateHz)) return false;
    }
    else if(arg == "--rc-rate")
    {
      if(!requireValue(i, value) || !parseInt(value, cfg.rcRateHz)) return false;
    }
    else if(arg == "--no-rc")
    {
      cfg.sendRc = false;
    }
    else if(arg == "--motor-max-rad-s")
    {
      if(!requireValue(i, value) || !parseDouble(value, cfg.motorMaxRadS)) return false;
    }
    else if(arg == "--auto-arm-after")
    {
      if(!requireValue(i, value) || !parseDouble(value, cfg.autoArmAfterSec)) return false;
    }
    else if(arg == "--auto-arm-aux1")
    {
      int v = 0;
      if(!requireValue(i, value) || !parseInt(value, v)) return false;
      cfg.autoArmAux1Us = static_cast<uint16_t>(v);
    }
    else if(arg == "--rc-roll")
    {
      int v = 0;
      if(!requireValue(i, value) || !parseInt(value, v)) return false;
      cfg.rcChannels[0] = static_cast<uint16_t>(v);
    }
    else if(arg == "--rc-pitch")
    {
      int v = 0;
      if(!requireValue(i, value) || !parseInt(value, v)) return false;
      cfg.rcChannels[1] = static_cast<uint16_t>(v);
    }
    else if(arg == "--rc-throttle")
    {
      int v = 0;
      if(!requireValue(i, value) || !parseInt(value, v)) return false;
      cfg.rcChannels[2] = static_cast<uint16_t>(v);
    }
    else if(arg == "--rc-yaw")
    {
      int v = 0;
      if(!requireValue(i, value) || !parseInt(value, v)) return false;
      cfg.rcChannels[3] = static_cast<uint16_t>(v);
    }
    else if(arg == "--rc-aux1")
    {
      int v = 0;
      if(!requireValue(i, value) || !parseInt(value, v)) return false;
      cfg.rcChannels[4] = static_cast<uint16_t>(v);
    }
    else if(arg == "--rc-aux2")
    {
      int v = 0;
      if(!requireValue(i, value) || !parseInt(value, v)) return false;
      cfg.rcChannels[5] = static_cast<uint16_t>(v);
    }
    else if(arg == "--rc-aux3")
    {
      int v = 0;
      if(!requireValue(i, value) || !parseInt(value, v)) return false;
      cfg.rcChannels[6] = static_cast<uint16_t>(v);
    }
    else if(arg == "--rc-aux4")
    {
      int v = 0;
      if(!requireValue(i, value) || !parseInt(value, v)) return false;
      cfg.rcChannels[7] = static_cast<uint16_t>(v);
    }
    else
    {
      std::cerr << "Unknown option: " << arg << "\n";
      printUsage(argv[0]);
      return false;
    }
  }

  if(cfg.hilRateHz <= 0 || cfg.rcRateHz <= 0)
  {
    std::cerr << "Rates must be > 0\n";
    return false;
  }
  if(cfg.motorMaxRadS <= 0.0)
  {
    std::cerr << "motor-max-rad-s must be > 0\n";
    return false;
  }
  if(cfg.autoArmAfterSec < 0.0 && cfg.autoArmAfterSec != -1.0)
  {
    std::cerr << "auto-arm-after must be -1 (disabled) or >= 0\n";
    return false;
  }

  return true;
}

class Bridge
{
public:
  explicit Bridge(Config cfg): cfg_(std::move(cfg))
  {
    startTime_ = Clock::now();
  }

  ~Bridge()
  {
    if(sock_ >= 0)
    {
      ::close(sock_);
      sock_ = -1;
    }
  }

  bool init()
  {
    if(!node_.Subscribe(cfg_.imuTopic, &Bridge::onImu, this))
    {
      std::cerr << "Failed to subscribe IMU topic: " << cfg_.imuTopic << "\n";
      return false;
    }
    if(!node_.Subscribe(cfg_.magTopic, &Bridge::onMag, this))
    {
      std::cerr << "Failed to subscribe mag topic: " << cfg_.magTopic << "\n";
      return false;
    }
    if(!node_.Subscribe(cfg_.pressureTopic, &Bridge::onPressure, this))
    {
      std::cerr << "Failed to subscribe pressure topic: " << cfg_.pressureTopic << "\n";
      return false;
    }

    motorPub_ = node_.Advertise<gz::msgs::Actuators>(cfg_.motorTopic);
    if(!motorPub_.Valid())
    {
      std::cerr << "Failed to advertise motor topic: " << cfg_.motorTopic << "\n";
      return false;
    }

    sock_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if(sock_ < 0)
    {
      std::perror("socket");
      return false;
    }

    int flags = fcntl(sock_, F_GETFL, 0);
    if(flags >= 0)
    {
      fcntl(sock_, F_SETFL, flags | O_NONBLOCK);
    }

    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port = htons(cfg_.localPort);
    if(::bind(sock_, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) < 0)
    {
      std::perror("bind");
      return false;
    }

    remote_.sin_family = AF_INET;
    remote_.sin_port = htons(cfg_.fcPort);
    if(::inet_pton(AF_INET, cfg_.fcHost.c_str(), &remote_.sin_addr) != 1)
    {
      std::cerr << "Invalid fc host: " << cfg_.fcHost << "\n";
      return false;
    }

    std::cout
      << "Bridge ready\n"
      << "  IMU topic: " << cfg_.imuTopic << "\n"
      << "  MAG topic: " << cfg_.magTopic << "\n"
      << "  Pressure topic: " << cfg_.pressureTopic << "\n"
      << "  Motor topic: " << cfg_.motorTopic << "\n"
      << "  UDP local->remote: " << cfg_.localPort << " -> " << cfg_.fcHost << ":" << cfg_.fcPort << "\n"
      << "  RC source: " << (cfg_.sendRc ? "bridge RC_CHANNELS" : "external MAVLink (QGC/other)") << "\n";

    return true;
  }

  void run()
  {
    using namespace std::chrono;
    const auto hilPeriod = microseconds(static_cast<int64_t>(1000000 / cfg_.hilRateHz));
    const auto rcPeriod = microseconds(static_cast<int64_t>(1000000 / cfg_.rcRateHz));

    auto nextHil = Clock::now();
    auto nextRc = Clock::now();

    while(gRunning.load())
    {
      pollIncomingActuators();

      const auto now = Clock::now();
      if(now >= nextHil)
      {
        sendHilSensor();
        nextHil += hilPeriod;
      }
      if(now >= nextRc)
      {
        if(cfg_.sendRc)
        {
          sendRcChannels();
        }
        nextRc += rcPeriod;
      }

      std::this_thread::sleep_for(milliseconds(1));
    }
  }

private:
  void onImu(const gz::msgs::IMU& msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sensors_.imuValid = true;
    sensors_.gyroX = msg.angular_velocity().x();
    sensors_.gyroY = msg.angular_velocity().y();
    sensors_.gyroZ = msg.angular_velocity().z();
    sensors_.accelX = msg.linear_acceleration().x();
    sensors_.accelY = msg.linear_acceleration().y();
    sensors_.accelZ = msg.linear_acceleration().z();
  }

  void onMag(const gz::msgs::Magnetometer& msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sensors_.magValid = true;
    sensors_.magX = msg.field_tesla().x();
    sensors_.magY = msg.field_tesla().y();
    sensors_.magZ = msg.field_tesla().z();
  }

  void onPressure(const gz::msgs::FluidPressure& msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sensors_.pressureValid = true;
    sensors_.pressurePa = msg.pressure();
  }

  void sendDatagram(const std::vector<uint8_t>& data)
  {
    if(data.empty()) return;
    const ssize_t sent = ::sendto(sock_, data.data(), data.size(), 0, reinterpret_cast<const sockaddr*>(&remote_), sizeof(remote_));
    if(sent < 0)
    {
      std::perror("sendto");
    }
  }

  void sendHilSensor()
  {
    SensorState s;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      s = sensors_;
    }

    if(!s.imuValid)
    {
      return;
    }

    std::vector<uint8_t> payload(65, 0);
    uint32_t fieldsUpdated = HIL_SENSOR_UPDATED_XACC | HIL_SENSOR_UPDATED_YACC | HIL_SENSOR_UPDATED_ZACC |
      HIL_SENSOR_UPDATED_XGYRO | HIL_SENSOR_UPDATED_YGYRO | HIL_SENSOR_UPDATED_ZGYRO;

    if(s.magValid)
    {
      fieldsUpdated |= HIL_SENSOR_UPDATED_XMAG | HIL_SENSOR_UPDATED_YMAG | HIL_SENSOR_UPDATED_ZMAG;
    }

    const double pressurePa = s.pressureValid ? s.pressurePa : 101325.0;
    fieldsUpdated |= HIL_SENSOR_UPDATED_ABS_PRESSURE | HIL_SENSOR_UPDATED_DIFF_PRESSURE |
      HIL_SENSOR_UPDATED_PRESSURE_ALT | HIL_SENSOR_UPDATED_TEMPERATURE;

    writeU64(payload, 0, monotonicMicros());
    writeF32(payload, 8, static_cast<float>(s.accelX));
    writeF32(payload, 12, static_cast<float>(s.accelY));
    writeF32(payload, 16, static_cast<float>(s.accelZ));
    writeF32(payload, 20, static_cast<float>(s.gyroX));
    writeF32(payload, 24, static_cast<float>(s.gyroY));
    writeF32(payload, 28, static_cast<float>(s.gyroZ));
    writeF32(payload, 32, static_cast<float>(s.magX));
    writeF32(payload, 36, static_cast<float>(s.magY));
    writeF32(payload, 40, static_cast<float>(s.magZ));
    writeF32(payload, 44, static_cast<float>(pressurePa));
    writeF32(payload, 48, 0.0f);
    writeF32(payload, 52, static_cast<float>(pressureToAltitudeMeters(pressurePa)));
    writeF32(payload, 56, static_cast<float>(s.temperatureC));
    writeU32(payload, 60, fieldsUpdated);
    payload[64] = 0;

    const auto frame = encodeMavlinkV2Frame(MAVLINK_MSG_HIL_SENSOR, 42, 1, txSequence_, payload.data(), payload.size());
    sendDatagram(frame);
  }

  void sendRcChannels()
  {
    const auto now = Clock::now();
    const double elapsedSec = std::chrono::duration_cast<std::chrono::duration<double>>(now - startTime_).count();
    auto channels = cfg_.rcChannels;
    if(cfg_.autoArmAfterSec >= 0.0 && elapsedSec >= cfg_.autoArmAfterSec)
    {
      channels[4] = cfg_.autoArmAux1Us;
    }

    std::vector<uint8_t> payload(42, 0);
    writeU32(payload, 0, static_cast<uint32_t>(monotonicMicros() / 1000ull));
    for(size_t i = 0; i < 18; i++)
    {
      writeU16(payload, 4 + i * 2, channels[i]);
    }
    payload[40] = 18;
    payload[41] = cfg_.rcRssi;

    const auto frame = encodeMavlinkV2Frame(MAVLINK_MSG_RC_CHANNELS, 42, 1, txSequence_, payload.data(), payload.size());
    sendDatagram(frame);
  }

  void publishMotorsFromHilActuators(const uint8_t *payload, uint8_t payloadLen)
  {
    if(payloadLen < 81)
    {
      return;
    }

    std::array<double, 4> motorVel{};
    for(size_t i = 0; i < motorVel.size(); i++)
    {
      float c = readF32(payload + 16 + i * 4);
      if(c < -1.f) c = -1.f;
      if(c > 1.f) c = 1.f;
      const double normalized = (static_cast<double>(c) + 1.0) * 0.5;
      motorVel[i] = normalized * cfg_.motorMaxRadS;
    }

    gz::msgs::Actuators msg;
    for(const double vel : motorVel)
    {
      msg.add_velocity(vel);
    }
    motorPub_.Publish(msg);
  }

  void pollIncomingActuators()
  {
    uint8_t buff[2048];
    while(true)
    {
      const ssize_t len = ::recvfrom(sock_, buff, sizeof(buff), 0, nullptr, nullptr);
      if(len <= 0)
      {
        break;
      }

      size_t offset = 0;
      while(offset < static_cast<size_t>(len))
      {
        const size_t before = offset;
        ParsedFrame frame;
        const bool ok = parseOneV2Frame(buff, static_cast<size_t>(len), offset, frame);
        if(!ok)
        {
          if(offset == before)
          {
            break;
          }
          continue;
        }
        if(frame.msgid == MAVLINK_MSG_HIL_ACTUATOR_CONTROLS)
        {
          publishMotorsFromHilActuators(frame.payload, frame.payloadLen);
        }
      }
    }
  }

  Config cfg_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher motorPub_;

  std::mutex mutex_;
  SensorState sensors_;

  int sock_ = -1;
  sockaddr_in remote_{};
  uint8_t txSequence_ = 0;
  Clock::time_point startTime_;
};

} // namespace

int main(int argc, char **argv)
{
  signal(SIGINT, signalHandler);
  signal(SIGTERM, signalHandler);

  Config cfg;
  bool wantsHelp = false;
  if(!parseArgs(argc, argv, cfg, wantsHelp))
  {
    return 1;
  }
  if(wantsHelp)
  {
    return 0;
  }

  Bridge bridge(cfg);
  if(!bridge.init())
  {
    return 2;
  }

  bridge.run();
  return 0;
}
