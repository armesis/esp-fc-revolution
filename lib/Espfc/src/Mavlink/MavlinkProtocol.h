#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace Espfc::Mavlink {

constexpr uint8_t STX_V1 = 0xFE;
constexpr uint8_t STX_V2 = 0xFD;
constexpr uint8_t INCOMPAT_FLAG_SIGNED = 0x01;
constexpr size_t MAX_PAYLOAD_LEN = 255;
constexpr size_t SIGNATURE_LEN = 13;

enum MessageId : uint32_t {
  MSG_HEARTBEAT = 0,
  MSG_SYS_STATUS = 1,
  MSG_PARAM_REQUEST_READ = 20,
  MSG_PARAM_REQUEST_LIST = 21,
  MSG_PARAM_VALUE = 22,
  MSG_PARAM_SET = 23,
  MSG_ATTITUDE = 30,
  MSG_RC_CHANNELS = 65,
  MSG_MANUAL_CONTROL = 69,
  MSG_COMMAND_INT = 75,
  MSG_COMMAND_ACK = 77,
  MSG_COMMAND_LONG = 76,
  MSG_HIL_ACTUATOR_CONTROLS = 93,
  MSG_HIL_SENSOR = 107,
  MSG_NAMED_VALUE_FLOAT = 251
};

enum MessageCrcExtra : uint8_t {
  MSG_HEARTBEAT_CRC = 50,
  MSG_SYS_STATUS_CRC = 124,
  MSG_PARAM_REQUEST_READ_CRC = 214,
  MSG_PARAM_REQUEST_LIST_CRC = 159,
  MSG_PARAM_VALUE_CRC = 220,
  MSG_PARAM_SET_CRC = 168,
  MSG_ATTITUDE_CRC = 39,
  MSG_RC_CHANNELS_CRC = 118,
  MSG_MANUAL_CONTROL_CRC = 243,
  MSG_COMMAND_INT_CRC = 158,
  MSG_COMMAND_ACK_CRC = 143,
  MSG_COMMAND_LONG_CRC = 152,
  MSG_HIL_ACTUATOR_CONTROLS_CRC = 47,
  MSG_HIL_SENSOR_CRC = 108,
  MSG_NAMED_VALUE_FLOAT_CRC = 170
};

constexpr uint16_t MAV_CMD_NAV_TAKEOFF = 22;
constexpr uint16_t MAV_CMD_COMPONENT_ARM_DISARM = 400;
constexpr uint16_t MAV_CMD_SET_MESSAGE_INTERVAL = 511;
constexpr uint16_t MAV_ARM_AUTHORIZATION_FORCE = 21196;

constexpr uint8_t MAV_RESULT_ACCEPTED = 0;
constexpr uint8_t MAV_RESULT_TEMPORARILY_REJECTED = 1;
constexpr uint8_t MAV_RESULT_DENIED = 2;
constexpr uint8_t MAV_RESULT_UNSUPPORTED = 3;

constexpr uint8_t MAV_PARAM_TYPE_REAL32 = 9;

constexpr uint32_t MAV_SYS_STATUS_SENSOR_3D_GYRO = 1u << 0;
constexpr uint32_t MAV_SYS_STATUS_SENSOR_3D_ACCEL = 1u << 1;
constexpr uint32_t MAV_SYS_STATUS_SENSOR_3D_MAG = 1u << 2;
constexpr uint32_t MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE = 1u << 3;
constexpr uint32_t MAV_SYS_STATUS_SENSOR_GPS = 1u << 5;

constexpr uint8_t MAV_MODE_FLAG_SAFETY_ARMED = 128;
constexpr uint8_t MAV_MODE_FLAG_MANUAL_INPUT_ENABLED = 64;
constexpr uint8_t MAV_MODE_FLAG_STABILIZE_ENABLED = 16;
constexpr uint8_t MAV_MODE_FLAG_GUIDED_ENABLED = 8;
constexpr uint8_t MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1;
constexpr uint8_t MAV_TYPE_QUADROTOR = 2;
constexpr uint8_t MAV_AUTOPILOT_GENERIC = 0;
constexpr uint8_t MAV_AUTOPILOT_PX4 = 12;
constexpr uint8_t MAV_STATE_STANDBY = 3;
constexpr uint8_t MAV_STATE_ACTIVE = 4;

// Encoded PX4 custom modes used for SITL/QGC UX compatibility.
constexpr uint32_t PX4_CUSTOM_MODE_AUTO_READY = (4u << 16) | (1u << 24);
constexpr uint32_t PX4_CUSTOM_MODE_AUTO_TAKEOFF = (4u << 16) | (2u << 24);
constexpr uint32_t PX4_CUSTOM_MODE_AUTO_LOITER = (4u << 16) | (3u << 24);

struct Frame
{
  uint8_t magic = STX_V2;
  uint8_t sequence = 0;
  uint8_t sysid = 0;
  uint8_t compid = 0;
  uint32_t msgid = 0;
  uint8_t payload_len = 0;
  std::array<uint8_t, MAX_PAYLOAD_LEN> payload{};
};

struct HeartbeatMessage
{
  uint32_t customMode = 0;
  uint8_t type = MAV_TYPE_QUADROTOR;
  uint8_t autopilot = MAV_AUTOPILOT_GENERIC;
  uint8_t baseMode = 0;
  uint8_t systemStatus = MAV_STATE_STANDBY;
};

struct SysStatusMessage
{
  uint32_t sensorsPresent = 0;
  uint32_t sensorsEnabled = 0;
  uint32_t sensorsHealth = 0;
  uint16_t load = 0;
  uint16_t voltageBattery = 0xFFFFu;
  int16_t currentBattery = -1;
  uint16_t dropRateComm = 0;
  uint16_t errorsComm = 0;
  uint16_t errorsCount1 = 0;
  uint16_t errorsCount2 = 0;
  uint16_t errorsCount3 = 0;
  uint16_t errorsCount4 = 0;
  int8_t batteryRemaining = -1;
};

struct AttitudeMessage
{
  uint32_t timeBootMs = 0;
  float roll = 0.f;
  float pitch = 0.f;
  float yaw = 0.f;
  float rollspeed = 0.f;
  float pitchspeed = 0.f;
  float yawspeed = 0.f;
};

struct ParamRequestListMessage
{
  uint8_t targetSystem = 0;
  uint8_t targetComponent = 0;
};

struct ParamRequestReadMessage
{
  int16_t paramIndex = -1;
  uint8_t targetSystem = 0;
  uint8_t targetComponent = 0;
  char paramId[16]{};
};

struct ParamSetMessage
{
  float paramValue = 0.f;
  uint8_t targetSystem = 0;
  uint8_t targetComponent = 0;
  char paramId[16]{};
  uint8_t paramType = MAV_PARAM_TYPE_REAL32;
};

struct ParamValueMessage
{
  float paramValue = 0.f;
  uint16_t paramCount = 0;
  uint16_t paramIndex = 0;
  char paramId[16]{};
  uint8_t paramType = MAV_PARAM_TYPE_REAL32;
};

struct HilSensorMessage
{
  uint64_t timeUsec = 0;
  float xacc = 0.f;
  float yacc = 0.f;
  float zacc = 0.f;
  float xgyro = 0.f;
  float ygyro = 0.f;
  float zgyro = 0.f;
  float xmag = 0.f;
  float ymag = 0.f;
  float zmag = 0.f;
  float absPressure = 0.f;
  float diffPressure = 0.f;
  float pressureAlt = 0.f;
  float temperature = 0.f;
  uint32_t fieldsUpdated = 0;
  uint8_t id = 0;
};

struct RcChannelsMessage
{
  uint32_t timeBootMs = 0;
  uint16_t channels[18]{};
  uint8_t chanCount = 0;
  uint8_t rssi = 0;
};

struct ManualControlMessage
{
  int16_t x = 0;
  int16_t y = 0;
  int16_t z = 0;
  int16_t r = 0;
  uint16_t buttons = 0;
  uint8_t target = 0;
};

struct CommandLongMessage
{
  float param1 = 0.f;
  float param2 = 0.f;
  float param3 = 0.f;
  float param4 = 0.f;
  float param5 = 0.f;
  float param6 = 0.f;
  float param7 = 0.f;
  uint16_t command = 0;
  uint8_t targetSystem = 0;
  uint8_t targetComponent = 0;
  uint8_t confirmation = 0;
};

struct CommandIntMessage
{
  float param1 = 0.f;
  float param2 = 0.f;
  float param3 = 0.f;
  float param4 = 0.f;
  int32_t x = 0;
  int32_t y = 0;
  float z = 0.f;
  uint16_t command = 0;
  uint8_t targetSystem = 0;
  uint8_t targetComponent = 0;
  uint8_t frame = 0;
  uint8_t current = 0;
  uint8_t autoContinue = 0;
};

struct CommandAckMessage
{
  uint16_t command = 0;
  uint8_t result = MAV_RESULT_UNSUPPORTED;
  uint8_t progress = 0;
  int32_t resultParam2 = 0;
  uint8_t targetSystem = 0;
  uint8_t targetComponent = 0;
};

struct NamedValueFloatMessage
{
  uint32_t timeBootMs = 0;
  float value = 0.f;
  char name[10]{};
};

struct HilActuatorControlsMessage
{
  uint64_t timeUsec = 0;
  uint64_t flags = 0;
  float controls[16]{};
  uint8_t mode = 0;
};

inline uint16_t readU16(const uint8_t* p)
{
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t readU32(const uint8_t* p)
{
  return static_cast<uint32_t>(p[0]) |
         (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

inline uint64_t readU64(const uint8_t* p)
{
  return static_cast<uint64_t>(readU32(p)) |
         (static_cast<uint64_t>(readU32(p + 4)) << 32);
}

inline float readF32(const uint8_t* p)
{
  float out = 0.f;
  std::memcpy(&out, p, sizeof(out));
  return out;
}

inline int16_t readI16(const uint8_t* p)
{
  return static_cast<int16_t>(readU16(p));
}

inline void writeU16(uint8_t* p, uint16_t v)
{
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void writeI16(uint8_t* p, int16_t v)
{
  writeU16(p, static_cast<uint16_t>(v));
}

inline void writeU32(uint8_t* p, uint32_t v)
{
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
  p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline void writeU64(uint8_t* p, uint64_t v)
{
  writeU32(p, static_cast<uint32_t>(v & 0xFFFFFFFFull));
  writeU32(p + 4, static_cast<uint32_t>((v >> 32) & 0xFFFFFFFFull));
}

inline void writeF32(uint8_t* p, float v)
{
  std::memcpy(p, &v, sizeof(v));
}

bool getCrcExtra(uint32_t msgid, uint8_t& crcExtra);

uint16_t crcAccumulate(uint8_t data, uint16_t crc);

uint16_t crcCalculate(const uint8_t* data, size_t len);

}
