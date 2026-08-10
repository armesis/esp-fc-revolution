// MAVLink frame parser / codec tests.
//
// The parser consumes bytes straight off a network socket, so it is the one
// piece of fork code with a genuinely untrusted input. These tests cover the
// encode -> parse round trip, CRC rejection, and resynchronisation after
// garbage.

#include <unity.h>

#include <cstring>
#include <vector>

#include "HostTest.h"
#include "Mavlink/MavlinkCodec.h"
#include "Mavlink/MavlinkParser.h"
#include "Mavlink/MavlinkProtocol.h"

using namespace Espfc::Mavlink;

namespace {

// Feed a byte buffer through the parser, return the number of frames recovered
// and the last one seen.
size_t feed(Parser& parser, const uint8_t* buf, size_t len, Frame& last)
{
  size_t frames = 0;
  for(size_t i = 0; i < len; i++)
  {
    Frame f;
    if(parser.parse(buf[i], f))
    {
      last = f;
      frames++;
    }
  }
  return frames;
}

}

void setUp() {}
void tearDown() {}

void test_heartbeat_round_trip()
{
  HeartbeatMessage msg;
  msg.customMode = 0x12345678u;
  msg.type = MAV_TYPE_QUADROTOR;
  msg.autopilot = MAV_AUTOPILOT_PX4;
  msg.baseMode = 0xC1;
  msg.systemStatus = MAV_STATE_ACTIVE;

  uint8_t buf[64];
  uint8_t seq = 7;
  const size_t len = encodeHeartbeat(msg, 42, 1, seq, buf, sizeof(buf));
  TEST_ASSERT_GREATER_THAN(0, len);

  Parser parser;
  Frame frame;
  TEST_ASSERT_EQUAL_UINT32(1, feed(parser, buf, len, frame));

  TEST_ASSERT_EQUAL_UINT32(MSG_HEARTBEAT, frame.msgid);
  TEST_ASSERT_EQUAL_UINT8(42, frame.sysid);
  TEST_ASSERT_EQUAL_UINT8(1, frame.compid);
  TEST_ASSERT_EQUAL_UINT8(7, frame.sequence);
}

void test_attitude_round_trip()
{
  AttitudeMessage msg;
  msg.timeBootMs = 123456u;
  msg.roll = 0.25f;
  msg.pitch = -0.5f;
  msg.yaw = 1.75f;
  msg.rollspeed = 0.1f;
  msg.pitchspeed = -0.2f;
  msg.yawspeed = 0.3f;

  uint8_t buf[64];
  uint8_t seq = 0;
  const size_t len = encodeAttitude(msg, 1, 1, seq, buf, sizeof(buf));
  TEST_ASSERT_GREATER_THAN(0, len);

  Parser parser;
  Frame frame;
  TEST_ASSERT_EQUAL_UINT32(1, feed(parser, buf, len, frame));
  TEST_ASSERT_EQUAL_UINT32(MSG_ATTITUDE, frame.msgid);
}

void test_sequence_increments_on_encode()
{
  HeartbeatMessage msg;
  uint8_t buf[64];
  uint8_t seq = 250;

  for(int i = 0; i < 10; i++)
  {
    TEST_ASSERT_GREATER_THAN(0, encodeHeartbeat(msg, 1, 1, seq, buf, sizeof(buf)));
  }
  // 250 + 10 wraps through 255 back to 4
  TEST_ASSERT_EQUAL_UINT8(4, seq);
}

void test_corrupt_payload_is_rejected()
{
  AttitudeMessage msg;
  msg.roll = 0.25f;

  uint8_t buf[64];
  uint8_t seq = 0;
  const size_t len = encodeAttitude(msg, 1, 1, seq, buf, sizeof(buf));
  TEST_ASSERT_GREATER_THAN(0, len);

  // Flip a bit in the payload; the CRC must catch it.
  buf[12] ^= 0x40;

  Parser parser;
  Frame frame;
  TEST_ASSERT_EQUAL_UINT32(0, feed(parser, buf, len, frame));
}

void test_truncated_frame_yields_nothing()
{
  AttitudeMessage msg;
  uint8_t buf[64];
  uint8_t seq = 0;
  const size_t len = encodeAttitude(msg, 1, 1, seq, buf, sizeof(buf));

  Parser parser;
  Frame frame;
  TEST_ASSERT_EQUAL_UINT32(0, feed(parser, buf, len - 1, frame));
}

void test_resyncs_after_plain_garbage()
{
  // Garbage containing no start-of-frame byte must not disturb the frame
  // that follows it.
  HeartbeatMessage msg;
  uint8_t buf[64];
  uint8_t seq = 3;
  const size_t len = encodeHeartbeat(msg, 1, 1, seq, buf, sizeof(buf));

  uint8_t stream[160];
  size_t n = 0;
  const uint8_t garbage[] = { 0x00, 0x55, 0xAA, 0x11, 0x22, 0x33 };
  for(size_t i = 0; i < sizeof(garbage); i++) stream[n++] = garbage[i];
  for(size_t i = 0; i < len; i++) stream[n++] = buf[i];

  Parser parser;
  Frame frame;
  TEST_ASSERT_EQUAL_UINT32(1, feed(parser, stream, n, frame));
  TEST_ASSERT_EQUAL_UINT32(MSG_HEARTBEAT, frame.msgid);
}

void test_recovers_after_false_start_byte()
{
  // A 0xFD in the noise makes the parser start reading a header that is not
  // there, and it will swallow the bytes that follow — including, here, the
  // whole of the next frame. That loss is inherent to a streaming parser
  // without lookahead and matches how pymavlink and the reference C library
  // behave, so it is not a bug.
  //
  // The false header here declares payload_len = 0xFE (254), so the parser
  // discards 9 + 254 + 2 = 265 bytes before it looks for a magic again. A
  // heartbeat frame is 21 bytes, so roughly the next 13 frames are lost. That
  // is the worst case and it is bounded — which is the property that matters.
  //
  // What *is* required is that the parser recovers afterwards rather than
  // wedging, and that it is still byte-aligned when it does.
  uint8_t stream[1024];
  size_t n = 0;
  const uint8_t garbage[] = { 0x00, 0xFD, 0xFE, 0x55, 0xAA, 0xFD, 0x01 };
  for(size_t i = 0; i < sizeof(garbage); i++) stream[n++] = garbage[i];

  constexpr int FRAME_COUNT = 30;
  uint8_t seq = 0;
  for(int i = 0; i < FRAME_COUNT; i++)
  {
    HeartbeatMessage msg;
    n += encodeHeartbeat(msg, 1, 1, seq, stream + n, sizeof(stream) - n);
  }

  Parser parser;
  Frame frame;
  const size_t recovered = feed(parser, stream, n, frame);

  // Recovered something, but not everything — the loss is real and bounded.
  TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, recovered);
  TEST_ASSERT_LESS_THAN_UINT32(FRAME_COUNT, recovered);
  TEST_ASSERT_EQUAL_UINT32(MSG_HEARTBEAT, frame.msgid);
  // Once resynced it stays aligned, so the final frame is always recovered.
  TEST_ASSERT_EQUAL_UINT8(FRAME_COUNT - 1, frame.sequence);
}

void test_back_to_back_frames()
{
  uint8_t stream[256];
  size_t n = 0;
  uint8_t seq = 0;

  for(int i = 0; i < 4; i++)
  {
    HeartbeatMessage msg;
    msg.customMode = static_cast<uint32_t>(i);
    n += encodeHeartbeat(msg, 1, 1, seq, stream + n, sizeof(stream) - n);
  }

  Parser parser;
  Frame frame;
  TEST_ASSERT_EQUAL_UINT32(4, feed(parser, stream, n, frame));
  TEST_ASSERT_EQUAL_UINT8(3, frame.sequence);
}


// --- MAVLink 2 payload truncation (issue M1) ------------------------------
//
// A v2 sender drops trailing zero bytes from the payload; the receiver must
// zero-extend before decoding. This byte stream was produced by pymavlink's
// reference v2 encoder and contains four messages, every one of them shorter
// than its full field definition:
//
//   HIL_SENSOR    62 bytes (full 65) - id and the high bytes of fields_updated
//   RC_CHANNELS   40 bytes (full 42) - rssi and the unused channels
//   COMMAND_LONG  20 bytes (full 33) - params 2..7 are zero
//   PARAM_SET     23 bytes (full 23)
//
// The decoders used to reject anything shorter than the full length, which
// silently dropped messages from every standards-compliant sender — pymavlink,
// PX4 and QGroundControl included. Only the hand-rolled Gazebo bridge, which
// emits full-length payloads, ever got through.
const uint8_t PYMAVLINK_V2_STREAM[] = {
  0xFD, 0x3E, 0x00, 0x00, 0x00, 0xFF, 0x01, 0x6B, 0x00, 0x00, 0x15, 0xCD,
  0x5B, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3E, 0x00, 0x00,
  0x00, 0xBF, 0x0A, 0xE8, 0x1C, 0x41, 0x0A, 0xD7, 0x23, 0x3C, 0x0A, 0xD7,
  0xA3, 0x3C, 0x8F, 0xC2, 0xF5, 0x3C, 0xCD, 0xCC, 0xCC, 0x3E, 0x00, 0x00,
  0x00, 0x00, 0xCD, 0xCC, 0x4C, 0x3E, 0x00, 0x50, 0x7D, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x80, 0x09, 0x43, 0x00, 0x00, 0xA8, 0x41, 0xFF, 0x1F,
  0x9E, 0xBD, 0xFD, 0x29, 0x00, 0x00, 0x01, 0xFF, 0x01, 0x41, 0x00, 0x00,
  0x07, 0x00, 0x00, 0x00, 0xDC, 0x05, 0xD2, 0x05, 0xB0, 0x04, 0xE6, 0x05,
  0x08, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x05, 0x79, 0xEB, 0xFD, 0x20, 0x00, 0x00, 0x02,
  0xFF, 0x01, 0x4C, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x90, 0x01, 0x01,
  0x01, 0xA2, 0xC3, 0xFD, 0x17, 0x00, 0x00, 0x03, 0xFF, 0x01, 0x17, 0x00,
  0x00, 0x00, 0x00, 0x80, 0x3F, 0x01, 0x01, 0x46, 0x43, 0x5F, 0x41, 0x4C,
  0x54, 0x5F, 0x45, 0x4E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x09,
  0xBD, 0x39,
};

void test_pymavlink_v2_stream_is_accepted()
{
  Parser parser;
  std::vector<Frame> frames;
  for(size_t i = 0; i < sizeof(PYMAVLINK_V2_STREAM); i++)
  {
    Frame f;
    if(parser.parse(PYMAVLINK_V2_STREAM[i], f)) frames.push_back(f);
  }
  TEST_ASSERT_EQUAL_UINT32(4, frames.size());

  HilSensorMessage hil;
  TEST_ASSERT_TRUE(decodeHilSensor(frames[0], hil));
  TEST_ASSERT_TRUE(frames[0].payload_len < 65);          // genuinely truncated
  TEST_ASSERT_EQUAL_UINT64(123456789ull, hil.timeUsec);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.25f, hil.xacc);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.5f, hil.yacc);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 9.80665f, hil.zacc);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1013.25f, hil.absPressure);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 137.5f, hil.pressureAlt);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 21.0f, hil.temperature);
  TEST_ASSERT_EQUAL_UINT8(0, hil.id);                    // truncated away -> zero

  RcChannelsMessage rc;
  TEST_ASSERT_TRUE(decodeRcChannels(frames[1], rc));
  TEST_ASSERT_TRUE(frames[1].payload_len < 42);
  TEST_ASSERT_EQUAL_UINT16(1500, rc.channels[0]);
  TEST_ASSERT_EQUAL_UINT16(1200, rc.channels[2]);
  TEST_ASSERT_EQUAL_UINT16(1800, rc.channels[4]);
  TEST_ASSERT_EQUAL_UINT8(5, rc.chanCount);
  TEST_ASSERT_EQUAL_UINT8(0, rc.rssi);                   // truncated away -> zero

  CommandLongMessage cmd;
  TEST_ASSERT_TRUE(decodeCommandLong(frames[2], cmd));
  TEST_ASSERT_TRUE(frames[2].payload_len < 33);
  TEST_ASSERT_EQUAL_UINT16(MAV_CMD_COMPONENT_ARM_DISARM, cmd.command);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, cmd.param1);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, cmd.param7);

  ParamSetMessage ps;
  TEST_ASSERT_TRUE(decodeParamSet(frames[3], ps));
  TEST_ASSERT_EQUAL_STRING("FC_ALT_EN", ps.paramId);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, ps.paramValue);
}

void test_payload_tail_is_zeroed_between_frames()
{
  // A long frame followed by a short one must not leak the long frame's
  // payload into the short frame's zero-extended tail.
  uint8_t stream[512];
  size_t n = 0;
  uint8_t seq = 0;

  AttitudeMessage att;
  att.roll = 1.0f; att.pitch = 1.0f; att.yaw = 1.0f;
  att.rollspeed = 1.0f; att.pitchspeed = 1.0f; att.yawspeed = 1.0f;
  att.timeBootMs = 0xFFFFFFFFu;
  n += encodeAttitude(att, 1, 1, seq, stream + n, sizeof(stream) - n);

  for(size_t i = 0; i < sizeof(PYMAVLINK_V2_STREAM); i++) stream[n++] = PYMAVLINK_V2_STREAM[i];

  Parser parser;
  std::vector<Frame> frames;
  for(size_t i = 0; i < n; i++)
  {
    Frame f;
    if(parser.parse(stream[i], f)) frames.push_back(f);
  }
  TEST_ASSERT_EQUAL_UINT32(5, frames.size());

  RcChannelsMessage rc;
  TEST_ASSERT_TRUE(decodeRcChannels(frames[2], rc));
  TEST_ASSERT_EQUAL_UINT8(0, rc.rssi);   // zero, not 0xFF from the attitude frame
}

void test_hil_sensor_decode()
{
  // HIL_SENSOR is inbound only, so build the frame by hand the way a
  // simulator would, then check the decoder agrees about field offsets.
  Frame frame;
  frame.msgid = MSG_HIL_SENSOR;
  frame.payload_len = 64;

  auto putFloat = [&](size_t offset, float v) {
    uint8_t tmp[4];
    std::memcpy(tmp, &v, 4);
    for(size_t i = 0; i < 4; i++) frame.payload[offset + i] = tmp[i];
  };

  const uint64_t t = 987654321ull;
  std::memcpy(frame.payload.data(), &t, 8);
  putFloat(8,  1.5f);   // xacc
  putFloat(12, -2.5f);  // yacc
  putFloat(16, 9.81f);  // zacc
  putFloat(20, 0.01f);  // xgyro
  putFloat(24, 0.02f);  // ygyro
  putFloat(28, 0.03f);  // zgyro
  putFloat(44, 1013.25f); // absPressure
  putFloat(52, 12.5f);  // pressureAlt

  HilSensorMessage msg;
  TEST_ASSERT_TRUE(decodeHilSensor(frame, msg));
  TEST_ASSERT_EQUAL_UINT64(t, msg.timeUsec);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.5f, msg.xacc);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -2.5f, msg.yacc);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 9.81f, msg.zacc);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.03f, msg.zgyro);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1013.25f, msg.absPressure);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 12.5f, msg.pressureAlt);
}

void test_parser_survives_random_noise()
{
  // Not a fuzzer, but enough to catch an out-of-bounds payload write:
  // MAX_PAYLOAD_LEN is 255 and the length byte is attacker-controlled.
  Parser parser;
  Frame frame;
  uint32_t rng = 0xDEADBEEFu;
  for(int i = 0; i < 200000; i++)
  {
    rng = rng * 1664525u + 1013904223u;
    parser.parse(static_cast<uint8_t>(rng >> 24), frame);
  }
  TEST_ASSERT_TRUE(true); // reaching here without a crash is the assertion
}

int main()
{
  HostTest::begin();

  UNITY_BEGIN();
  RUN_TEST(test_heartbeat_round_trip);
  RUN_TEST(test_attitude_round_trip);
  RUN_TEST(test_sequence_increments_on_encode);
  RUN_TEST(test_corrupt_payload_is_rejected);
  RUN_TEST(test_truncated_frame_yields_nothing);
  RUN_TEST(test_resyncs_after_plain_garbage);
  RUN_TEST(test_recovers_after_false_start_byte);
  RUN_TEST(test_back_to_back_frames);
  RUN_TEST(test_hil_sensor_decode);
  RUN_TEST(test_pymavlink_v2_stream_is_accepted);
  RUN_TEST(test_payload_tail_is_zeroed_between_frames);
  RUN_TEST(test_parser_survives_random_noise);
  return UNITY_END();
}
