#include <gtest/gtest.h>

#include <cstring>

#include "masqiller_hardware/protocol.hpp"
#include "masqiller_hardware/transport.hpp"

using namespace masqiller_hardware;
using namespace masqiller_hardware::protocol;

TEST(Protocol, Crc16CcittFalseCheckValue)
{
  const char * s = "123456789";
  EXPECT_EQ(crc16(reinterpret_cast<const uint8_t *>(s), 9), 0x29B1);
}

TEST(Protocol, CmdRoundTripThroughParserWithGarbage)
{
  std::vector<AxisCommand> c = {{0, MODE_VELOCITY, 123.5f}, {3, MODE_POSITION, -42.f}};
  auto bytes = encode_cmd(7, CMD_ENABLE, c);
  std::vector<uint8_t> stream = {0x00, 0xA5, 0x13, 0xA5};   // garbage incl. a false sync
  stream.insert(stream.end(), bytes.begin(), bytes.end());
  Parser p;
  p.feed(stream.data(), 3);
  p.feed(stream.data() + 3, stream.size() - 3);
  auto f = p.pop();
  ASSERT_TRUE(f.has_value());
  uint8_t flags = 0;
  std::vector<AxisCommand> out;
  ASSERT_TRUE(decode_cmd(*f, flags, out));
  EXPECT_EQ(f->seq, 7);
  EXPECT_EQ(flags, CMD_ENABLE);
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[1].axis, 3);
  EXPECT_FLOAT_EQ(out[0].value, 123.5f);
  EXPECT_FLOAT_EQ(out[1].value, -42.f);
}

TEST(Protocol, CorruptedFrameRejected)
{
  StateMsg s;
  s.seq = 1;
  s.status = STATUS_HW_ESTOP;
  s.axes.push_back({2, AX_HOMED, 1.f, 2.f, 3.f});
  auto bytes = encode_state(s);
  bytes[8] ^= 0x40;
  Parser p;
  p.feed(bytes.data(), bytes.size());
  EXPECT_FALSE(p.pop().has_value());
  EXPECT_EQ(p.crc_errors(), 1u);
  // the next good frame still parses
  auto good = encode_state(s);
  p.feed(good.data(), good.size());
  auto f = p.pop();
  ASSERT_TRUE(f.has_value());
  StateMsg d;
  ASSERT_TRUE(decode_state(*f, d));
  EXPECT_EQ(d.status, STATUS_HW_ESTOP);
  EXPECT_FLOAT_EQ(d.axes[0].effort, 3.f);
}

TEST(Mock, WatchdogStopsWheelAndHomingZeroes)
{
  MockTransport m("t");
  m.add_axis(0, {0.05, 0.0, false});      // wheel
  m.add_axis(1, {0.05, 500.0, true});     // lift, unhomed, 500 counts above the switch
  m.open();
  m.write(encode_config(0, 500, {{0, 1000.f, 1e5f}, {1, 1000.f, 1e5f}}));
  m.write(encode_home(1, 1u << 1));
  m.write(encode_cmd(2, CMD_ENABLE, {{0, MODE_VELOCITY, 800.f}}));
  for (int i = 0; i < 40; ++i) {m.advance(0.01);}   // 0.4 s < watchdog
  std::vector<uint8_t> rx;
  m.write(encode_cmd(3, CMD_ENABLE, {{0, MODE_VELOCITY, 800.f}}));
  m.read(rx);
  Parser p;
  p.feed(rx.data(), rx.size());
  StateMsg st;
  bool got = false;
  while (auto f = p.pop()) {if (decode_state(*f, st)) {got = true;}}
  ASSERT_TRUE(got);
  EXPECT_GT(st.axes[0].vel, 700.f);
  for (int i = 0; i < 100; ++i) {m.advance(0.01);}   // 1 s without CMD -> watchdog
  rx.clear();
  // a STATE is only sent in reply to a CMD: send an empty CMD after checking via a 0-axis frame
  m.write(encode_cmd(4, 0, {}));
  m.read(rx);
  p.feed(rx.data(), rx.size());
  while (auto f = p.pop()) {decode_state(*f, st);}
  EXPECT_LT(std::abs(st.axes[0].vel), 1.f);
  EXPECT_TRUE(st.axes[1].flags & AX_HOMED);
  EXPECT_FLOAT_EQ(st.axes[1].pos, 0.f);
}
