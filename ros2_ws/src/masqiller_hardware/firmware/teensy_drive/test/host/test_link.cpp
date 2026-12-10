// Firmware link codec (lib/masq_link) vs the host reference (masqiller_hardware/src/protocol.cpp). make -C test/host
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "masq_link.h"
#include "masqiller_hardware/protocol.hpp"

namespace hp = masqiller_hardware::protocol;
static int fails = 0, checks = 0;
#define CHECK(cond, ...) do { ++checks; if (!(cond)) { ++fails; std::printf("FAIL %s:%d  %s  ", __FILE__, __LINE__, #cond); \
  std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static int feed_fw(masq_link::Parser & p, const std::vector<uint8_t> & bytes, std::vector<std::vector<uint8_t>> * got = nullptr)
{
  int n = 0;
  for (uint8_t b : bytes) {
    if (p.push(b)) {
      ++n;
      if (got) {got->emplace_back(p.payload(), p.payload() + p.len()); got->back().insert(got->back().begin(), p.type());}
    }
  }
  return n;
}

int main()
{
  srand(7);
  // CRC
  for (int k = 0; k < 200; ++k) {
    std::vector<uint8_t> d(rand() % 64);
    for (auto & b : d) {b = rand() & 0xFF;}
    CHECK(hp::crc16(d.data(), d.size()) == masq_link::crc16(d.data(), d.size()), "crc mismatch");
  }
  // host CMD -> firmware
  {
    std::vector<hp::AxisCommand> cmds = {{0, 2, 1234.5f}, {1, 2, -99.25f}, {2, 0, 0.0f}, {3, 2, 3e4f}};
    auto fr = hp::encode_cmd(42, hp::CMD_ENABLE | 0x04, cmds);
    masq_link::Parser p;
    CHECK(feed_fw(p, fr) == 1, "fw parser: one CMD");
    uint8_t flags = 0, n = 0;
    masq_link::AxisCmd out[16];
    CHECK(p.type() == masq_link::CMD && p.seq() == 42, "type/seq");
    CHECK(masq_link::decode_cmd(p.payload(), p.len(), flags, out, n) && n == 4, "decode_cmd");
    CHECK(flags == (masq_link::CMD_ENABLE | masq_link::CMD_CLEAR_FAULTS), "flags 0x%02x", flags);
    for (int i = 0; i < 4; ++i) {CHECK(out[i].axis == cmds[i].axis && out[i].mode == cmds[i].mode && out[i].value == cmds[i].value, "axis %d", i);}
  }
  // host CONFIG / HOME -> firmware
  {
    auto fr = hp::encode_config(3, 100, {{0, 2000.f, 6000.f}, {3, 1500.f, 5000.f}});
    masq_link::Parser p;
    CHECK(feed_fw(p, fr) == 1, "CONFIG parsed");
    uint16_t wd = 0; uint8_t n = 0; masq_link::AxisCfg ac[16];
    CHECK(masq_link::decode_config(p.payload(), p.len(), wd, ac, n) && wd == 100 && n == 2 && ac[1].axis == 3 &&
      ac[1].max_acc == 5000.f, "decode_config");
    auto fh = hp::encode_home(4, 0x000F);
    uint16_t mask = 0;
    CHECK(feed_fw(p, fh) == 1 && masq_link::decode_home(p.payload(), p.len(), mask) && mask == 0x000F, "HOME");
  }
  // firmware STATE / ACK / PONG -> host
  {
    masq_link::AxisState ax[4];
    for (uint8_t i = 0; i < 4; ++i) {ax[i] = {i, static_cast<uint8_t>(0x01 | (i == 2 ? 0x40 : 0)), 10.5f * i, -3.25f * i, 1250.0f * i};}
    uint8_t buf[masq_link::MAX_FRAME];
    size_t n = masq_link::encode_state(77, 0x31, 11870, ax, 4, buf);
    hp::Parser hpar;
    hpar.feed(buf, n);
    auto f = hpar.pop();
    hp::StateMsg s;
    CHECK(f && hp::decode_state(*f, s), "host decodes fw STATE");
    CHECK(s.seq == 77 && s.status == 0x31 && s.vbat_mv == 11870 && s.axes.size() == 4, "STATE header");
    for (int i = 0; i < 4; ++i) {
      CHECK(s.axes[i].axis == i && s.axes[i].flags == ax[i].flags && s.axes[i].pos == ax[i].pos &&
        s.axes[i].vel == ax[i].vel && s.axes[i].effort == ax[i].effort, "STATE axis %d", i);
    }
    // the fw encoder output equals the host encoder output byte for byte
    hp::StateMsg ref; ref.seq = 77; ref.status = 0x31; ref.vbat_mv = 11870;
    for (int i = 0; i < 4; ++i) {ref.axes.push_back({ax[i].axis, ax[i].flags, ax[i].pos, ax[i].vel, ax[i].effort});}
    auto hb = hp::encode_state(ref);
    CHECK(hb == std::vector<uint8_t>(buf, buf + n), "STATE bytes identical");
    n = masq_link::encode_ack(5, masq_link::CMD, masq_link::ACK_BAD_LENGTH, buf);
    CHECK(std::vector<uint8_t>(buf, buf + n) == hp::encode_ack(5, hp::CMD, 4), "ACK bytes identical");
    n = masq_link::encode_pong(6, 1, 0, 4, buf);
    hpar.feed(buf, n);
    f = hpar.pop();
    CHECK(f && f->type == hp::PONG && f->payload.size() == 4 &&
      f->payload[0] >= hp::MIN_VERSION && f->payload[0] <= hp::VERSION, "PONG (fw v%d, host accepts v%d..v%d)",
      f ? f->payload[0] : 0, hp::MIN_VERSION, hp::VERSION);
  }
  // noise, a corrupted frame, a false SYNC0 and a frame hidden behind it
  {
    auto good = hp::encode_cmd(9, 1, {{0, 2, 5.f}});
    auto bad = hp::encode_cmd(10, 1, {{1, 2, 6.f}});
    bad[bad.size() - 3] ^= 0x55;                    // payload byte flipped -> CRC error
    std::vector<uint8_t> stream = {0x00, 0xA5, 0x13, 0xA5};
    stream.insert(stream.end(), bad.begin(), bad.end());
    stream.insert(stream.end(), {0xA5, 0x5A, 0xF5});   // header with an impossible length
    stream.insert(stream.end(), good.begin(), good.end());
    masq_link::Parser p;
    std::vector<std::vector<uint8_t>> got;
    const int k = feed_fw(p, stream, &got);
    CHECK(k == 1 && got[0][0] == masq_link::CMD, "only the good frame survives (got %d)", k);
    CHECK(p.crc_errors() >= 1, "crc error counted (%u)", p.crc_errors());
    // a frame whose payload contains A5 5A (false header) right behind a truncated frame start
    auto inner = hp::encode_cmd(11, 1, {{0, 2, 7.f}});
    std::vector<uint8_t> s2 = {0xA5, 0x5A, 0x08, 0x01, 0x00, 0x01};   // truncated (CRC never matches)
    s2.insert(s2.end(), inner.begin(), inner.end());
    s2.insert(s2.end(), 20, 0x00);                // padding to complete the bogus length
    s2.insert(s2.end(), good.begin(), good.end());
    masq_link::Parser p2;
    got.clear();
    const int k2 = feed_fw(p2, s2, &got);
    hp::Parser h2;
    h2.feed(s2.data(), s2.size());
    int hk = 0;
    while (h2.pop()) {++hk;}
    CHECK(k2 == hk, "same number of frames as the host parser (fw %d, host %d)", k2, hk);
  }
  std::printf("link: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
