#include <array>
#include <cstdio>
#include <cstdlib>
#include <span>

#include "ET08A.hpp"

namespace {

using ET08AProtocol::Frame;
using ET08AProtocol::LinkState;
using ET08AProtocol::SbusDecoder;

constexpr std::array<uint8_t, 25> WIRE_FRAME = {
    0x0f, 0xac, 0x00, 0xdf, 0xc4, 0xff, 0x0f, 0x80, 0x00,
    0x00, 0xf0, 0x7f, 0x08, 0xf8, 0x07, 0x40, 0xfe, 0x03,
    0x20, 0x00, 0x43, 0x5f, 0x9a, 0x00, 0x00};
constexpr std::array<uint16_t, 16> EXPECTED_CHANNELS = {
    172, 992, 1811, 2047, 0,   1,    1024, 1023,
    8,   255, 256,  511,  512, 1536, 2000, 1234};

void Expect(bool condition, const char* description) {
  if (!condition) {
    std::fprintf(stderr, "%s\n", description);
    std::exit(EXIT_FAILURE);
  }
}

unsigned int Feed(SbusDecoder& decoder, std::span<const uint8_t> bytes,
                  Frame& frame) {
  unsigned int accepted = 0;
  for (const uint8_t byte : bytes) {
    accepted += decoder.Push(byte, frame);
  }
  return accepted;
}

}  // namespace

int main() {
  SbusDecoder decoder;
  Frame frame;
  const std::span<const uint8_t> wire{WIRE_FRAME};
  Expect(!decoder.Push(0x75, frame), "ignored noise before frame header");
  Expect(Feed(decoder, wire.first(13), frame) == 0,
         "partial frame remains pending");
  Expect(Feed(decoder, wire.subspan(13), frame) == 1,
         "frame completes across reads");
  Expect(frame.channels == EXPECTED_CHANNELS,
         "all sixteen 11-bit channels decoded");
  Expect(frame.GetLinkState() == LinkState::ONLINE,
         "clean frame reports online");

  auto flagged = WIRE_FRAME;
  flagged[23] = 0x05;
  Expect(Feed(decoder, flagged, frame) == 1 && frame.channel_17 &&
             !frame.channel_18 && frame.GetLinkState() == LinkState::FRAME_LOST,
         "channel 17 and frame-lost flags decoded");
  flagged[23] = 0x0e;
  Expect(Feed(decoder, flagged, frame) == 1 && !frame.channel_17 &&
             frame.channel_18 && frame.frame_lost && frame.failsafe &&
             frame.GetLinkState() == LinkState::FAILSAFE,
         "channel 18 decoded and failsafe takes precedence");

  auto invalid = WIRE_FRAME;
  invalid[23] = 0x10;
  Expect(Feed(decoder, invalid, frame) == 0,
         "reject flags with reserved bits set");
  Expect(Feed(decoder, wire, frame) == 1, "resync after invalid flags");
  invalid = WIRE_FRAME;
  invalid.back() = 0xf0;
  Expect(Feed(decoder, invalid, frame) == 0, "reject invalid footer");
  Expect(Feed(decoder, wire, frame) == 1, "resync after invalid footer");

  Expect(Feed(decoder, wire.first(4), frame) == 0,
         "retain prefix before dropped byte");
  Expect(Feed(decoder, wire.subspan(5), frame) == 0,
         "dropped byte leaves incomplete frame");
  Expect(Feed(decoder, wire, frame) == 1,
         "resync with next header after dropped byte");
  Expect(Feed(decoder, wire.first(13), frame) == 0, "retain prefix before gap");
  decoder.Reset();
  Expect(Feed(decoder, wire.subspan(13), frame) == 0,
         "discard partial frame after gap");
  Expect(Feed(decoder, wire, frame) == 1 && frame.channels == EXPECTED_CHANNELS,
         "clean frame after gap restores channel data");
}
