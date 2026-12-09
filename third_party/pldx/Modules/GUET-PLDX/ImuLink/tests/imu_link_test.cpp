#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "ImuLink.hpp"

namespace {

using Parser = Pldx::AtomImu::PacketParser;
using Data = Pldx::AtomImu::Data;

void PutU40(uint8_t* bytes, uint64_t value) {
  for (size_t index = 0; index < 5U; ++index) {
    bytes[index] = static_cast<uint8_t>(value >> (index * 8U));
  }
}

void PutFloat(uint8_t* bytes, float value) {
  std::memcpy(bytes, &value, sizeof(value));
}

std::array<uint8_t, Parser::FRAME_SIZE> MakeFrame() {
  std::array<uint8_t, Parser::FRAME_SIZE> frame{};
  frame[0] = Parser::PREFIX;
  PutU40(frame.data() + 1U, 0x0ABCDEFF12ULL);
  PutU40(frame.data() + 6U, 0x0123456789ULL);
  PutFloat(frame.data() + 11U, 0.5F);
  PutFloat(frame.data() + 15U, 0.1F);
  PutFloat(frame.data() + 19U, -0.2F);
  PutFloat(frame.data() + 23U, 0.3F);
  PutFloat(frame.data() + 27U, 1.0F);
  PutFloat(frame.data() + 31U, 2.0F);
  PutFloat(frame.data() + 35U, 3.0F);
  PutFloat(frame.data() + 39U, 4.0F);
  PutFloat(frame.data() + 43U, 5.0F);
  PutFloat(frame.data() + 47U, 6.0F);
  PutFloat(frame.data() + 51U, 0.01F);
  PutFloat(frame.data() + 55U, 0.02F);
  PutFloat(frame.data() + 59U, 0.03F);
  frame[63] = Parser::CalculateCRC8(frame.data(), Parser::PAYLOAD_SIZE);
  return frame;
}

struct State {
  int count = 0;
  bool in_isr = false;
  Data data{};
};

}  // namespace

int main() {
  const uint8_t crc_vector[] = {0xFEU};
  assert(Parser::CalculateCRC8(crc_vector, sizeof(crc_vector)) == 0x5EU);

  const auto frame = MakeFrame();
  Data decoded{};
  assert(Parser::DecodeFrame(frame.data(), decoded));
  assert(decoded.time == 0x0ABCDEFF12ULL);
  assert(decoded.sync == 0x0123456789ULL);
  assert(decoded.quat_.q0 == 0.5F && decoded.gyro_.z == 3.0F);
  assert(decoded.accl_.x == 4.0F && decoded.eulr_.yaw == 0.03F);

  Data transform_input{};
  transform_input.quat_.q0 = 1.0F;
  transform_input.gyro_.x = 1.0F;
  transform_input.accl_.y = 1.0F;
  Pldx::AtomImu::Output transformed{};
  const float half_sqrt = std::sqrt(0.5F);
  assert(Pldx::AtomImu::Transform(
      transform_input,
      LibXR::Quaternion<float>(half_sqrt, 0.0F, 0.0F, half_sqrt), transformed));
  assert(std::abs(transformed.gyro.x()) < 1.0e-5F);
  assert(std::abs(transformed.gyro.y() - 1.0F) < 1.0e-5F);
  assert(std::abs(transformed.accl.x() + 1.0F) < 1.0e-5F);
  assert(std::abs(transformed.accl.y()) < 1.0e-5F);
  assert(std::abs(transformed.quaternion.w() - half_sqrt) < 1.0e-5F);
  assert(std::abs(transformed.quaternion.z() + half_sqrt) < 1.0e-5F);

  transform_input.quat_.q0 = 0.0F;
  assert(!Pldx::AtomImu::Transform(transform_input, LibXR::Quaternion<float>(),
                                   transformed));

  State state;
  const auto callback = Parser::Callback::Create(
      [](bool in_isr, State* state, const Data& data) {
        ++state->count;
        state->in_isr = in_isr;
        state->data = data;
      },
      &state);
  Parser parser(callback);

  parser.Feed({frame.data(), 13U});
  assert(state.count == 0);
  parser.Feed({frame.data() + 13U, frame.size() - 13U});
  assert(state.count == 1 && state.data.time == decoded.time);

  auto bad_crc = frame;
  bad_crc.back() ^= 0x01U;
  std::vector<uint8_t> stream{0x00, 0x12, 0xA4};
  stream.insert(stream.end(), bad_crc.begin(), bad_crc.end());
  stream.insert(stream.end(), frame.begin(), frame.end());
  parser.Feed({stream.data(), stream.size()}, true);
  assert(state.count == 2 && state.in_isr && state.data.sync == decoded.sync);

  auto bad_float = frame;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  PutFloat(bad_float.data() + 27U, nan);
  bad_float.back() =
      Parser::CalculateCRC8(bad_float.data(), Parser::PAYLOAD_SIZE);
  parser.Feed({bad_float.data(), bad_float.size()});
  assert(state.count == 2);

  for (const auto byte : frame) {
    parser.Feed({&byte, 1U});
  }
  assert(state.count == 3);
  return 0;
}
