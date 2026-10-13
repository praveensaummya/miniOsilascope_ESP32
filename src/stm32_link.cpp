#include "stm32_link.h"

namespace {
enum class ReplyState : uint8_t {
  HeaderA5,
  Header5A,
  Opcode,
  Length,
  Payload,
  Checksum,
};

ReplyState state = ReplyState::HeaderA5;
uint8_t checksum = 0U;
uint8_t payloadIndex = 0U;
uint8_t payload[4];

void Reset(uint8_t byte) {
  state = byte == 0xA5U ? ReplyState::Header5A : ReplyState::HeaderA5;
}
}  // namespace

Stm32ReplyResult Stm32Link_FeedReplyByte(uint8_t byte) {
  switch (state) {
    case ReplyState::HeaderA5:
      if (byte == 0xA5U) {
        state = ReplyState::Header5A;
      }
      break;
    case ReplyState::Header5A:
      if (byte == 0x5AU) {
        state = ReplyState::Opcode;
      } else {
        state = byte == 0xA5U ? ReplyState::Header5A : ReplyState::HeaderA5;
      }
      break;
    case ReplyState::Opcode:
      checksum = byte;
      if (byte != 0x84U) {
        Reset(byte);
        return Stm32ReplyResult::Invalid;
      }
      state = ReplyState::Length;
      break;
    case ReplyState::Length:
      checksum ^= byte;
      if (byte != sizeof(payload)) {
        Reset(byte);
        return Stm32ReplyResult::Invalid;
      }
      payloadIndex = 0U;
      state = ReplyState::Payload;
      break;
    case ReplyState::Payload:
      payload[payloadIndex++] = byte;
      checksum ^= byte;
      if (payloadIndex == sizeof(payload)) {
        state = ReplyState::Checksum;
      }
      break;
    case ReplyState::Checksum:
      state = ReplyState::HeaderA5;
      if (byte != checksum) {
        return Stm32ReplyResult::Invalid;
      }
      if (payload[0] == 'P' && payload[1] == 'O' && payload[2] == 'N' &&
          payload[3] == 'G') {
        return Stm32ReplyResult::Pong;
      }
      return Stm32ReplyResult::Invalid;
  }
  return Stm32ReplyResult::None;
}
