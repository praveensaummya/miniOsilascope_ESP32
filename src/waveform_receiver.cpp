#include "waveform_receiver.h"

namespace {
enum class ParseState : uint8_t {
  HeaderAa,
  Header55,
  Type,
  Gain,
  LengthLow,
  LengthHigh,
  Payload,
  Checksum,
  TrailerCr,
  TrailerLf,
};

ParseState state = ParseState::HeaderAa;
uint8_t checksum = 0U;
uint16_t payloadIndex = 0U;
uint16_t payloadLength = 0U;
uint8_t receivedChecksum = 0U;
uint8_t trailerCr = 0U;
uint32_t validFrameCount = 0U;
uint32_t invalidFrameCount = 0U;

void RestartFromByte(uint8_t byte) {
  state = byte == 0xAAU ? ParseState::Header55 : ParseState::HeaderAa;
}
}  // namespace

void WaveformReceiver_Reset() {
  state = ParseState::HeaderAa;
  checksum = 0U;
  payloadIndex = 0U;
  payloadLength = 0U;
  receivedChecksum = 0U;
  trailerCr = 0U;
  validFrameCount = 0U;
  invalidFrameCount = 0U;
}

WaveformFeedResult WaveformReceiver_Feed(uint8_t byte, WaveformFrame *frame) {
  if (frame == nullptr) {
    return WaveformFeedResult::InvalidFrame;
  }

  switch (state) {
    case ParseState::HeaderAa:
      if (byte == 0xAAU) {
        state = ParseState::Header55;
      }
      break;

    case ParseState::Header55:
      if (byte == 0x55U) {
        checksum = 0xAAU ^ 0x55U;
        state = ParseState::Type;
      } else {
        state = byte == 0xAAU ? ParseState::Header55 : ParseState::HeaderAa;
      }
      break;

    case ParseState::Type:
      checksum ^= byte;
      if (byte != 0x01U) {
        ++invalidFrameCount;
        RestartFromByte(byte);
      } else {
        state = ParseState::Gain;
      }
      break;

    case ParseState::Gain:
      checksum ^= byte;
      if ((byte & 0xFCU) != 0U) {
        ++invalidFrameCount;
        RestartFromByte(byte);
      } else {
        frame->gainMask = byte;
        state = ParseState::LengthLow;
      }
      break;

    case ParseState::LengthLow:
      checksum ^= byte;
      payloadLength = byte;
      state = ParseState::LengthHigh;
      break;

    case ParseState::LengthHigh:
      checksum ^= byte;
      payloadLength |= static_cast<uint16_t>(byte) << 8U;
      if (payloadLength != WAVEFORM_PAYLOAD_SIZE) {
        ++invalidFrameCount;
        RestartFromByte(byte);
      } else {
        payloadIndex = 0U;
        state = ParseState::Payload;
      }
      break;

    case ParseState::Payload:
      checksum ^= byte;
      if (payloadIndex < WAVEFORM_SAMPLES_PER_CHANNEL * 2U) {
        const uint16_t sampleIndex = payloadIndex / 2U;
        uint16_t &sample = frame->channel1[sampleIndex];
        if ((payloadIndex & 1U) == 0U) {
          sample = byte;
        } else {
          sample |= static_cast<uint16_t>(byte) << 8U;
        }
      } else {
        const uint16_t channelIndex =
            (payloadIndex - WAVEFORM_SAMPLES_PER_CHANNEL * 2U) / 2U;
        uint16_t &sample = frame->channel2[channelIndex];
        if ((payloadIndex & 1U) == 0U) {
          sample = byte;
        } else {
          sample |= static_cast<uint16_t>(byte) << 8U;
        }
      }
      ++payloadIndex;
      if (payloadIndex == payloadLength) {
        state = ParseState::Checksum;
      }
      break;

    case ParseState::Checksum:
      receivedChecksum = byte;
      if (receivedChecksum != checksum) {
        ++invalidFrameCount;
        RestartFromByte(byte);
      } else {
        state = ParseState::TrailerCr;
      }
      break;

    case ParseState::TrailerCr:
      if (byte != 0x0DU) {
        ++invalidFrameCount;
        RestartFromByte(byte);
      } else {
        trailerCr = byte;
        state = ParseState::TrailerLf;
      }
      break;

    case ParseState::TrailerLf:
      if (byte != 0x0AU) {
        ++invalidFrameCount;
        RestartFromByte(byte);
      } else {
        (void)trailerCr;
        ++validFrameCount;
        state = ParseState::HeaderAa;
        return WaveformFeedResult::FrameReady;
      }
      break;
  }

  return WaveformFeedResult::None;
}

uint32_t WaveformReceiver_GetValidFrameCount() { return validFrameCount; }

uint32_t WaveformReceiver_GetInvalidFrameCount() {
  return invalidFrameCount;
}
