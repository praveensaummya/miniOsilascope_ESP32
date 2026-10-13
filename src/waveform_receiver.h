#ifndef MINIOSCOPE_WAVEFORM_RECEIVER_H
#define MINIOSCOPE_WAVEFORM_RECEIVER_H

#include <stdint.h>

static constexpr uint16_t WAVEFORM_SAMPLES_PER_CHANNEL = 512U;
static constexpr uint16_t WAVEFORM_PAYLOAD_SIZE =
    WAVEFORM_SAMPLES_PER_CHANNEL * 2U * sizeof(uint16_t);
static constexpr uint16_t WAVEFORM_FRAME_SIZE =
    6U + WAVEFORM_PAYLOAD_SIZE + 3U;

struct WaveformFrame {
  uint8_t gainMask;
  uint16_t channel1[WAVEFORM_SAMPLES_PER_CHANNEL];
  uint16_t channel2[WAVEFORM_SAMPLES_PER_CHANNEL];
};

enum class WaveformFeedResult : uint8_t {
  None,
  FrameReady,
  InvalidFrame,
};

void WaveformReceiver_Reset();
WaveformFeedResult WaveformReceiver_Feed(uint8_t byte, WaveformFrame *frame);
uint32_t WaveformReceiver_GetValidFrameCount();
uint32_t WaveformReceiver_GetInvalidFrameCount();

#endif
