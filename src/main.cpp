#include <Arduino.h>
#include <string.h>

#include "stm32_link.h"
#include "waveform_receiver.h"

namespace {
constexpr uint32_t kDebugBaud = 115200U;
constexpr uint32_t kScopeBaud = 921600U;
constexpr int kScopeRxPin = 16;
constexpr int kScopeTxPin = 17;
constexpr size_t kUartRxBufferBytes = 4096U;
constexpr uint32_t kPingTimeoutMs = 3000U;

WaveformFrame latestFrame;
uint32_t lastStatusMs;
uint32_t lastReportedFrameCount;
char consoleLine[16];
uint8_t consoleLineLength;
bool pingPending;
uint32_t pingSentMs;

void PrintFrameSummary() {
  uint16_t minCh1 = UINT16_MAX;
  uint16_t maxCh1 = 0U;
  uint16_t minCh2 = UINT16_MAX;
  uint16_t maxCh2 = 0U;
  uint32_t sumCh1 = 0U;
  uint32_t sumCh2 = 0U;

  for (uint16_t i = 0U; i < WAVEFORM_SAMPLES_PER_CHANNEL; ++i) {
    const uint16_t ch1 = latestFrame.channel1[i];
    const uint16_t ch2 = latestFrame.channel2[i];
    if (ch1 < minCh1) minCh1 = ch1;
    if (ch1 > maxCh1) maxCh1 = ch1;
    if (ch2 < minCh2) minCh2 = ch2;
    if (ch2 > maxCh2) maxCh2 = ch2;
    sumCh1 += ch1;
    sumCh2 += ch2;
  }

  Serial.printf("Frame %lu | gain=0x%02X | CH1 min/max/avg=%u/%u/%lu"
                " | CH2 min/max/avg=%u/%u/%lu\n",
                static_cast<unsigned long>(WaveformReceiver_GetValidFrameCount()),
                latestFrame.gainMask, minCh1, maxCh1,
                static_cast<unsigned long>(sumCh1 / WAVEFORM_SAMPLES_PER_CHANNEL),
                minCh2, maxCh2,
                static_cast<unsigned long>(sumCh2 / WAVEFORM_SAMPLES_PER_CHANNEL));
}

void SendPing() {
  const uint8_t frame[] = {
      0xA5U, 0x5AU, 0x04U, 0x04U, 'P', 'I', 'N', 'G',
      static_cast<uint8_t>(0x04U ^ 0x04U ^ 'P' ^ 'I' ^ 'N' ^ 'G')};
  Serial2.write(frame, sizeof(frame));
  Serial2.flush();
  pingPending = true;
  pingSentMs = millis();
  Serial.println("PING sent to STM32; waiting for PONG...");
}

void ProcessConsoleByte(char byte) {
  if (byte == '\r') {
    return;
  }
  if (byte != '\n') {
    if (consoleLineLength < sizeof(consoleLine) - 1U) {
      consoleLine[consoleLineLength++] = byte;
    }
    return;
  }

  consoleLine[consoleLineLength] = '\0';
  if (strcmp(consoleLine, "ping") == 0) {
    if (pingPending) {
      Serial.println("A ping is already waiting for a reply.");
    } else {
      SendPing();
    }
  } else if (consoleLineLength > 0U) {
    Serial.println("Unknown command. Enter ping to test the STM32 UART link.");
  }
  consoleLineLength = 0U;
}
}  // namespace

void setup() {
  Serial.begin(kDebugBaud);
  Serial2.setRxBufferSize(kUartRxBufferBytes);
  Serial2.begin(kScopeBaud, SERIAL_8N1, kScopeRxPin, kScopeTxPin);
  WaveformReceiver_Reset();

  Serial.println();
  Serial.println("Oscilloscope UART receiver ready.");
  Serial.println("Connect STM32 PB10 (USART3_TX) -> ESP32 GPIO16 (UART2_RX),");
  Serial.println("STM32 PB11 (USART3_RX) <- ESP32 GPIO17 (UART2_TX), and GND.");
  Serial.printf("Listening at %lu baud, 8N1.\n",
                static_cast<unsigned long>(kScopeBaud));
  Serial.println("Type ping in this USB serial monitor and press Enter to test the link.");
}

void loop() {
  while (Serial.available() > 0) {
    const int incoming = Serial.read();
    if (incoming >= 0) {
      ProcessConsoleByte(static_cast<char>(incoming));
    }
  }

  while (Serial2.available() > 0) {
    const int incoming = Serial2.read();
    if (incoming < 0) {
      break;
    }
    const uint8_t byte = static_cast<uint8_t>(incoming);
    if (Stm32Link_FeedReplyByte(byte) == Stm32ReplyResult::Pong &&
        pingPending) {
      pingPending = false;
      Serial.println("STM32 replied PONG: UART connection is working.");
    }
    if (WaveformReceiver_Feed(byte, &latestFrame) ==
        WaveformFeedResult::FrameReady) {
      PrintFrameSummary();
    }
  }

  const uint32_t now = millis();
  if (pingPending && now - pingSentMs >= kPingTimeoutMs) {
    pingPending = false;
    Serial.println(
        "STM32 PING timed out. Check TX/RX crossover, common GND, and baud rate.");
  }
  if (now - lastStatusMs >= 1000U) {
    lastStatusMs = now;
    const uint32_t validFrames = WaveformReceiver_GetValidFrameCount();
    if (validFrames == lastReportedFrameCount) {
      Serial.printf("Waiting for valid STM32 frames... invalid=%lu\n",
                    static_cast<unsigned long>(
                        WaveformReceiver_GetInvalidFrameCount()));
    }
    lastReportedFrameCount = validFrames;
  }
}
