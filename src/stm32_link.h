#ifndef MINIOSCOPE_STM32_LINK_H
#define MINIOSCOPE_STM32_LINK_H

#include <stdint.h>

enum class Stm32ReplyResult : uint8_t {
  None,
  Pong,
  Invalid,
};

Stm32ReplyResult Stm32Link_FeedReplyByte(uint8_t byte);

#endif
