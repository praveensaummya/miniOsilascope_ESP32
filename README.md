# ESP32 oscilloscope UART receiver

The ESP32 listens on `Serial2` at 921600 baud, 8N1 and validates the
STM32F103 waveform frames before reporting capture statistics on USB
`Serial` at 115200 baud.

## Wiring

| STM32F103 | ESP32 Dev Module | Signal |
| --- | --- | --- |
| PB10 / USART3_TX | GPIO16 / UART2_RX | Waveform data |
| PB11 / USART3_RX | GPIO17 / UART2_TX | ESP32 commands and link-test reply path |
| GND | GND | Shared ground |

Both boards use 3.3 V logic. Do not connect a 5 V UART signal to the ESP32.

## Frame decoder

Each frame is 2057 bytes:

`AA 55 | 01 | gain-mask | 00 08 | CH1: 512 uint16 LE | CH2: 512 uint16 LE | XOR | 0D 0A`

The receiver requires packet type `0x01`, a 2048-byte payload, and only the
two defined gain-mask bits. XOR covers the six-byte header and all payload
bytes, excluding the checksum and CR/LF trailer. Samples are exposed in
`WaveformFrame.channel1` and `.channel2` after `WaveformFeedResult::FrameReady`.
The current main loop reports each valid frame's gain mask and per-channel
minimum, maximum, and average to the USB serial monitor. Invalid frame count
is reported while waiting for valid frames.

## Test the two-way UART connection

Flash the matching STM32 firmware, connect TX/RX crossed and share ground,
then open the ESP32 USB serial monitor at 115200 baud. Type `ping` and press
Enter. The ESP32 sends
`A5 5A 04 04 50 49 4E 47 10` over UART2 at 921600 baud. The STM32 validates
the packet and replies with opcode `0x84` and payload `PONG`; the ESP32 prints
`STM32 replied PONG: UART connection is working.` A timeout indicates the
request/reply did not arrive within three seconds.

The test command requires the return wire from ESP32 GPIO17 to STM32 PB11 in
addition to the STM32-to-ESP32 data wire on PB10/GPIO16. The STM32 defers the
short PONG response until an in-progress waveform DMA transmission is finished.

## Temporarily pause waveform capture

Enter `test on` in the same USB serial monitor to request test mode. The STM32
stops its ADC trigger and DMA, discards any pending sample blocks, and
acknowledges the request. The ESP32 then ignores waveform frames while test
mode is active; `ping` remains available to test both UART directions. Enter
`test off` to resume acquisition. The ESP32 waits for an STM32 acknowledgement
before changing its local mode and reports a timeout if the STM32 does not
respond within three seconds.

The STM32 CH340 console can independently test the reverse direction: open
that serial port at 115200 baud and enter `esp_ping`. The ESP32 automatically
answers a valid STM32 PING request with PONG over UART2.

Build/flash with PlatformIO for the `esp32dev` environment. Open the USB
serial monitor at 115200 baud to see receiver status.
