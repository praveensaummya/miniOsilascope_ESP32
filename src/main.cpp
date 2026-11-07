#define LGFX_USE_V1
#include <Arduino.h>
#include <LovyanGFX.hpp>

// --- 1. LovyanGFX Display & Touch Configuration (30-Pin ESP32) ---
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9341 _panel_instance;
  lgfx::Bus_SPI       _bus_instance;
  lgfx::Touch_XPT2046 _touch_instance; // Built-in touch driver for ILI9341 modules

public:
  LGFX(void) {
    // SPI Bus Setup
    auto cfg_bus = _bus_instance.config();
    cfg_bus.spi_host = VSPI_HOST;
    cfg_bus.spi_mode = 0;
    cfg_bus.freq_write = 40000000;
    cfg_bus.freq_read  = 16000000;
    cfg_bus.spi_3wire  = false;
    cfg_bus.use_lock   = true;
    cfg_bus.dma_channel = SPI_DMA_CH_AUTO;
    
    cfg_bus.pin_sclk = 18; // SCK
    cfg_bus.pin_miso = 19; // MISO (T_OUT)
    cfg_bus.pin_mosi = 23; // MOSI
    cfg_bus.pin_dc   = 2;  // Data/Command
    
    _bus_instance.config(cfg_bus);
    _panel_instance.setBus(&_bus_instance);

    // Panel Setup
    auto cfg_panel = _panel_instance.config();
    cfg_panel.pin_cs   = 15;
    cfg_panel.pin_rst  = 4;
    cfg_panel.pin_busy = -1;
    cfg_panel.panel_width  = 240;
    cfg_panel.panel_height = 320;
    cfg_panel.offset_x     = 0;
    cfg_panel.offset_y     = 0;
    cfg_panel.invert       = false;
    cfg_panel.rgb_order    = false;
    _panel_instance.config(cfg_panel);

    // Touch Controller Setup (XPT2046)
    auto cfg_touch = _touch_instance.config();
    cfg_touch.x_min      = 0;
    cfg_touch.x_max      = 240;
    cfg_touch.y_min      = 0;
    cfg_touch.y_max      = 320;
    cfg_touch.pin_int    = -1;
    cfg_touch.pin_cs     = 21; // Touch Chip Select (T_CS)
    cfg_touch.bus_shared = true;
    cfg_touch.freq       = 2500000;
    _touch_instance.config(cfg_touch);
    _panel_instance.setTouch(&_touch_instance);

    setPanel(&_panel_instance);
  }
};

LGFX tft;

// --- 2. Protocol & State Variables ---
namespace {
constexpr int kStm32RxPin = 16;
constexpr int kStm32TxPin = 17;
constexpr uint32_t kUartBaud = 921600;
constexpr size_t kFrameSize = 15;

HardwareSerial ScopeUart(2);
uint8_t frameBuffer[kFrameSize];
size_t frameLength = 0;
uint32_t framesReceived = 0;
uint32_t checksumErrors = 0;

// Parsed values
uint16_t currentCh1Val = 0;
uint16_t currentCh2Val = 0;

// Display/Plot Buffers for Waveform History (Width = 298 pixels to fit inside the box)
constexpr int kPlotWidth = 298;
uint8_t ch1History[kPlotWidth];
uint8_t ch2History[kPlotWidth];
int plotIndex = 0;

// View Mode: 0 = Both Channels, 1 = CH1 Only, 2 = CH2 Only
int activeChannelView = 0; 

// Touch debounce timer
unsigned long lastTouchTime = 0;

uint32_t readLittleEndian32(const uint8_t* bytes) {
  return static_cast<uint32_t>(bytes[0])
      | (static_cast<uint32_t>(bytes[1]) << 8)
      | (static_cast<uint32_t>(bytes[2]) << 16)
      | (static_cast<uint32_t>(bytes[3]) << 24);
}

uint16_t readLittleEndian16(const uint8_t* bytes) {
  return static_cast<uint16_t>(bytes[0])
      | (static_cast<uint16_t>(bytes[1]) << 8);
}

void processFrame() {
  // Uses your original additive checksum
  uint8_t checksum = 0;
  for (size_t i = 0; i < kFrameSize - 1; ++i) {
    checksum = static_cast<uint8_t>(checksum + frameBuffer[i]);
  }

  if (checksum != frameBuffer[kFrameSize - 1]) {
    ++checksumErrors;
    return;
  }

  ++framesReceived;
  
  const uint32_t timestampUs = readLittleEndian32(&frameBuffer[2]);
  uint16_t ch1High = readLittleEndian16(&frameBuffer[6]);
  uint16_t ch2High = readLittleEndian16(&frameBuffer[10]);

  currentCh1Val = ch1High;
  currentCh2Val = ch2High;

  // Map 12-bit ADC (0-4095) to fit cleanly inside the 116-pixel high inner plotting window (Y: 28 to 142)
  ch1History[plotIndex] = map(ch1High, 0, 4095, 114, 28);
  ch2History[plotIndex] = map(ch2High, 0, 4095, 114, 28);

  plotIndex = (plotIndex + 1) % kPlotWidth;

  // Throttled debug print over USB (115200 baud)
  if (framesReceived % 100 == 0) {
    const uint16_t ch1Low = readLittleEndian16(&frameBuffer[8]);
    const uint16_t ch2Low = readLittleEndian16(&frameBuffer[12]);

    Serial.print("frames=");
    Serial.print(framesReceived);
    Serial.print(" timestamp_us=");
    Serial.print(timestampUs);
    Serial.print(" CH1=");
    Serial.print(ch1High);
    Serial.print('/');
    Serial.print(ch1Low);
    Serial.print(" CH2=");
    Serial.print(ch2High);
    Serial.print('/');
    Serial.print(ch2Low);
    Serial.print(" checksum_errors=");
    Serial.println(checksumErrors);
  }
}

// Robust state machine to maintain byte alignment and catch sync patterns cleanly
void receiveByte(uint8_t value) {
  if (frameLength == 0) {
    if (value == 0xA5) {
      frameBuffer[0] = value;
      frameLength = 1;
    }
    return;
  }

  if (frameLength == 1) {
    if (value == 0x5A) {
      frameBuffer[1] = value;
      frameLength = 2;
    } else {
      frameLength = (value == 0xA5) ? 1 : 0;
      if (frameLength == 1) {
        frameBuffer[0] = value;
      }
    }
    return;
  }

  frameBuffer[frameLength++] = value;
  
  if (frameLength == kFrameSize) {
    processFrame();
    frameLength = 0; 
  }
}

void drawUIStatic() {
  tft.fillScreen(TFT_BLACK);
  
  // Title bar
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(1);
  tft.setCursor(10, 5);
  tft.println("STM32 Dual-Channel Scope");

  // Plot Window Frame (Box from X:10 to 310, Y:25 to 145)
  tft.drawRect(10, 25, 300, 120, TFT_DARKGREY);

  // Touch Buttons at the bottom
  tft.fillRect(10, 160, 90, 35, TFT_BLUE);
  tft.fillRect(110, 160, 90, 35, TFT_MAGENTA);
  tft.fillRect(210, 160, 100, 35, TFT_DARKGREY);

  tft.setTextColor(TFT_WHITE);
  tft.setTextSize(1);
  tft.setCursor(25, 172); tft.print("CH 1");
  tft.setCursor(125, 172); tft.print("CH 2");
  tft.setCursor(225, 172); tft.print("BOTH");
}

void handleTouchInput() {
  int32_t x, y;
  if (tft.getTouch(&x, &y)) {
    if (millis() - lastTouchTime > 300) { // Debounce
      lastTouchTime = millis();
      
      // Check button regions (y between 160 and 195)
      if (y >= 160 && y <= 195) {
        if (x >= 10 && x <= 100) {
          activeChannelView = 1; // CH1 Only
        } else if (x >= 110 && x <= 200) {
          activeChannelView = 2; // CH2 Only
        } else if (x >= 210 && x <= 310) {
          activeChannelView = 0; // Both
        }
        drawUIStatic(); // Redraw interface layout on switch
      }
    }
  }
}

void redrawWaveformPlot() {
  // Clear plot area inside box
  tft.fillRect(11, 26, 298, 118, TFT_BLACK);

  // Draw grid center reference lines
  tft.drawFastHLine(11, 85, 298, 0x39C4); // Horizontal middle line
  tft.drawFastVLine(160, 26, 118, 0x39C4); // Vertical center line

  // Render historical wave plot across the plot width
  for (int i = 0; i < kPlotWidth - 1; i++) {
    int idx1 = (plotIndex + i) % kPlotWidth;
    int idx2 = (plotIndex + i + 1) % kPlotWidth;
    
    int x1 = 11 + i;
    int x2 = 12 + i;

    // Plot CH1 (Cyan)
    if (activeChannelView == 0 || activeChannelView == 1) {
      int y1 = constrain(ch1History[idx1], 28, 142);
      int y2 = constrain(ch1History[idx2], 28, 142);
      tft.drawLine(x1, y1, x2, y2, TFT_CYAN);
    }

    // Plot CH2 (Magenta)
    if (activeChannelView == 0 || activeChannelView == 2) {
      int y1 = constrain(ch2History[idx1], 28, 142);
      int y2 = constrain(ch2History[idx2], 28, 142);
      tft.drawLine(x1, y1, x2, y2, TFT_MAGENTA);
    }
  }

  // Display status text below buttons
  tft.fillRect(10, 205, 300, 30, TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(10, 205);
  tft.print("Mode: ");
  if (activeChannelView == 1) tft.print("CH1 Only");
  else if (activeChannelView == 2) tft.print("CH2 Only");
  else tft.print("Both Channels");
  
  tft.setCursor(160, 205);
  tft.print("Err: "); tft.print(checksumErrors);
}
}  // namespace

void setup() {
  Serial.begin(115200); // Kept at 115200 as requested
  
  // Initialize Display & Touch
  tft.init();
  tft.setRotation(1); // Landscape mode
  drawUIStatic();

  // Initialize UART connection to STM32
  ScopeUart.begin(kUartBaud, SERIAL_8N1, kStm32RxPin, kStm32TxPin);

  Serial.println("ESP32 oscilloscope receiver & display ready");
}

void loop() {
  while (ScopeUart.available() > 0) {
    receiveByte(static_cast<uint8_t>(ScopeUart.read()));
  }

  // Handle touch screen selection
  handleTouchInput();

  // Refresh waveform graph & status
  redrawWaveformPlot();

  delay(15); // ~60fps smooth loop cap
}