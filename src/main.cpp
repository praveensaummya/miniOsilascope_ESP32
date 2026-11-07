#include <Arduino.h>
#include <SPI.h>
#include <LovyanGFX.hpp>
#include <XPT2046_Touchscreen.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <cstring>
#include <Preferences.h>

// --- Hardware Pin Definitions ---
// SPI data pins (VSPI hardware): keep these fixed.
// CS/RST moved off boot-strapping / onboard-LED pins (GPIO15, GPIO2) to avoid boot/reset issues.
constexpr int TFT_DC  = 4;
constexpr int TFT_CS  = 5;   // was 15 (strapping pin - must be HIGH at boot)
constexpr int TFT_RST = 22;  // was 2 (strapping pin + often onboard LED)
constexpr int TFT_MISO = 19;
constexpr int TFT_MOSI = 23;
constexpr int TFT_CLK  = 18;
constexpr int TFT_LED  = 27;   // Backlight LED — wire display LED pin to GPIO27 (GPIO33 is used by CH2 pot)

// Touch Screen Pin Definition
constexpr int kTouchCsPin = 21; // T_CS

// --- LovyanGFX ILI9341 Display Driver (VSPI) ---
class LGFX : public lgfx::LGFX_Device {
    lgfx::Panel_ILI9341 _panel_instance;
    lgfx::Bus_SPI       _bus_instance;

public:
    LGFX(void) {
        // ---- SPI Bus Configuration (VSPI: GPIO18/19/23) ----
        {
            auto cfg = _bus_instance.config();
            cfg.spi_host = VSPI_HOST;     // VSPI bus
            cfg.spi_mode = 0;             // SPI mode 0
            cfg.freq_write = 40000000;    // 40 MHz write
            cfg.freq_read = 16000000;     // 16 MHz read
            cfg.spi_3wire = false;        // 4-wire SPI (MOSI + MISO)
            cfg.use_lock = true;          // mutex-protected SPI transactions
            cfg.dma_channel = 1;          // DMA channel 1
            cfg.pin_sclk = TFT_CLK;       // GPIO18
            cfg.pin_mosi = TFT_MOSI;      // GPIO23
            cfg.pin_miso = TFT_MISO;      // GPIO19
            cfg.pin_dc = TFT_DC;          // GPIO4
            _bus_instance.config(cfg);
            _panel_instance.setBus(&_bus_instance);
        }

        // ---- Panel Configuration (ILI9341, 240x320) ----
        {
            auto cfg = _panel_instance.config();
            cfg.pin_cs = TFT_CS;          // GPIO5
            cfg.pin_rst = TFT_RST;        // GPIO22
            cfg.pin_busy = -1;
            cfg.memory_width = 240;
            cfg.memory_height = 320;
            cfg.panel_width = 240;
            cfg.panel_height = 320;
            cfg.offset_x = 0;
            cfg.offset_y = 0;
            cfg.offset_rotation = 0;
            cfg.dummy_read_pixel = 8;
            cfg.dummy_read_bits = 1;
            cfg.readable = true;
            cfg.invert = false;
            cfg.rgb_order = false;
            _panel_instance.config(cfg);
        }

        setPanel(&_panel_instance);
    }
};

LGFX tft;
XPT2046_Touchscreen ts(kTouchCsPin);

// --- Protocol, Hardware Controls & State Variables ---
namespace {
// STM32 UART Pin Definitions
// NOTE: GPIO16/17 caused the display to go white when connected.
// GPIO16 is tied to SPI flash WP on many ESP32 modules -> moved to 25/26.
constexpr int kStm32RxPin = 25;  // was 16
constexpr int kStm32TxPin = 26;  // was 17
constexpr uint32_t kUartBaud = 921600;
constexpr size_t kFrameSize = 15;

// Dual-Row Potentiometer Pins (Connected to 30-Pin ESP32 ADC inputs)
constexpr int kPotTimebaseZoom = 34; // Pot 1, Sec A -> Horizontal Zoom / Timebase
constexpr int kPotTriggerPos   = 35; // Pot 1, Sec B -> Vertical Offset / Position
constexpr int kPotCh1Scale     = 32; // Pot 2, Sec A -> CH1 Vertical Gain/Scale
constexpr int kPotCh2Scale     = 33; // Pot 2, Sec B -> CH2 Vertical Gain/Scale

HardwareSerial ScopeUart(2);
uint8_t frameBuffer[kFrameSize];
size_t frameLength = 0;
uint32_t framesReceived = 0;
uint32_t checksumErrors = 0;

// Software switch to enable/disable the STM32 UART link (RX/TX).
// Set false to silence the STM link without rewiring. Toggle at runtime
// over USB Serial with: "stm on" / "stm off" / "stm status".
bool gStmLinkEnabled = true;

// Debug printing switch for RX frames and error rate.
// Default: OFF (silent). Toggle at runtime over USB Serial with: "dbg on" / "dbg off" / "dbg status".
// Value persists across reboots via NVS.
bool gDbgPrintEnabled = false;

// Status printing switch: enable/disable the "STATUS: ..." line every second.
// Default: ON (for debugging). Toggling OFF saves to NVS so it persists across reboots.
bool gStatusPrintEnabled = true;

// NVS handle for persistent settings
Preferences preferences;

// Synchronization between cores (Core 0 = UART reception, Core 1 = Display)
SemaphoreHandle_t xWaveformMutex = NULL;
TaskHandle_t uartTaskHandle = NULL;

// Parsed values
uint16_t currentCh1Val = 0;
uint16_t currentCh2Val = 0;

// Display/Plot Buffers for Waveform History (Width = 298 pixels)
constexpr int kPlotWidth = 298;
uint8_t ch1History[kPlotWidth];
uint8_t ch2History[kPlotWidth];
int plotIndex = 0;

// View Mode: 0 = Both Channels, 1 = CH1 Only, 2 = CH2 Only
int activeChannelView = 0; 

// Touch debounce timer
unsigned long lastTouchTime = 0;

// No-data timeout: if no valid frame received within this many ms, show "NO DATA"
constexpr unsigned long kNoDataTimeoutMs = 2000;
volatile unsigned long lastFrameTime = 0;  // volatile: written on Core 0, read on Core 1

uint32_t readLittleEndian16(const uint8_t* bytes) {
  return static_cast<uint16_t>(bytes[0])
      | (static_cast<uint16_t>(bytes[1]) << 8);
}

void processFrame() {
  uint8_t checksum = 0;
  for (size_t i = 0; i < kFrameSize - 1; ++i) {
    checksum = static_cast<uint8_t>(checksum + frameBuffer[i]);
  }

  if (checksum != frameBuffer[kFrameSize - 1]) {
    ++checksumErrors;
    return;
  }

  ++framesReceived;
  lastFrameTime = millis();  // record last valid frame time

  uint16_t ch1High = readLittleEndian16(&frameBuffer[6]);
  uint16_t ch2High = readLittleEndian16(&frameBuffer[10]);

  currentCh1Val = ch1High;
  currentCh2Val = ch2High;

  // Read the physical dual-potentiometers for real-time vertical scaling gain
  int pot1Val = analogRead(kPotCh1Scale); 
  int pot2Val = analogRead(kPotCh2Scale); 

  float ch1ScaleFactor = map(pot1Val, 0, 4095, 50, 300) / 100.0f;
  float ch2ScaleFactor = map(pot2Val, 0, 4095, 50, 300) / 100.0f;

  int centerBaseline = 85;
  int ch1ScaledOffset = (int)((ch1High - 512) * ch1ScaleFactor);
  int ch2ScaledOffset = (int)((ch2High - 512) * ch2ScaleFactor);

  xSemaphoreTake(xWaveformMutex, portMAX_DELAY);
  ch1History[plotIndex] = constrain(centerBaseline - ch1ScaledOffset, 28, 142);
  ch2History[plotIndex] = constrain(centerBaseline - ch2ScaledOffset, 28, 142);
  plotIndex = (plotIndex + 1) % kPlotWidth;
  xSemaphoreGive(xWaveformMutex);

  if (gDbgPrintEnabled && framesReceived % 10 == 0) {
    Serial.print("pkt="); Serial.print(framesReceived);
    Serial.print(" ch1h="); Serial.print(ch1High);
    Serial.print(" ch2h="); Serial.println(ch2High);
  }
}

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

  // Title bar — bright and visible
  tft.fillRect(0, 0, 320, 20, TFT_NAVY);
  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  tft.setTextSize(1);
  tft.setCursor(8, 4);
  tft.println("STM32 Dual-Channel Scope");

  // Plot area border — bright frame so you know display is alive
  tft.drawRect(3, 21, 310, 128, TFT_WHITE);

  // Touch Buttons — smaller, below plot area
  int btnY = 158;
  int btnH = 26;
  tft.fillRect(4,  btnY, 94,  btnH, TFT_BLUE);      // CH1
  tft.fillRect(108, btnY, 94,  btnH, TFT_MAGENTA); // CH2
  tft.fillRect(212, btnY, 104, btnH, TFT_DARKGREY); // BOTH

  tft.setTextColor(TFT_WHITE);
  tft.setTextSize(1);
  tft.setCursor(22, btnY + 8); tft.print("CH1");
  tft.setCursor(126, btnY + 8); tft.print("CH2");
  tft.setCursor(234, btnY + 8); tft.print("BOTH");
}

void handleTouchInput() {
  if (ts.touched()) {
    TS_Point p = ts.getPoint();
    
    // Map raw touch sensor coordinates to screen pixels (320x240 landscape)
    int screenX = map(p.y, 3800, 200, 0, 320);
    int screenY = map(p.x, 200, 3800, 0, 240);

    if (millis() - lastTouchTime > 300) { // Debounce
      lastTouchTime = millis();
      
      if (screenY >= 158 && screenY <= 184) {
        if (screenX >= 4 && screenX <= 98) {
          activeChannelView = 1; // CH1 Only
        } else if (screenX >= 108 && screenX <= 202) {
          activeChannelView = 2; // CH2 Only
        } else if (screenX >= 212 && screenX <= 316) {
          activeChannelView = 0; // Both
        }
        drawUIStatic();
      }
    }
  }
}

void redrawWaveformPlot() {
  // Clear plot area inside border only (keep border visible)
  tft.fillRect(5, 23, 306, 124, TFT_BLACK);

  // Draw bright grid center reference lines across full width
  tft.drawFastHLine(5, 85, 306, TFT_DARKGREY);
  tft.drawFastVLine(160, 23, 124, TFT_DARKGREY);

  // Draw "LIVE" indicator pulsing dot (top right of plot area)
  static bool blink = false;
  blink = !blink;
  if (millis() - lastFrameTime <= kNoDataTimeoutMs) {
    tft.fillCircle(290, 30, 4, blink ? TFT_GREEN : TFT_DARKGREEN);
  } else {
    tft.fillCircle(290, 30, 4, TFT_RED);
  }

  // No-data indicator: if no valid frame received within timeout, show "NO DATA"
  if (millis() - lastFrameTime > kNoDataTimeoutMs) {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.setTextSize(2);
    tft.setCursor(100, 70);
    tft.print("NO DATA");
    tft.setTextSize(1);
    tft.setCursor(80, 95);
    tft.print("Check STM32 TX/RX wiring");
    return;
  }

  // Read Timebase Zoom potentiometer (GPIO 34)
  int zoomPotVal = analogRead(kPotTimebaseZoom);
  int sampleStep = map(zoomPotVal, 0, 4095, 1, 4);

  // Snapshot shared waveform data under mutex (Core 0 writes, Core 1 reads)
  static uint8_t localCh1[kPlotWidth];
  static uint8_t localCh2[kPlotWidth];
  int localIndex;
  xSemaphoreTake(xWaveformMutex, portMAX_DELAY);
  memcpy(localCh1, ch1History, kPlotWidth);
  memcpy(localCh2, ch2History, kPlotWidth);
  localIndex = plotIndex;
  xSemaphoreGive(xWaveformMutex);

  // Render historical wave plot across the plot width with dynamic timebase zoom step
  for (int i = 0; i < kPlotWidth - sampleStep; i += sampleStep) {
    int idx1 = (localIndex + i) % kPlotWidth;
    int idx2 = (localIndex + i + sampleStep) % kPlotWidth;

    int x1 = 5 + i;
    int x2 = 5 + i + sampleStep;

    // Plot CH1 (Cyan - bright)
    if (activeChannelView == 0 || activeChannelView == 1) {
      int y1 = constrain(localCh1[idx1], 28, 142);
      int y2 = constrain(localCh1[idx2], 28, 142);
      tft.drawLine(x1, y1, x2, y2, TFT_CYAN);
    }

    // Plot CH2 (Magenta - bright)
    if (activeChannelView == 0 || activeChannelView == 2) {
      int y1 = constrain(localCh2[idx1], 28, 142);
      int y2 = constrain(localCh2[idx2], 28, 142);
      tft.drawLine(x1, y1, x2, y2, TFT_MAGENTA);
    }
  }

  // Display status text below buttons
  tft.fillRect(10, 205, 300, 30, TFT_BLACK);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.setCursor(10, 205);
  tft.print("Mode: ");
  if (activeChannelView == 1) tft.print("CH1 Only");
  else if (activeChannelView == 2) tft.print("CH2 Only");
  else tft.print("Both Channels");
  
  tft.setCursor(160, 205);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.print(" Frames: "); tft.print(framesReceived);
  
  tft.setCursor(240, 205);
  tft.setTextColor(TFT_RED, TFT_BLACK);
  tft.print(" Err: "); tft.print(checksumErrors);
}
}  // namespace

// ============ CORE 0: UART RECEPTION TASK (forward declaration) ============
void uartTask(void *pvParameters);

void setup() {
  Serial.begin(115200);

  // Initialize NVS (Non-Volatile Storage) for persistent settings
  preferences.begin("scope", true); // true = read-only initially
  // Read saved settings
  gDbgPrintEnabled = preferences.getBool("dbg_enable", false);
  gStatusPrintEnabled = preferences.getBool("status_print", true);  // default ON

  // Create mutex for shared waveform data (UART Core 0 <-> Display Core 1)
  xWaveformMutex = xSemaphoreCreateMutex();
  if (xWaveformMutex == NULL) {
    Serial.println("Failed to create waveform mutex!");
  }  
  pinMode(kPotTimebaseZoom, INPUT);
  pinMode(kPotTriggerPos, INPUT);
  pinMode(kPotCh1Scale, INPUT);
  pinMode(kPotCh2Scale, INPUT);

  // Initialize Display & Touch
  pinMode(TFT_LED, OUTPUT);
  digitalWrite(TFT_LED, HIGH);   // Turn backlight ON immediately

  tft.begin();
  tft.setRotation(1);            // Landscape mode (320x240)

  // Startup test pattern — confirms display controller is alive
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setTextSize(2);
  tft.setCursor(70, 60);
  tft.print("SCOPE READY");
  delay(800);
  tft.fillScreen(TFT_BLACK);

  ts.begin();
  ts.setRotation(1);

  drawUIStatic();

  // Initialize UART connection to STM32 BEFORE starting UART task (GPIO25/26)
  ScopeUart.begin(kUartBaud, SERIAL_8N1, kStm32RxPin, kStm32TxPin);

  // --- Create UART reception task on Core 0 ---
  xTaskCreatePinnedToCore(
    uartTask,      // task function
    "UART_Rx",     // name
    4096,          // stack size (bytes)
    NULL,          // parameter
    2,             // priority
    &uartTaskHandle,
    0              // Core 0
  );

  Serial.println("ESP32 dual-core oscilloscope ready (Core0=UART, Core1=Display)");
}

void loop() {
  // Core 1: Display & Touch only. UART reception runs independently on Core 0.
  handleTouchInput();
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.equalsIgnoreCase("stm on")) {
      gStmLinkEnabled = true;
      Serial.println("STM link: ENABLED");
    } else if (cmd.equalsIgnoreCase("stm off")) {
      gStmLinkEnabled = false;
      Serial.println("STM link: DISABLED");
    } else if (cmd.equalsIgnoreCase("stm status")) {
      Serial.print("STM link: ");
      Serial.println(gStmLinkEnabled ? "ENABLED" : "DISABLED");
    } else if (cmd.equalsIgnoreCase("status print on")) {
      gStatusPrintEnabled = true;
      preferences.putBool("status_print", gStatusPrintEnabled);
      Serial.println("STATUS printing: ON (persists across reboots)");
    } else if (cmd.equalsIgnoreCase("status print off")) {
      gStatusPrintEnabled = false;
      preferences.putBool("status_print", gStatusPrintEnabled);
      Serial.println("STATUS printing: OFF (persists across reboots)");
    } else if (cmd.equalsIgnoreCase("status print status")) {
      Serial.print("STATUS printing: ");
      Serial.println(gStatusPrintEnabled ? "ON" : "OFF");
    } else if (cmd.equalsIgnoreCase("dbg on")) {
      gDbgPrintEnabled = true;
      preferences.putBool("dbg_enable", gDbgPrintEnabled);
      Serial.println("Debug RX printing: ON");
    } else if (cmd.equalsIgnoreCase("dbg off")) {
      gDbgPrintEnabled = false;
      preferences.putBool("dbg_enable", gDbgPrintEnabled);
      Serial.println("Debug RX printing: OFF");
    } else if (cmd.equalsIgnoreCase("dbg status")) {
      Serial.print("Debug RX printing: ");
      Serial.println(gDbgPrintEnabled ? "ON" : "OFF");
    } else if (cmd.equalsIgnoreCase("help")) {
      Serial.println("Commands:");
      Serial.println("  stm on/off/status  - STM32 UART link switch");
      Serial.println("  dbg on/off/status  - RX frame & error rate debug printing (default: OFF)");
      Serial.println("  help               - Show this menu");
    }
  }

  redrawWaveformPlot();

  // Periodic UART status (every 1 second)
  static unsigned long lastStatusPrint = 0;
  if (millis() - lastStatusPrint > 1000) {
    lastStatusPrint = millis();
    if (gStatusPrintEnabled) {
      Serial.print("STATUS: frames=");
      Serial.print(framesReceived);
      Serial.print(" cksum_err=");
      Serial.print(checksumErrors);
      Serial.print(" last_frame_ms_ago=");
      Serial.print(millis() - lastFrameTime);
      Serial.print(" link=");
      Serial.println(gStmLinkEnabled ? "ON" : "OFF");
    }
  }

  delay(15); 
}

// ============ CORE 0: UART RECEPTION TASK ============
void uartTask(void *pvParameters) {
  Serial.println("UART task started on Core 0");
  for (;;) {
    // Fast-drain STM32 UART buffer safely without locking up (only when link enabled)
    if (gStmLinkEnabled) {
      while (ScopeUart.available() > 0) {
        receiveByte(static_cast<uint8_t>(ScopeUart.read()));
      }
    }
    // Yield to other tasks / watchdog
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}