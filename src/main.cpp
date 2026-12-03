// KCP fuel gauge + gear display - Waveshare ESP32-S3-Touch-AMOLED-1.75, 466 x 466 round
// Built on the KCP gear display sketch: same display, touch (CST92xx), CAN (TWAI, 500 kbit/s),
// MaxxECU 0x700 decoding, fonts, brightness slider and burn-in shift.
//
// Single page, styled like the dashboard picture:
//   - fuel gauge round the edge (ticks, 0 - 1/4 - 1/2 - 3/4 - 1/1, glowing orange needle,
//     red zone that blinks below LOW_FUEL_PCT)
//   - FUEL + percentage above the middle
//   - gear in a box in the middle (digit while driving, P / R / N when selected)
//   - P R N D M row under the box, the active selector in orange
//   - drive mode word (STREET / SPORT / TRACK / DRAG) under that
// Tap the sun button at the bottom for the brightness slider.
//
// Needs next to this .ino:  kcp_fonts.h  and  kcp_small.h  (from the gear display sketch)
//
// Wiring - SN65HVD230 (3.3 V) CAN transceiver on header H2 (same as the gear display):
//   H2 3V3 -> VCC   H2 IO17 -> CTX   H2 IO16 -> CRX   H2 GND -> GND   CANH / CANL to the bus.

#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <Wire.h>
#include <math.h>
#include "TouchDrvCST.hpp"
#include "driver/twai.h"
#include "esp_task_wdt.h"

#include "kcp_fonts.h"
#include "kcp_small.h"

// --- DEBUG SERIAL ----------------------------------------------------------------
#define DEBUG_SERIAL 1   // 1 = bench (PC connected), 0 = silent in the car

#if DEBUG_SERIAL
  #define DBG(...)   Serial.printf(__VA_ARGS__)
  #define DBGLN(s)   Serial.println(s)
#else
  #define DBG(...)   do {} while (0)
  #define DBGLN(s)   do {} while (0)
#endif

// --- FUEL SETTINGS ---------------------------------------------------------------
#define FUEL_DEMO 0                    // 1 = fake sweeping fuel level (to look at the design on the bench)
constexpr float LOW_FUEL_PCT   = 12.0f;   // red zone + blinking below this
constexpr float FUEL_SMOOTH    = 0.06f;   // needle smoothing per redraw (lower = calmer, a sender is noisy)
constexpr unsigned long FUEL_TIMEOUT = 3000;   // no fuel frame for this long -> show "--"

// --- CAN -------------------------------------------------------------------------
constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_17;
constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_16;
#define CAN_MODE TWAI_MODE_NORMAL

// Same display package as the gear display (confirmed on the bus).
constexpr uint32_t CAN_ID_DISPLAY = 0x700;
constexpr uint8_t IDX_GEARBOX_MODE = 0;
constexpr uint8_t IDX_VSS_GEAR     = 1;
constexpr uint8_t IDX_DRIVE_MODE   = 2;
constexpr uint8_t IDX_TRANS_OIL    = 3;
constexpr uint8_t IDX_ENGINE_OIL   = 4;
constexpr uint8_t IDX_VSS_SPEED    = 5;

// Fuel level is NOT in the 0x700 frame. PROPOSED layout (set the same in the MaxxECU CAN
// transmit, or change ID / byte / scale to match where your fuel level really is):
//   value = raw * scale + offset, raw = 1 byte, or 2 bytes big-endian (len = 2)
constexpr uint32_t CAN_ID_FUEL = 0x702;
struct Sig { uint8_t byte; uint8_t len; float scale; float offset; };
constexpr Sig SIG_FUEL = { 0, 1, 1.0f, 0.0f };   // byte 0: fuel level in percent (0-100)

constexpr unsigned long CAN_TIMEOUT = 1000;

constexpr int8_t MODE_PARK    = 0;
constexpr int8_t MODE_REVERSE = 1;
constexpr int8_t MODE_NEUTRAL = 2;
constexpr int8_t MODE_DRIVE   = 4;
constexpr int8_t MODE_MANUAL  = 5;

// --- DISPLAY -------------------------------------------------------------------
constexpr int8_t LCD_CS    = 12;
constexpr int8_t LCD_SCLK  = 38;
constexpr int8_t LCD_SDIO0 = 4;
constexpr int8_t LCD_SDIO1 = 5;
constexpr int8_t LCD_SDIO2 = 6;
constexpr int8_t LCD_SDIO3 = 7;
constexpr int8_t LCD_RESET = 39;
constexpr int16_t LCD_W = 466;
constexpr int16_t LCD_H = 466;

Arduino_DataBus *bus = new Arduino_ESP32QSPI(LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);
Arduino_CO5300 *panel = new Arduino_CO5300(bus, LCD_RESET, 0, LCD_W, LCD_H, 6, 0, 0, 0);
Arduino_Canvas *gfx = new Arduino_Canvas(LCD_W, LCD_H, panel);

// --- TOUCH / BRIGHTNESS ----------------------------------------------------------
constexpr uint8_t BRIGHTNESS = 200;
constexpr int8_t TP_INT   = 11;
constexpr int8_t TP_RESET = 40;
constexpr int8_t I2C_SDA = 15;
constexpr int8_t I2C_SCL = 14;
constexpr uint8_t TOUCH_ADDR = 0x5A;
constexpr unsigned long TOUCH_RETRY_MS = 2000;

constexpr int16_t BRIGHTNESS_BUTTON_X = 233;   // bottom centre, in the gap of the gauge
constexpr int16_t BRIGHTNESS_BUTTON_Y = 418;
constexpr int16_t BRIGHTNESS_BUTTON_R = 22;
constexpr int16_t SLIDER_X1 = 70;
constexpr int16_t SLIDER_X2 = 396;
constexpr int16_t SLIDER_Y  = 300;
constexpr int16_t SLIDER_HIT = 45;
constexpr unsigned long BRIGHTNESS_UI_TIMEOUT = 3000;

TouchDrvCST92xx touch;
int16_t touchX[5] = {};
int16_t touchY[5] = {};
bool touchOk = false;
bool touchWasDown = false;
bool brightnessMenu = false;
bool brightnessUiDirty = true;
unsigned long brightnessLastTouch = 0;
uint8_t brightnessValue = BRIGHTNESS;

// burn-in shift (same as the gear display)
constexpr unsigned long SHIFT_PERIOD = 120000;
constexpr int8_t SHIFT_X[] = { 0, 3, 3, 0, -3, -3, -3, 0, 3 };
constexpr int8_t SHIFT_Y[] = { 0, 0, 3, 3, 3, 0, -3, -3, -3 };
int16_t ox = 0, oy = 0;
uint8_t shiftStep = 0;

// --- COLOURS ---------------------------------------------------------------------
constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}
constexpr uint16_t C_BLACK    = rgb(0, 0, 0);
constexpr uint16_t C_WHITE    = rgb(240, 240, 240);
constexpr uint16_t C_GREY     = rgb(140, 140, 140);
constexpr uint16_t C_DIM      = rgb(70, 70, 70);
constexpr uint16_t C_GREEN    = rgb(60, 220, 90);
constexpr uint16_t C_ORANGE   = rgb(255, 150, 0);
constexpr uint16_t C_RED      = rgb(255, 40, 30);
constexpr uint16_t C_RED_DIM  = rgb(105, 20, 18);
constexpr uint16_t C_YELLOW   = rgb(255, 210, 40);
constexpr uint16_t C_NEEDLE   = rgb(255, 85, 15);
constexpr uint16_t C_GLOW     = rgb(95, 32, 8);
constexpr uint16_t C_BOX      = rgb(20, 20, 20);
constexpr uint16_t C_RING     = rgb(45, 45, 45);

// --- LAYOUT ----------------------------------------------------------------------
constexpr int16_t CX = 233, CY = 233;
constexpr float A_START = -120.0f, A_END = 120.0f;   // gauge sweep, 0 = 12 o'clock, clockwise
constexpr int16_t BOX_HALF = 65;                     // gear box is 130 x 130

// --- LIVE VALUES -----------------------------------------------------------------
char gear = '-';
char gmode = '-';
int8_t driveModeRaw = -1;
int8_t gearboxModeRaw = -1;
unsigned long lastFrame = 0;
bool haveFrame = false;

float fuelRaw = 0;       // latest value from the bus, percent
float fuelShown = 0;     // smoothed value used for needle and number
unsigned long lastFuelMs = 0;
bool haveFuel = false;

unsigned long lastDraw = 0;
constexpr unsigned long DRAW_INTERVAL = 40;

// --- DECODING (same as the gear display) -----------------------------------------
char decodeGear(int8_t vssGear, int8_t gearboxMode) {
  switch (gearboxMode) {
    case MODE_PARK:    return 'P';
    case MODE_REVERSE: return 'R';
    case MODE_NEUTRAL: return 'N';
    default: break;
  }
  if (vssGear >= 1 && vssGear <= 8) return '0' + vssGear;
  if (vssGear == -1) return 'R';
  if (gearboxMode == MODE_DRIVE || gearboxMode == MODE_MANUAL) return '1';
  return '-';
}

char decodeDriveMode(int8_t driveMode) {
  switch (driveMode) {
    case 1:  return 'E';
    case 3:  return 'C';
    case 5:  return 'S';
    case 10: return 'R';
    default: return '-';
  }
}

const char *decodeDriveModeWord(int8_t driveMode) {
  switch (driveMode) {
    case 1:  return "STREET";
    case 3:  return "SPORT";
    case 5:  return "TRACK";
    case 10: return "DRAG";
    default: return "--";
  }
}

uint16_t modeColour(char m) {
  switch (m) {
    case 'E': return C_YELLOW;
    case 'C': return C_WHITE;
    case 'S': return C_ORANGE;
    case 'R': return C_RED;
    default:  return C_GREY;
  }
}

// index in the P R N D M row, -1 = unknown
int selectorIndex(int8_t gearboxMode) {
  switch (gearboxMode) {
    case MODE_PARK:    return 0;
    case MODE_REVERSE: return 1;
    case MODE_NEUTRAL: return 2;
    case MODE_DRIVE:   return 3;
    case MODE_MANUAL:  return 4;
    default:           return -1;
  }
}

// --- TEXT HELPERS (same behaviour as the gear display) ------------------------------
void measure(const char *s, int16_t &x1, uint16_t &w) {
  int16_t y1; uint16_t h;
  gfx->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
}

// centred on cx / cy, burn-in shift added
void drawCentredMid(const GFXfont *f, const char *s, int16_t cx, int16_t cy, uint16_t c) {
  int16_t x1, y1; uint16_t w, h;
  gfx->setFont(f);
  gfx->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  gfx->setTextColor(c);
  gfx->setCursor(cx - (int16_t)w / 2 - x1 + ox, cy - y1 - (int16_t)h / 2 + oy);
  gfx->print(s);
}

// built-in font, centred on FINAL screen coordinates (no shift added)
void builtinMid(const char *s, uint8_t size, int16_t cx, int16_t cy, uint16_t c) {
  int16_t x1, y1; uint16_t w, h;
  gfx->setFont(nullptr);
  gfx->setTextSize(size);
  gfx->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  gfx->setTextColor(c);
  gfx->setCursor(cx - (int16_t)w / 2 - x1, cy - y1 - (int16_t)h / 2);
  gfx->print(s);
  gfx->setTextSize(1);
}

// --- GAUGE GEOMETRY ----------------------------------------------------------------
inline float pctToAngle(float p) { return A_START + (A_END - A_START) * p / 100.0f; }
inline float gx(float r, float a) { return CX + ox + r * sinf(a * DEG_TO_RAD); }
inline float gy(float r, float a) { return CY + oy - r * cosf(a * DEG_TO_RAD); }

void thickLine(float x0, float y0, float x1, float y1, float w, uint16_t col) {
  const float dx = x1 - x0, dy = y1 - y0;
  const float len = sqrtf(dx * dx + dy * dy);
  if (len < 0.01f) return;
  const float nx = -dy / len * w / 2, ny = dx / len * w / 2;
  gfx->fillTriangle(x0 + nx, y0 + ny, x0 - nx, y0 - ny, x1 + nx, y1 + ny, col);
  gfx->fillTriangle(x0 - nx, y0 - ny, x1 - nx, y1 - ny, x1 + nx, y1 + ny, col);
}

void arcBand(float r0, float r1, float a0, float a1, uint16_t col) {
  for (float a = a0; a < a1; a += 1.5f) {
    const float b = min(a + 1.8f, a1);
    gfx->fillTriangle(gx(r0, a), gy(r0, a), gx(r1, a), gy(r1, a), gx(r1, b), gy(r1, b), col);
    gfx->fillTriangle(gx(r0, a), gy(r0, a), gx(r1, b), gy(r1, b), gx(r0, b), gy(r0, b), col);
  }
}

void drawGauge(bool low, bool blink) {
  gfx->drawCircle(CX + ox, CY + oy, 231, C_RING);
  gfx->drawCircle(CX + ox, CY + oy, 230, C_RING);

  // red zone at the empty end
  arcBand(196, 206, pctToAngle(0), pctToAngle(LOW_FUEL_PCT), (low && blink) ? C_RED : C_RED_DIM);

  // ticks: minor every 2.5 %, major every 25 %
  for (int i = 0; i <= 40; i++) {
    const float p = i * 2.5f;
    const float a = pctToAngle(p);
    const bool major = (i % 10 == 0);
    if (major) thickLine(gx(188, a), gy(188, a), gx(214, a), gy(214, a), 6, p <= LOW_FUEL_PCT ? C_RED : C_WHITE);
    else       thickLine(gx(203, a), gy(203, a), gx(214, a), gy(214, a), 2, p <= LOW_FUEL_PCT ? C_RED_DIM : C_GREY);
  }

  // labels
  builtinMid("0", 2, gx(168, pctToAngle(0)), gy(168, pctToAngle(0)), C_RED);
  builtinMid("1/4", 2, gx(168, pctToAngle(25)), gy(168, pctToAngle(25)), C_WHITE);
  builtinMid("1/2", 2, gx(168, pctToAngle(50)), gy(168, pctToAngle(50)), C_WHITE);
  builtinMid("3/4", 2, gx(168, pctToAngle(75)), gy(168, pctToAngle(75)), C_WHITE);
  builtinMid("1/1", 2, gx(168, pctToAngle(100)), gy(168, pctToAngle(100)), C_WHITE);
}

void drawNeedle(float pct, bool fuelLive) {
  const float a = pctToAngle(constrain(pct, 0.0f, 100.0f));
  const float rIn = 155, rOut = 218, bw = 5.5f;
  const float nx = cosf(a * DEG_TO_RAD), ny = sinf(a * DEG_TO_RAD);
  if (fuelLive) {
    for (int g = 3; g >= 1; g--) {               // glow
      const float w = bw + g * 2.2f;
      gfx->fillTriangle(gx(rIn, a) + nx * w, gy(rIn, a) + ny * w,
                        gx(rIn, a) - nx * w, gy(rIn, a) - ny * w,
                        gx(rOut + g, a), gy(rOut + g, a), C_GLOW);
    }
  }
  gfx->fillTriangle(gx(rIn, a) + nx * bw, gy(rIn, a) + ny * bw,
                    gx(rIn, a) - nx * bw, gy(rIn, a) - ny * bw,
                    gx(rOut, a), gy(rOut, a), fuelLive ? C_NEEDLE : C_DIM);
}

// --- BRIGHTNESS UI -------------------------------------------------------------------
void drawBrightnessButton() {
  const int16_t x = BRIGHTNESS_BUTTON_X + ox;
  const int16_t y = BRIGHTNESS_BUTTON_Y + oy;
  gfx->drawCircle(x, y, BRIGHTNESS_BUTTON_R, C_GREY);
  const int16_t core = BRIGHTNESS_BUTTON_R * 3 / 10;
  const int16_t rayIn  = BRIGHTNESS_BUTTON_R * 5 / 10;
  const int16_t rayOut = BRIGHTNESS_BUTTON_R * 85 / 100;
  gfx->fillCircle(x, y, core, C_GREY);
  for (uint8_t i = 0; i < 8; ++i) {
    const float a = i * 0.785398163f;
    gfx->drawLine(x + (int16_t)(rayIn * cosf(a)),  y + (int16_t)(rayIn * sinf(a)),
                  x + (int16_t)(rayOut * cosf(a)), y + (int16_t)(rayOut * sinf(a)), C_GREY);
  }
}

void drawBrightnessOverlay() {
  gfx->fillRoundRect(35 + ox, 170 + oy, 396, 190, 24, C_BLACK);
  gfx->drawRoundRect(35 + ox, 170 + oy, 396, 190, 24, C_WHITE);
  gfx->setFont(nullptr);
  gfx->setTextSize(2);
  gfx->setTextColor(C_WHITE);
  gfx->setCursor(145 + ox, 215 + oy);
  gfx->print("BRIGHTNESS");

  gfx->fillRoundRect(SLIDER_X1 + ox, SLIDER_Y - 8 + oy, SLIDER_X2 - SLIDER_X1, 16, 8, C_GREY);
  const int16_t knobX = map(brightnessValue, 1, 255, SLIDER_X1, SLIDER_X2);
  gfx->fillRoundRect(SLIDER_X1 + ox, SLIDER_Y - 8 + oy, knobX - SLIDER_X1, 16, 8, C_WHITE);
  gfx->fillCircle(knobX + ox, SLIDER_Y + oy, 16, C_WHITE);

  char pct[8];
  snprintf(pct, sizeof(pct), "%u%%", (unsigned)((uint16_t)brightnessValue * 100 / 255));
  int16_t x1, y1; uint16_t w, h;
  gfx->getTextBounds(pct, 0, 0, &x1, &y1, &w, &h);
  gfx->setCursor(CX - (int16_t)w / 2 - x1 + ox, 335 + oy);
  gfx->print(pct);
  gfx->setTextSize(1);
}

bool pointInBrightnessButton(int16_t x, int16_t y) {
  const int16_t dx = x - BRIGHTNESS_BUTTON_X;
  const int16_t dy = y - BRIGHTNESS_BUTTON_Y;
  const int16_t r = BRIGHTNESS_BUTTON_R + 12;   // a bit forgiving
  return (dx * dx + dy * dy) <= (r * r);
}

bool pointInSlider(int16_t x, int16_t y) {
  return x >= (SLIDER_X1 - 20) && x <= (SLIDER_X2 + 20) &&
         y >= (SLIDER_Y - SLIDER_HIT) && y <= (SLIDER_Y + SLIDER_HIT);
}

void setBrightnessFromTouch(int16_t x) {
  x = constrain(x, SLIDER_X1, SLIDER_X2);
  brightnessValue = (uint8_t)map(x, SLIDER_X1, SLIDER_X2, 1, 255);
  panel->setBrightness(brightnessValue);
  brightnessLastTouch = millis();
  brightnessUiDirty = true;
}

// --- TOUCH -----------------------------------------------------------------------------
void touchBegin() {
  Wire.begin(I2C_SDA, I2C_SCL);
  pinMode(TP_RESET, OUTPUT);
  digitalWrite(TP_RESET, LOW);
  delay(50);
  digitalWrite(TP_RESET, HIGH);
  delay(300);   // the chip needs this on a cold power-up

  touch.setPins(TP_RESET, TP_INT);
  if (!touch.begin(Wire, TOUCH_ADDR, I2C_SDA, I2C_SCL)) {
    DBGLN("Touch initialization failed!");
    touchOk = false;
    return;
  }
  touch.setMaxCoordinates(LCD_W, LCD_H);
  touch.setMirrorXY(true, true);
  touchOk = true;
  DBGLN("Touch initialized");
}

void touchService() {
  if (!touchOk) return;

  const uint8_t points = touch.getPoint(touchX, touchY, touch.getSupportTouchPoint());
  const bool down = points > 0;

  if (down) {
    const int16_t x = touchX[0];
    const int16_t y = touchY[0];
    DBG("Touch: x=%d y=%d\n", x, y);
    brightnessLastTouch = millis();

    if (!brightnessMenu) {
      if (!touchWasDown && pointInBrightnessButton(x, y)) {
        brightnessMenu = true;
        brightnessUiDirty = true;
      }
    } else {
      if (!touchWasDown && pointInBrightnessButton(x, y)) {
        brightnessMenu = false;
        brightnessUiDirty = true;
      } else if (pointInSlider(x, y)) {
        setBrightnessFromTouch(x);
      }
    }
  }
  touchWasDown = down;

  if (brightnessMenu && millis() - brightnessLastTouch >= BRIGHTNESS_UI_TIMEOUT) {
    brightnessMenu = false;
    brightnessUiDirty = true;
  }
}

// --- SCREEN ----------------------------------------------------------------------------
void drawScreen(bool live, bool fuelLive) {
  const bool low = fuelLive && fuelShown < LOW_FUEL_PCT;
  const bool blink = (millis() / 400) % 2;
  char buf[16];

  gfx->fillScreen(C_BLACK);
  gfx->setTextSize(1);

  drawGauge(low, blink);
  drawNeedle(fuelShown, fuelLive);

  // FUEL + percentage
  drawCentredMid(&KcpSmall, "FUEL", CX, 112, C_ORANGE);
  if (fuelLive) snprintf(buf, sizeof buf, "%d", (int)roundf(fuelShown)); else strcpy(buf, "--");
  const uint16_t pc = !fuelLive ? C_GREY : (low ? (blink ? C_RED : C_RED_DIM) : C_WHITE);
  gfx->setFont(&KcpSmall);
  int16_t x1; uint16_t w;
  measure(buf, x1, w);
  drawCentredMid(&KcpSmall, buf, CX - 9, 152, pc);
  if (fuelLive) builtinMid("%", 2, CX + ox - 9 + (int16_t)w / 2 + 14, 152 + oy, pc);

  // gear box
  gfx->fillRoundRect(CX - BOX_HALF + ox, CY - BOX_HALF + oy, BOX_HALF * 2, BOX_HALF * 2, 12, C_BOX);
  gfx->drawRoundRect(CX - BOX_HALF + ox, CY - BOX_HALF + oy, BOX_HALF * 2, BOX_HALF * 2, 12, C_DIM);
  const char g = live ? gear : '-';
  char gs[2] = { g, 0 };
  if (g >= '0' && g <= '9') {
    drawCentredMid(&KcpNum, gs, CX, CY, C_WHITE);              // digit: big font from the gear display
  } else {
    // P / R / N / -  : built-in font so every letter exists.
    // If your KcpNum or KcpMode font has these letters, use drawCentredMid(&KcpMode, ...) instead.
    builtinMid(gs, 9, CX + ox, CY + oy, live ? C_WHITE : C_GREY);
  }

  // P R N D M row
  static const char SEL[5] = { 'P', 'R', 'N', 'D', 'M' };
  const int active = live ? selectorIndex(gearboxModeRaw) : -1;
  for (int i = 0; i < 5; i++) {
    char c[2] = { SEL[i], 0 };
    drawCentredMid(&KcpSmall, c, CX + (i - 2) * 38, 338, i == active ? C_ORANGE : C_DIM);
  }

  // drive mode word, or NO CAN
  if (live) drawCentredMid(&KcpSmall, decodeDriveModeWord(driveModeRaw), CX, 374, modeColour(gmode));
  else      drawCentredMid(&KcpSmall, "NO CAN", CX, 374, C_RED);

  if (!touchOk) drawCentredMid(&KcpSmall, "T!", CX, 62, C_RED);

  drawBrightnessButton();
  if (brightnessMenu) drawBrightnessOverlay();

  gfx->flush();
}

// --- CAN -------------------------------------------------------------------------------
void canBegin() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, CAN_MODE);
  g.rx_queue_len = 64;
  const twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = {};
  f.acceptance_code = 0;
  f.acceptance_mask = 0xFFFFFFFF;
  f.single_filter = true;

  if (twai_driver_install(&g, &t, &f) != ESP_OK) {
    DBGLN("TWAI install failed");
  } else if (twai_start() != ESP_OK) {
    DBGLN("TWAI start failed");
  } else {
    DBGLN("TWAI CAN started, 500 kbit/s");
  }
}

void canService() {
  static unsigned long last = 0;
  if (millis() - last < 500) return;
  last = millis();
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) return;
  if (st.state == TWAI_STATE_BUS_OFF) {
    DBGLN("[CAN] BUS OFF - starting recovery");
    twai_initiate_recovery();
  } else if (st.state == TWAI_STATE_STOPPED) {
    DBGLN("[CAN] STOPPED - starting");
    twai_start();
  }
}

void canRead() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    if (m.extd || m.rtr) continue;

    if (m.identifier == CAN_ID_FUEL) {
      const Sig &s = SIG_FUEL;
      if (s.byte + s.len <= m.data_length_code) {
        uint32_t raw = m.data[s.byte];
        if (s.len == 2) raw = (raw << 8) | m.data[s.byte + 1];
        fuelRaw = constrain(raw * s.scale + s.offset, 0.0f, 100.0f);
        lastFuelMs = millis();
        haveFuel = true;
        DBG("[FUEL] %.1f %%\n", fuelRaw);
      }
      continue;
    }

    if (m.identifier != CAN_ID_DISPLAY) continue;
    if (m.data_length_code < 6) continue;

    const uint8_t *d = m.data;
    const int8_t gearboxMode = (int8_t)d[IDX_GEARBOX_MODE];
    const int8_t vssGear = (int8_t)d[IDX_VSS_GEAR];
    const int8_t driveMode = (int8_t)d[IDX_DRIVE_MODE];

    gear = decodeGear(vssGear, gearboxMode);
    gmode = decodeDriveMode(driveMode);
    driveModeRaw = driveMode;
    gearboxModeRaw = gearboxMode;
    lastFrame = millis();
    haveFrame = true;

    DBG("[DECODE] gearbox=%d vssGear=%d driveMode=%d gear=%c mode=%c\n",
        gearboxMode, vssGear, driveMode, gear, gmode);
  }
}

// --- SETUP / LOOP ------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);   // never block on USB serial when no host is attached
  delay(500);
  DBGLN("");
  DBGLN("KCP fuel gauge + gear display");

  touchBegin();

  if (!gfx->begin()) {
    DBGLN("Display init failed - is PSRAM enabled?");
  }
  panel->setBrightness(brightnessValue);

  gfx->fillScreen(C_BLACK);
  gfx->setTextSize(1);
  drawCentredMid(&KcpSmall, "Build by", CX, 190, C_GREY);
  drawCentredMid(&KcpLogo, "KCP", CX, 265, C_WHITE);
  gfx->flush();

  canBegin();
  delay(1500);

  esp_task_wdt_add(NULL);
}

void loop() {
  esp_task_wdt_reset();

#if DEBUG_SERIAL
  static unsigned long lastHeartbeat = 0;
  if (millis() - lastHeartbeat >= 2000) {
    lastHeartbeat = millis();
    twai_status_info_t st;
    twai_get_status_info(&st);
    Serial.printf("[status] touch=%s canState=%d canRxErr=%u haveFrame=%s haveFuel=%s fuel=%.1f\n",
                  touchOk ? "ok" : "FAILED", (int)st.state, (unsigned)st.rx_error_counter,
                  haveFrame ? "yes" : "no", haveFuel ? "yes" : "no", fuelRaw);
  }
#endif

  // retry touch init if it failed at boot (cold start)
  static unsigned long lastTouchTry = 0;
  if (!touchOk && millis() - lastTouchTry > TOUCH_RETRY_MS) {
    lastTouchTry = millis();
    touchBegin();
  }

  canService();
  canRead();
  touchService();

  const unsigned long now = millis();
  const bool live = haveFrame && (now - lastFrame < CAN_TIMEOUT);
#if FUEL_DEMO
  fuelRaw = 50.0f + 50.0f * sinf(now / 4000.0f);
  const bool fuelLive = true;
#else
  const bool fuelLive = haveFuel && (now - lastFuelMs < FUEL_TIMEOUT);
#endif

  // burn-in shift
  static unsigned long lastShift = 0;
  bool shifted = false;
  if (now - lastShift >= SHIFT_PERIOD) {
    lastShift = now;
    shiftStep = (shiftStep + 1) % sizeof(SHIFT_X);
    ox = SHIFT_X[shiftStep];
    oy = SHIFT_Y[shiftStep];
    shifted = true;
  }

  if (now - lastDraw < DRAW_INTERVAL) return;

  // smooth the needle (snap to the first real value)
  static bool wasFuelLive = false;
  if (fuelLive) {
    if (!wasFuelLive) fuelShown = fuelRaw;
    else              fuelShown += (fuelRaw - fuelShown) * FUEL_SMOOTH;
  }
  wasFuelLive = fuelLive;

  static char lastGear = 0, lastMode = 0;
  static int8_t lastSel = -2;
  static int lastFuelTenth = -1;
  static bool lastLive = false, lastFuelLive = false, lastBlink = false, lastTouchOk = false, first = true;

  const bool low = fuelLive && fuelShown < LOW_FUEL_PCT;
  const bool blink = low && ((now / 400) % 2);
  const int fuelTenth = (int)(fuelShown * 10.0f);

  const bool changed = first || shifted || brightnessUiDirty ||
                       live != lastLive || fuelLive != lastFuelLive ||
                       gear != lastGear || gmode != lastMode || gearboxModeRaw != lastSel ||
                       fuelTenth != lastFuelTenth || blink != lastBlink || touchOk != lastTouchOk;
  if (changed) {
    lastLive = live; lastFuelLive = fuelLive;
    lastGear = gear; lastMode = gmode; lastSel = gearboxModeRaw;
    lastFuelTenth = fuelTenth; lastBlink = blink; lastTouchOk = touchOk;
    first = false;
    drawScreen(live, fuelLive);
    brightnessUiDirty = false;
    lastDraw = now;
  }
}
