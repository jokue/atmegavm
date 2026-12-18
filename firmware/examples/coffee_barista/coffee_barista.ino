// Barista Pro I2C - Coffee Machine Simulator for Arduino Uno / ATmega328P @ 16 MHz
// Zero external libraries required (uses only Wire.h + avr/pgmspace.h).
// Designed for atmegavm board: boards/arduino_coffee_barista.board
//
// Wiring:
//   I2C (A4=SDA, A5=SCL):
//     - 0x27: PCF8574 20x4 I2C LCD (telemetry & clock)
//     - 0x3C: SSD1306 128x64 OLED (animated barista UI)
//     - 0x50: AT24C32 I2C EEPROM (persistent cup counter, tank & favorite drink)
//     - 0x68: DS3231 RTC (real-time clock)
//   LEDs (active-high):
//     - D13 (PB5): PWR    - D9~ (PB1): HEAT (PWM)   - D8  (PB0): READY
//     - D6~ (PD6): BREW   - D5~ (PD5): STEAM (PWM)  - D3~ (PD3): WATER (PWM)
//   Controls (active-low, INPUT_PULLUP):
//     - D2  (PD2): DRINK button [1]  (next beverage)
//     - D4  (PD4): STR button   [2]  (aroma strength 1..3 beans, or refill when low)
//     - D7  (PD7): BREW button  [3]  (start / cancel brew)
//     - D12 (PB4): STEAM switch [4]  (toggle milk-frother steam wand)
//   Serial (115200 8N1): STATUS, DRINK, STR, BREW, REFILL, HELP

#include <Arduino.h>
#include <Wire.h>
#include <avr/pgmspace.h>
#include <stdint.h>
#include <string.h>

// --- Pin definitions ---
static const uint8_t PIN_LED_READY = 8;
static const uint8_t PIN_LED_HEAT  = 9;
static const uint8_t PIN_LED_PWR   = 13;
static const uint8_t PIN_LED_WATER = 3;
static const uint8_t PIN_LED_STEAM = 5;
static const uint8_t PIN_LED_BREW  = 6;

static const uint8_t PIN_BTN_DRINK = 2;
static const uint8_t PIN_BTN_STR   = 4;
static const uint8_t PIN_BTN_BREW  = 7;
static const uint8_t PIN_SW_STEAM  = 12;

// --- I2C 7-bit addresses ---
static const uint8_t ADDR_LCD    = 0x27;
static const uint8_t ADDR_OLED   = 0x3C;
static const uint8_t ADDR_EEPROM = 0x50;
static const uint8_t ADDR_RTC    = 0x68;

// --- Compact 5x7 ASCII font (0x20..0x7E) stored in PROGMEM (0 bytes SRAM) ---
static const uint8_t kFont5x7[95][5] PROGMEM = {
  {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},
  {0x14,0x7F,0x14,0x7F,0x14},{0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},
  {0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},{0x00,0x1C,0x22,0x41,0x00},
  {0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},
  {0x20,0x10,0x08,0x04,0x02},{0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
  {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},
  {0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},
  {0x00,0x56,0x36,0x00,0x00},{0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},
  {0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},{0x32,0x49,0x79,0x41,0x3E},
  {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
  {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},
  {0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
  {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
  {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},
  {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
  {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
  {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},
  {0x40,0x40,0x40,0x40,0x40},{0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},
  {0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},{0x38,0x44,0x44,0x48,0x7F},
  {0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x0C,0x52,0x52,0x52,0x3E},
  {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},
  {0x7F,0x10,0x28,0x44,0x00},{0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},
  {0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},{0x7C,0x14,0x14,0x14,0x08},
  {0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
  {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},
  {0x3C,0x40,0x30,0x40,0x3C},{0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},
  {0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},{0x00,0x00,0x7F,0x00,0x00},
  {0x00,0x41,0x36,0x08,0x00},{0x08,0x04,0x08,0x10,0x08}
};

// --- Beverage recipes (PROGMEM) ---
struct DrinkSpec {
  char name[11];      // max 10 chars + NUL
  uint8_t volume_ml;
  uint16_t brew_ms;
  uint8_t temp_c;     // target boiler temp (C)
  uint8_t bar_x10;    // target extraction pressure (bar * 10)
  uint8_t has_foam;   // draw milk foam crown on OLED cup
  uint8_t preinfuse;  // 0..20% pre-infusion ramp
};

struct SavedState {
  uint8_t magic[4];   // "BAR1"
  uint16_t totalCups;
  uint16_t waterMl;
  uint8_t drinkIdx;
  uint8_t strength;   // 1..3
  uint8_t lastDrink;
  uint8_t checksum;
};

enum MachineMode : uint8_t {
  MODE_HEATING = 0,
  MODE_READY,
  MODE_BREWING,
  MODE_DONE,
  MODE_STEAM,
  MODE_LOW_WATER
};

struct Button {
  uint8_t pin;
  bool stable;
  bool lastRaw;
  uint32_t changedMs;
};

static const uint8_t kDrinkCount = 6;
static const DrinkSpec kDrinks[kDrinkCount] PROGMEM = {
  {"ESPRESSO",    35, 2000, 93, 90, 0, 1},
  {"DOPPIO",      60, 2400, 93, 90, 0, 1},
  {"LUNGO",      110, 2800, 92, 85, 0, 1},
  {"AMERICANO",  150, 3000, 92, 70, 0, 1},
  {"CAPPUCCINO", 140, 3200, 93, 90, 1, 1},
  {"HOT WATER",  180, 2200, 88, 25, 0, 0},
};

static void loadDrink(uint8_t idx, DrinkSpec &out) {
  memcpy_P(&out, &kDrinks[idx % kDrinkCount], sizeof(DrinkSpec));
}

// --- OLED 128x64 framebuffer (1024 bytes) ---
static uint8_t fb[1024];

static void fbClear() {
  memset(fb, 0, sizeof(fb));
}

static void fbPix(int16_t x, int16_t y, uint8_t on) {
  if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
  uint16_t idx = (uint16_t)(y >> 3) * 128u + (uint16_t)x;
  uint8_t mask = (uint8_t)(1u << (y & 7));
  if (on) fb[idx] |= mask;
  else fb[idx] &= (uint8_t)~mask;
}

static void fbHLine(int16_t x, int16_t y, int16_t w, uint8_t on) {
  for (int16_t i = 0; i < w; ++i) fbPix(x + i, y, on);
}

static void fbVLine(int16_t x, int16_t y, int16_t h, uint8_t on) {
  for (int16_t i = 0; i < h; ++i) fbPix(x, y + i, on);
}

static void fbFillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t on) {
  for (int16_t j = 0; j < h; ++j) fbHLine(x, y + j, w, on);
}

static void fbRect(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t on) {
  if (w <= 0 || h <= 0) return;
  fbHLine(x, y, w, on);
  fbHLine(x, y + h - 1, w, on);
  fbVLine(x, y, h, on);
  fbVLine(x + w - 1, y, h, on);
}

static void fbRoundRect(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t on) {
  if (w < 4 || h < 4) { fbRect(x, y, w, h, on); return; }
  fbHLine(x + 1, y, w - 2, on);
  fbHLine(x + 1, y + h - 1, w - 2, on);
  fbVLine(x, y + 1, h - 2, on);
  fbVLine(x + w - 1, y + 1, h - 2, on);
}

static void fbFillRoundRect(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t on) {
  if (w < 4 || h < 4) { fbFillRect(x, y, w, h, on); return; }
  fbHLine(x + 1, y, w - 2, on);
  fbFillRect(x, y + 1, w, h - 2, on);
  fbHLine(x + 1, y + h - 1, w - 2, on);
}

static void fbChar(int16_t x, int16_t y, char c, uint8_t on, uint8_t scale) {
  if (c < 0x20 || c > 0x7E) c = '?';
  uint8_t gi = (uint8_t)(c - 0x20);
  for (uint8_t col = 0; col < 5; ++col) {
    uint8_t bits = pgm_read_byte(&kFont5x7[gi][col]);
    for (uint8_t row = 0; row < 7; ++row) {
      if ((bits >> row) & 1u) {
        if (scale == 1) fbPix(x + col, y + row, on);
        else fbFillRect(x + col * scale, y + row * scale, scale, scale, on);
      }
    }
  }
}

static void fbText(int16_t x, int16_t y, const char *s, uint8_t on = 1, uint8_t scale = 1) {
  while (*s) {
    fbChar(x, y, *s++, on, scale);
    x += 6 * scale;
  }
}

static void fbTextP(int16_t x, int16_t y, const __FlashStringHelper *fs, uint8_t on = 1, uint8_t scale = 1) {
  const char *p = reinterpret_cast<const char *>(fs);
  while (true) {
    char c = (char)pgm_read_byte(p++);
    if (!c) break;
    fbChar(x, y, c, on, scale);
    x += 6 * scale;
  }
}

static void fbCircle(int16_t cx, int16_t cy, int16_t r, uint8_t on, uint8_t fill) {
  for (int16_t dy = -r; dy <= r; ++dy) {
    for (int16_t dx = -r; dx <= r; ++dx) {
      int16_t d2 = dx * dx + dy * dy;
      if (fill ? (d2 <= r * r) : (d2 <= r * r && d2 >= (r - 1) * (r - 1))) {
        fbPix(cx + dx, cy + dy, on);
      }
    }
  }
}

// --- SSD1306 I2C driver (chunked to 16 bytes for Wire 32-byte TX buffer) ---
static const uint8_t kOledInit[] PROGMEM = {
  0xAE,       // Display OFF
  0xD5, 0x80, // Clock divide
  0xA8, 0x3F, // MUX 64
  0xD3, 0x00, // Display offset 0
  0x40,       // Start line 0
  0x8D, 0x14, // Charge pump ON
  0x20, 0x00, // Horizontal addressing mode
  0xA1,       // Segment remap (upright)
  0xC8,       // COM scan dec (upright)
  0xDA, 0x12, // COM pins
  0x81, 0xCF, // Contrast
  0xA4,       // Display follows RAM
  0xA6,       // Normal (non-inverted)
  0xAF        // Display ON
};

static void oledInit() {
  Wire.beginTransmission(ADDR_OLED);
  Wire.write((uint8_t)0x00);
  for (uint8_t i = 0; i < sizeof(kOledInit); ++i) {
    Wire.write(pgm_read_byte(&kOledInit[i]));
  }
  Wire.endTransmission();
}

static void oledFlush() {
  Wire.beginTransmission(ADDR_OLED);
  Wire.write((uint8_t)0x00);
  Wire.write((uint8_t)0x21); Wire.write((uint8_t)0); Wire.write((uint8_t)127);
  Wire.write((uint8_t)0x22); Wire.write((uint8_t)0); Wire.write((uint8_t)7);
  Wire.endTransmission();

  for (uint16_t off = 0; off < 1024u; off += 16u) {
    Wire.beginTransmission(ADDR_OLED);
    Wire.write((uint8_t)0x40);
    for (uint8_t k = 0; k < 16u; ++k) Wire.write(fb[off + k]);
    Wire.endTransmission();
  }
}

// --- PCF8574 20x4 LCD driver ---
static void lcdNib(uint8_t nib_rs) {
  Wire.write((uint8_t)(nib_rs | 0x0C)); // BL + EN
  Wire.write((uint8_t)(nib_rs | 0x08)); // BL
}

static void lcdByte(uint8_t b, uint8_t rs) {
  lcdNib((uint8_t)((b & 0xF0) | rs));
  lcdNib((uint8_t)(((b << 4) & 0xF0) | rs));
}

static void lcdInit() {
  Wire.beginTransmission(ADDR_LCD);
  lcdNib(0x30); lcdNib(0x30); lcdNib(0x30); lcdNib(0x20);
  lcdByte(0x28, 0); // 4-bit, 2+ lines
  lcdByte(0x0C, 0); // Display ON, cursor OFF
  lcdByte(0x01, 0); // Clear
  lcdByte(0x06, 0); // Entry mode increment
  Wire.endTransmission();
}

static void lcdPrintRow(uint8_t row, const char *text) {
  static const uint8_t kRowAddr[4] = {0x80, 0xC0, 0x94, 0xD4};
  char padded[21];
  uint8_t len = (uint8_t)strlen(text);
  for (uint8_t i = 0; i < 20; ++i) padded[i] = (i < len) ? text[i] : ' ';
  padded[20] = '\0';

  Wire.beginTransmission(ADDR_LCD);
  lcdByte(kRowAddr[row & 3u], 0);
  Wire.endTransmission();

  for (uint8_t i = 0; i < 20; i += 6) {
    Wire.beginTransmission(ADDR_LCD);
    for (uint8_t k = 0; k < 6 && (i + k) < 20; ++k) {
      lcdByte((uint8_t)padded[i + k], 1);
    }
    Wire.endTransmission();
  }
}

static void lcdPrintRowP(uint8_t row, const __FlashStringHelper *fs) {
  char buf[21];
  strncpy_P(buf, reinterpret_cast<const char *>(fs), 20);
  buf[20] = '\0';
  lcdPrintRow(row, buf);
}

// --- DS3231 RTC ---
static uint8_t rtcH = 0, rtcM = 0, rtcS = 0;
static uint8_t fromBcd(uint8_t v) { return (uint8_t)((v >> 4) * 10 + (v & 0x0F)); }

static void rtcRead() {
  Wire.beginTransmission(ADDR_RTC);
  Wire.write((uint8_t)0x00);
  if (Wire.endTransmission(false) != 0) return;
  if (Wire.requestFrom(ADDR_RTC, (uint8_t)3) == 3) {
    rtcS = fromBcd(Wire.read() & 0x7F);
    rtcM = fromBcd(Wire.read() & 0x7F);
    rtcH = fromBcd(Wire.read() & 0x3F);
  }
}

// --- AT24C32 I2C EEPROM persistent record (12 bytes @ 0x0000) ---

static uint8_t calcChecksum(const SavedState &s) {
  const uint8_t *p = reinterpret_cast<const uint8_t *>(&s);
  uint8_t cs = 0x5A;
  for (uint8_t i = 0; i < sizeof(SavedState) - 1; ++i) cs ^= p[i];
  return cs;
}

static bool eepromLoad(SavedState &out) {
  Wire.beginTransmission(ADDR_EEPROM);
  Wire.write((uint8_t)0x00);
  Wire.write((uint8_t)0x00);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ADDR_EEPROM, (uint8_t)sizeof(SavedState)) != sizeof(SavedState)) return false;
  uint8_t *p = reinterpret_cast<uint8_t *>(&out);
  for (uint8_t i = 0; i < sizeof(SavedState); ++i) p[i] = Wire.read();
  return out.magic[0] == 'B' && out.magic[1] == 'A' && out.magic[2] == 'R' && out.magic[3] == '1' &&
         out.checksum == calcChecksum(out) && out.drinkIdx < kDrinkCount &&
         out.strength >= 1 && out.strength <= 3 && out.waterMl <= 1000;
}

static void eepromSave(const SavedState &s) {
  SavedState tmp = s;
  tmp.magic[0] = 'B'; tmp.magic[1] = 'A'; tmp.magic[2] = 'R'; tmp.magic[3] = '1';
  tmp.checksum = calcChecksum(tmp);
  const uint8_t *p = reinterpret_cast<const uint8_t *>(&tmp);
  Wire.beginTransmission(ADDR_EEPROM);
  Wire.write((uint8_t)0x00);
  Wire.write((uint8_t)0x00);
  for (uint8_t i = 0; i < sizeof(SavedState); ++i) Wire.write(p[i]);
  Wire.endTransmission();
}

// --- Machine state ---

static MachineMode mode = MODE_HEATING;
static SavedState st;
static int16_t tempX10 = 250;       // 25.0 C
static uint8_t pressX10 = 0;        // 0.0 bar
static uint32_t modeStartMs = 0;
static uint32_t lastSimMs = 0;
static uint32_t lastRenderMs = 0;
static uint32_t lastRtcMs = 0;
static uint8_t animFrame = 0;
static bool uiDirty = true;
static uint16_t brewedStartWater = 0;

// --- Debounced buttons ---

static Button btnDrink = {PIN_BTN_DRINK, false, false, 0};
static Button btnStr   = {PIN_BTN_STR,   false, false, 0};
static Button btnBrew  = {PIN_BTN_BREW,  false, false, 0};

static bool pollButtonEdge(Button &b, uint32_t now) {
  bool raw = (digitalRead(b.pin) == LOW);
  uint32_t elapsed = (uint32_t)(now - b.changedMs);
  if (raw && !b.stable && elapsed >= 15u) {
    b.stable = true;
    b.lastRaw = true;
    b.changedMs = now;
    return true;
  }
  if (!raw && b.stable && elapsed >= 15u) {
    b.stable = false;
    b.lastRaw = false;
    b.changedMs = now;
  }
  return false;
}

static bool steamSwitchOn() {
  return digitalRead(PIN_SW_STEAM) == LOW;
}

// --- Serial telemetry ---
static const __FlashStringHelper *modeNameP(MachineMode m) {
  switch (m) {
    case MODE_HEATING:   return F("HEATING");
    case MODE_READY:     return F("READY");
    case MODE_BREWING:   return F("BREWING");
    case MODE_DONE:      return F("DONE");
    case MODE_STEAM:     return F("STEAM");
    case MODE_LOW_WATER: return F("LOW_WATER");
  }
  return F("?");
}

static void logStatus(const __FlashStringHelper *tag) {
  DrinkSpec d;
  loadDrink(st.drinkIdx, d);
  Serial.print(F("[")); Serial.print(tag); Serial.print(F("] "));
  Serial.print(modeNameP(mode));
  Serial.print(F(" drink=")); Serial.print(d.name);
  Serial.print(F(" str=")); Serial.print(st.strength);
  Serial.print(F(" T=")); Serial.print(tempX10 / 10); Serial.print('.'); Serial.print(tempX10 % 10);
  Serial.print(F("C P=")); Serial.print(pressX10 / 10); Serial.print('.'); Serial.print(pressX10 % 10);
  Serial.print(F("b water=")); Serial.print(st.waterMl);
  Serial.print(F("ml cups=")); Serial.print(st.totalCups);
  Serial.print(F(" rtc="));
  if (rtcH < 10) Serial.print('0'); Serial.print(rtcH); Serial.print(':');
  if (rtcM < 10) Serial.print('0'); Serial.print(rtcM); Serial.print(':');
  if (rtcS < 10) Serial.print('0'); Serial.println(rtcS);
}

// --- Actions ---
static void actNextDrink(uint32_t now) {
  if (mode == MODE_DONE || mode == MODE_LOW_WATER) {
    mode = MODE_READY;
    modeStartMs = now;
  }
  if (mode == MODE_READY) {
    st.drinkIdx = (uint8_t)((st.drinkIdx + 1u) % kDrinkCount);
    eepromSave(st);
    logStatus(F("DRINK"));
    uiDirty = true;
  }
}

static void actStrengthOrRefill(uint32_t now) {
  if (mode == MODE_LOW_WATER) {
    st.waterMl = 1000;
    eepromSave(st);
    mode = MODE_READY;
    modeStartMs = now;
    logStatus(F("REFILL"));
    uiDirty = true;
    return;
  }
  if (mode == MODE_DONE) {
    mode = MODE_READY;
    modeStartMs = now;
    uiDirty = true;
    return;
  }
  if (mode == MODE_READY) {
    st.strength = (uint8_t)((st.strength % 3u) + 1u);
    eepromSave(st);
    logStatus(F("STR"));
    uiDirty = true;
  }
}

static void actRefill(uint32_t now) {
  st.waterMl = 1000;
  eepromSave(st);
  if (mode == MODE_LOW_WATER) {
    mode = MODE_READY;
    modeStartMs = now;
  }
  logStatus(F("REFILL"));
  uiDirty = true;
}

static void actBrew(uint32_t now) {
  if (mode == MODE_DONE || mode == MODE_LOW_WATER) {
    mode = MODE_READY;
    modeStartMs = now;
    uiDirty = true;
    return;
  }
  if (mode == MODE_BREWING) {
    mode = MODE_READY;
    pressX10 = 0;
    modeStartMs = now;
    eepromSave(st);
    logStatus(F("CANCEL"));
    uiDirty = true;
    return;
  }
  if (mode == MODE_READY) {
    DrinkSpec d;
    loadDrink(st.drinkIdx, d);
    if (st.waterMl < d.volume_ml) {
      mode = MODE_LOW_WATER;
      modeStartMs = now;
      logStatus(F("LOW"));
      uiDirty = true;
      return;
    }
    brewedStartWater = st.waterMl;
    mode = MODE_BREWING;
    modeStartMs = now;
    logStatus(F("START"));
    uiDirty = true;
  }
}

// --- OLED pixel art helpers ---
static void drawHeader(const char *left, bool showClock) {
  fbFillRect(0, 0, 128, 10, 1);
  fbText(3, 1, left, 0, 1);
  char right[12];
  if (showClock) {
    snprintf_P(right, sizeof(right), PSTR("%2dC %02u:%02u"), (int)(tempX10 / 10), rtcH, rtcM);
  } else {
    snprintf_P(right, sizeof(right), PSTR("%2d.%dC"), (int)(tempX10 / 10), (int)(tempX10 % 10));
  }
  int16_t rw = (int16_t)strlen(right) * 6;
  fbText(126 - rw, 1, right, 0, 1);
}

static void drawHeaderP(const __FlashStringHelper *left, bool showClock) {
  char tmp[14];
  strncpy_P(tmp, reinterpret_cast<const char *>(left), sizeof(tmp) - 1);
  tmp[sizeof(tmp) - 1] = '\0';
  drawHeader(tmp, showClock);
}

static void drawBean(int16_t x, int16_t y, bool filled) {
  // 5x7 coffee bean (filled with subtle crease vs hollow outline)
  fbHLine(x + 1, y, 3, 1);
  fbHLine(x + 1, y + 6, 3, 1);
  fbVLine(x, y + 1, 5, 1);
  fbVLine(x + 4, y + 1, 5, 1);
  if (filled) {
    fbFillRect(x + 1, y + 1, 3, 5, 1);
    fbPix(x + 2, y + 2, 0);
    fbPix(x + 2, y + 4, 0);
  }
}

static void drawCup(int16_t cx, int16_t topY, uint8_t fillPct, bool hasFoam, bool steam, uint8_t phase) {
  // Cup body: width 26 (cx-13..cx+12), height 18 (topY..topY+17), handle on right, saucer below
  int16_t x0 = cx - 13;
  // Steam wisps
  if (steam) {
    for (int8_t s = -1; s <= 1; ++s) {
      int16_t sx = cx + s * 6;
      for (int16_t k = 0; k < 8; ++k) {
        uint8_t p = (uint8_t)((phase + k + (uint8_t)(s + 1)) & 3u);
        int8_t ox = (p == 0) ? -1 : (p == 2 ? 1 : 0);
        fbPix(sx + ox, topY - 2 - k, 1);
      }
    }
  }
  // Rim
  fbHLine(x0, topY, 26, 1);
  // Tapered walls
  for (int16_t j = 1; j <= 16; ++j) {
    int16_t inset = (j >= 12) ? ((j - 10) / 2) : 0;
    fbPix(x0 + inset, topY + j, 1);
    fbPix(x0 + 25 - inset, topY + j, 1);
  }
  fbHLine(x0 + 3, topY + 17, 20, 1);
  // Handle (right)
  fbHLine(x0 + 25, topY + 3, 5, 1);
  fbHLine(x0 + 25, topY + 11, 5, 1);
  fbVLine(x0 + 30, topY + 4, 7, 1);
  fbVLine(x0 + 28, topY + 5, 5, 1);
  // Liquid fill
  int16_t maxFill = 14;
  int16_t fh = (int16_t)(((uint16_t)fillPct * (uint16_t)maxFill + 50u) / 100u);
  int16_t foamH = (hasFoam && fh >= 4) ? 3 : 0;
  for (int16_t f = 0; f < fh; ++f) {
    int16_t j = 16 - f;
    int16_t inset = (j >= 12) ? ((j - 10) / 2) : 0;
    for (int16_t px = x0 + inset + 2; px <= x0 + 23 - inset; ++px) {
      if (f >= fh - foamH) {
        // Dotted creamy foam pattern
        if (((px + j) & 1) == 0) fbPix(px, topY + j, 1);
      } else {
        fbPix(px, topY + j, 1);
      }
    }
  }
  // Saucer
  fbHLine(cx - 17, topY + 19, 34, 1);
  fbHLine(cx - 14, topY + 20, 28, 1);
}

static void renderOled(uint32_t now) {
  fbClear();
  DrinkSpec cur;
  loadDrink(st.drinkIdx, cur);
  char buf[24];

  if (mode == MODE_HEATING) {
    drawHeaderP(F("BARISTA"), true);
    fbTextP(10, 16, F("HEATING BOILER"), 1, 1);
    snprintf_P(buf, sizeof(buf), PSTR("%2d.%d C"), (int)(tempX10 / 10), (int)(tempX10 % 10));
    fbText(16, 28, buf, 1, 2);
    int32_t rawPct = (tempX10 <= 250) ? 0L : ((int32_t)(tempX10 - 250) * 100L / 680L);
    uint8_t pct = (rawPct > 100L) ? 100u : (uint8_t)rawPct;
    fbRoundRect(10, 50, 108, 9, 1);
    fbFillRect(12, 52, (int16_t)((uint16_t)pct * 104u / 100u), 5, 1);
    // Cute thermometer on right
    fbVLine(108, 18, 22, 1);
    fbVLine(112, 18, 22, 1);
    fbHLine(109, 17, 3, 1);
    fbCircle(110, 41, 4, 1, 1);
    int16_t mh = (int16_t)((uint16_t)pct * 18u / 100u);
    fbVLine(110, 38 - mh, mh, 1);
  } else if (mode == MODE_READY) {
    drawHeaderP(F("BARISTA"), true);
    // 3-item scrolling menu on left
    for (int8_t off = -1; off <= 1; ++off) {
      uint8_t idx = (uint8_t)((st.drinkIdx + kDrinkCount + off) % kDrinkCount);
      DrinkSpec item;
      loadDrink(idx, item);
      int16_t ry = 14 + (off + 1) * 10;
      if (off == 0) {
        fbFillRoundRect(2, ry - 1, 76, 10, 1);
        snprintf_P(buf, sizeof(buf), PSTR(">%s"), item.name);
        fbText(4, ry + 1, buf, 0, 1);
      } else {
        fbText(10, ry + 1, item.name, 1, 1);
      }
    }
    // Strength beans + volume
    for (uint8_t b = 0; b < 3; ++b) {
      drawBean(4 + b * 7, 46, b < st.strength);
    }
    snprintf_P(buf, sizeof(buf), PSTR("%3dml"), cur.volume_ml);
    fbText(29, 46, buf, 1, 1);
    snprintf_P(buf, sizeof(buf), PSTR("#%u"), st.totalCups);
    fbText(62, 46, buf, 1, 1);

    // Animated cup preview on right
    drawCup(102, 24, 80, cur.has_foam != 0, true, animFrame);

    // Tiny vertical water tank gauge at far right (x=122..126)
    fbRect(122, 14, 5, 39, 1);
    int16_t wh = (int16_t)((uint32_t)st.waterMl * 35u / 1000u);
    if (wh > 0) fbFillRect(123, 52 - wh, 3, wh, 1);

    // Footer hints
    fbHLine(0, 55, 128, 1);
    if (st.waterMl < cur.volume_ml) {
      fbTextP(8, 57, F("LOW H2O! [2] REFILL"), 1, 1);
    } else {
      fbTextP(10, 57, F("1:DRK 2:STR 3:BREW"), 1, 1);
    }
  } else if (mode == MODE_BREWING) {
    uint32_t elapsed = now - modeStartMs;
    uint32_t rawPct = (cur.brew_ms > 0) ? (elapsed * 100u / cur.brew_ms) : 100u;
    uint8_t pct = (rawPct > 100u) ? 100u : (uint8_t)rawPct;
    bool pre = (cur.preinfuse != 0) && (pct < 20u);
    drawHeader(cur.name, false);

    // Portafilter spout at top-left
    fbFillRect(14, 12, 20, 4, 1);
    fbFillRect(21, 16, 6, 4, 1);
    // Pouring stream / droplets
    if (pre) {
      if ((animFrame & 1u) == 0) fbFillRect(23, 22, 2, 3, 1);
      else fbFillRect(23, 26, 2, 3, 1);
    } else {
      fbVLine(23, 20, 12, 1);
      fbVLine(24, 20, 12, 1);
      fbPix(22 + (animFrame & 1u), 24 + (animFrame & 3u), 0);
    }
    // Filling cup
    drawCup(24, 30, pct, cur.has_foam != 0 && pct >= 55u, false, animFrame);

    // Right-side big percentage + telemetry
    snprintf_P(buf, sizeof(buf), PSTR("%3u%%"), pct);
    fbText(62, 16, buf, 1, 2);
    fbTextP(62, 34, pre ? F("PRE-INFUSE") : F("EXTRACTING"), 1, 1);
    uint16_t dispensed = (uint16_t)((uint32_t)cur.volume_ml * pct / 100u);
    snprintf_P(buf, sizeof(buf), PSTR("%d.%db %u/%u"), pressX10 / 10, pressX10 % 10, dispensed, cur.volume_ml);
    int16_t tw = (int16_t)strlen(buf) * 6;
    fbText(126 - tw, 43, buf, 1, 1);

    // Progress bar with animated hatch
    fbRoundRect(4, 54, 120, 8, 1);
    int16_t bw = (int16_t)((uint16_t)pct * 116u / 100u);
    for (int16_t px = 0; px < bw; ++px) {
      for (int16_t py = 0; py < 4; ++py) {
        if (((px + py + animFrame) & 7) != 0) fbPix(6 + px, 56 + py, 1);
      }
    }
  } else if (mode == MODE_DONE) {
    drawHeaderP(F("READY!"), true);
    drawCup(26, 26, 95, cur.has_foam != 0, true, animFrame);
    fbFillRoundRect(54, 16, 70, 13, 1);
    fbTextP(71, 19, F("ENJOY!"), 0, 1);
    fbText(54, 33, cur.name, 1, 1);
    snprintf_P(buf, sizeof(buf), PSTR("%dml  CUP #%u"), cur.volume_ml, st.totalCups);
    if (strlen(buf) > 12) snprintf_P(buf, sizeof(buf), PSTR("%dml #%u"), cur.volume_ml, st.totalCups);
    fbText(54, 43, buf, 1, 1);
    fbHLine(0, 55, 128, 1);
    fbTextP(28, 57, F("FRESH & HOT!"), 1, 1);
  } else if (mode == MODE_STEAM) {
    drawHeaderP(F("STEAM WAND"), false);
    bool hot = (tempX10 >= 1180);
    // Diagonal steam pipe from top-left
    for (int16_t i = 0; i < 20; ++i) {
      fbFillRect(12 + i, 15 + i / 2, 3, 2, 1);
    }
    // Animated billowing steam puffs
    if (hot) {
      for (uint8_t k = 0; k < 4; ++k) {
        uint8_t step = (uint8_t)((animFrame * 3u + k * 7u) & 23u);
        int16_t px = 34 + step;
        int16_t py = 26 + (int16_t)(step / 3) + (((k + animFrame) & 1) ? -2 : 2);
        int16_t pr = 2 + (step >> 3);
        fbCircle(px, py, pr, 1, 0);
      }
    }
    // Milk pitcher below
    fbRect(42, 38, 22, 18, 1);
    fbHLine(39, 38, 4, 1);
    fbVLine(66, 42, 10, 1);
    fbHLine(64, 41, 2, 1);
    fbHLine(64, 52, 2, 1);
    // Froth wave inside pitcher
    for (int16_t px = 44; px <= 62; ++px) {
      int16_t wy = 44 + (((px + animFrame) & 3) == 0 ? 1 : 0);
      fbPix(px, wy, 1);
    }
    // Status text
    fbTextP(76, 18, hot ? F("ACTIVE") : F("HEATING"), 1, 1);
    snprintf_P(buf, sizeof(buf), PSTR("%d.%db"), pressX10 / 10, pressX10 % 10);
    fbText(76, 30, buf, 1, 2);
    fbTextP(74, 48, F("SW4:OFF"), 1, 1);
  } else { // MODE_LOW_WATER
    drawHeaderP(F("ALERT"), true);
    fbRect(14, 18, 18, 30, 1);
    fbHLine(16, 44, 14, 1);
    fbTextP(20, 29, F("!"), 1, 1);
    fbTextP(40, 20, F("LOW WATER!"), 1, 1);
    snprintf_P(buf, sizeof(buf), PSTR("LEFT: %u ml"), st.waterMl);
    fbText(40, 31, buf, 1, 1);
    fbTextP(40, 42, F("[2] REFILL 1L"), 1, 1);
  }

  oledFlush();
}

static void renderLcd(uint32_t now) {
  DrinkSpec cur;
  loadDrink(st.drinkIdx, cur);
  char line[21];

  snprintf_P(line, sizeof(line), PSTR("BARISTA PRO %02u:%02u:%02u"), rtcH, rtcM, rtcS);
  lcdPrintRow(0, line);

  snprintf_P(line, sizeof(line), PSTR("T:%3d.%dC  P:%d.%d bar"),
             (int)(tempX10 / 10), (int)(tempX10 % 10),
             (int)(pressX10 / 10), (int)(pressX10 % 10));
  lcdPrintRow(1, line);

  uint8_t tankPct = (uint8_t)((uint32_t)st.waterMl * 100u / 1000u);
  snprintf_P(line, sizeof(line), PSTR("H2O:%3u%%  CUPS:%4u"), tankPct, st.totalCups);
  lcdPrintRow(2, line);

  if (mode == MODE_BREWING) {
    uint32_t elapsed = now - modeStartMs;
    uint32_t rawPct = (cur.brew_ms > 0) ? (elapsed * 100u / cur.brew_ms) : 100u;
    uint8_t pct = (rawPct > 100u) ? 100u : (uint8_t)rawPct;
    snprintf_P(line, sizeof(line), PSTR("BREW %-10s %3u%%"), cur.name, pct);
    lcdPrintRow(3, line);
  } else if (mode == MODE_READY) {
    snprintf_P(line, sizeof(line), PSTR(">%-10s  STR:%u/3"), cur.name, st.strength);
    lcdPrintRow(3, line);
  } else if (mode == MODE_HEATING) {
    lcdPrintRowP(3, F("STATE: HEATING..."));
  } else if (mode == MODE_DONE) {
    lcdPrintRowP(3, F("DONE! ENJOY COFFEE!"));
  } else if (mode == MODE_STEAM) {
    lcdPrintRowP(3, (tempX10 >= 1180) ? F("STEAM: FROTHING 1.8b") : F("STEAM: HEATING..."));
  } else {
    lcdPrintRowP(3, F("ALERT: REFILL WATER"));
  }
}

static uint8_t triangleWave(uint32_t ms, uint16_t period) {
  uint16_t p = (uint16_t)(ms % period);
  uint16_t half = period / 2u;
  return (p < half) ? (uint8_t)((uint32_t)p * 255u / half)
                    : (uint8_t)((uint32_t)(period - p) * 255u / half);
}

static void updateLeds(uint32_t now) {
  DrinkSpec cur;
  loadDrink(st.drinkIdx, cur);
  digitalWrite(PIN_LED_PWR, HIGH);
  digitalWrite(PIN_LED_READY, (mode == MODE_READY || mode == MODE_DONE) ? HIGH : LOW);

  int16_t targetT = (mode == MODE_STEAM) ? 1250 : (int16_t)cur.temp_c * 10;
  if (mode == MODE_HEATING || (mode == MODE_STEAM && tempX10 < 1200) || tempX10 < targetT - 15) {
    analogWrite(PIN_LED_HEAT, 32 + (triangleWave(now, 900) >> 1) + (triangleWave(now, 900) >> 2));
  } else if (tempX10 < targetT - 2) {
    analogWrite(PIN_LED_HEAT, 48);
  } else {
    analogWrite(PIN_LED_HEAT, 0);
  }

  if (mode == MODE_BREWING) {
    analogWrite(PIN_LED_BREW, 90 + (triangleWave(now, 420) >> 1));
  } else if (mode == MODE_DONE) {
    analogWrite(PIN_LED_BREW, 255);
  } else {
    analogWrite(PIN_LED_BREW, 0);
  }

  if (mode == MODE_STEAM) {
    analogWrite(PIN_LED_STEAM, (tempX10 >= 1180) ? 255 : (60 + (triangleWave(now, 500) >> 1)));
  } else {
    analogWrite(PIN_LED_STEAM, 0);
  }

  if (mode == MODE_LOW_WATER || st.waterMl < cur.volume_ml) {
    analogWrite(PIN_LED_WATER, ((now / 250u) & 1u) ? 255 : 0);
  } else if (st.waterMl <= 250) {
    analogWrite(PIN_LED_WATER, 80);
  } else {
    analogWrite(PIN_LED_WATER, 0);
  }
}

// --- Serial CLI ---
static char rxBuf[24];
static uint8_t rxLen = 0;

static void pollSerial(uint32_t now) {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      for (uint8_t i = 0; i < rxLen; ++i) {
        if (rxBuf[i] >= 'a' && rxBuf[i] <= 'z') rxBuf[i] = (char)(rxBuf[i] - 32);
      }
      if (strcmp_P(rxBuf, PSTR("STATUS")) == 0) logStatus(F("STAT"));
      else if (strcmp_P(rxBuf, PSTR("DRINK")) == 0) actNextDrink(now);
      else if (strcmp_P(rxBuf, PSTR("STR")) == 0) actStrengthOrRefill(now);
      else if (strcmp_P(rxBuf, PSTR("BREW")) == 0) actBrew(now);
      else if (strcmp_P(rxBuf, PSTR("REFILL")) == 0) actRefill(now);
      else if (strcmp_P(rxBuf, PSTR("HELP")) == 0) {
        Serial.println(F("CMDS: STATUS DRINK STR BREW REFILL HELP"));
      }
      rxLen = 0;
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
}

void setup() {
  pinMode(PIN_LED_PWR, OUTPUT);
  pinMode(PIN_LED_HEAT, OUTPUT);
  pinMode(PIN_LED_READY, OUTPUT);
  pinMode(PIN_LED_BREW, OUTPUT);
  pinMode(PIN_LED_STEAM, OUTPUT);
  pinMode(PIN_LED_WATER, OUTPUT);

  pinMode(PIN_BTN_DRINK, INPUT_PULLUP);
  pinMode(PIN_BTN_STR, INPUT_PULLUP);
  pinMode(PIN_BTN_BREW, INPUT_PULLUP);
  pinMode(PIN_SW_STEAM, INPUT_PULLUP);

  digitalWrite(PIN_LED_PWR, HIGH);

  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000UL);

  lcdInit();
  oledInit();
  rtcRead();

  if (!eepromLoad(st)) {
    memset(&st, 0, sizeof(st));
    st.totalCups = 0;
    st.waterMl = 1000;
    st.drinkIdx = 0;
    st.strength = 2;
    st.lastDrink = 0;
    eepromSave(st);
    Serial.println(F("[BOOT] AT24C32 initialized"));
  } else {
    Serial.println(F("[BOOT] AT24C32 state restored"));
  }

  // Sync initial button/switch states
  uint32_t now = millis();
  btnDrink.stable = btnDrink.lastRaw = (digitalRead(PIN_BTN_DRINK) == LOW);
  btnStr.stable   = btnStr.lastRaw   = (digitalRead(PIN_BTN_STR) == LOW);
  btnBrew.stable  = btnBrew.lastRaw  = (digitalRead(PIN_BTN_BREW) == LOW);
  modeStartMs = lastSimMs = lastRenderMs = lastRtcMs = now;

  logStatus(F("BOOT"));
  updateLeds(now);
  renderOled(now);
  renderLcd(now);
  uiDirty = false;
  Serial.flush();
}

void loop() {
  uint32_t now = millis();

  pollSerial(now);

  // Steam toggle switch overrides idle/done/low-water/heating once toggled
  bool swSteam = steamSwitchOn();
  if (swSteam && mode != MODE_STEAM && mode != MODE_BREWING) {
    mode = MODE_STEAM;
    modeStartMs = now;
    logStatus(F("STEAM_ON"));
    uiDirty = true;
  } else if (!swSteam && mode == MODE_STEAM) {
    mode = MODE_READY;
    pressX10 = 0;
    modeStartMs = now;
    logStatus(F("STEAM_OFF"));
    uiDirty = true;
  }

  if (pollButtonEdge(btnDrink, now)) actNextDrink(now);
  if (pollButtonEdge(btnStr, now))   actStrengthOrRefill(now);
  if (pollButtonEdge(btnBrew, now))  actBrew(now);

  // Thermal & brew physics (every 50 ms)
  if ((uint32_t)(now - lastSimMs) >= 50u) {
    uint32_t dt = now - lastSimMs;
    lastSimMs = now;
    DrinkSpec cur;
    loadDrink(st.drinkIdx, cur);

    int16_t targetT = (mode == MODE_STEAM) ? 1250 : (int16_t)cur.temp_c * 10;
    if (tempX10 < targetT) {
      uint32_t rawStep = (dt * 60u) / 100u;
      int16_t step = (rawStep < 1u) ? 1 : (int16_t)rawStep; // ~60 C/s for brisk sim
      tempX10 = (tempX10 + step > targetT) ? targetT : (tempX10 + step);
      uiDirty = true;
    } else if (tempX10 > targetT) {
      uint32_t rawStep = (dt * 30u) / 100u;
      int16_t step = (rawStep < 1u) ? 1 : (int16_t)rawStep;
      tempX10 = (tempX10 - step < targetT) ? targetT : (tempX10 - step);
      uiDirty = true;
    }

    if (mode == MODE_HEATING && tempX10 >= targetT) {
      mode = MODE_READY;
      modeStartMs = now;
      logStatus(F("READY"));
      uiDirty = true;
    } else if (mode == MODE_BREWING) {
      uint32_t elapsed = now - modeStartMs;
      if (elapsed >= cur.brew_ms) {
        st.waterMl = (brewedStartWater >= cur.volume_ml) ? (brewedStartWater - cur.volume_ml) : 0;
        st.totalCups++;
        st.lastDrink = st.drinkIdx;
        eepromSave(st);
        pressX10 = 0;
        mode = MODE_DONE;
        modeStartMs = now;
        logStatus(F("DONE"));
        uiDirty = true;
      } else {
        uint8_t pct = (uint8_t)(elapsed * 100u / cur.brew_ms);
        uint16_t used = (uint16_t)((uint32_t)cur.volume_ml * pct / 100u);
        st.waterMl = (brewedStartWater >= used) ? (brewedStartWater - used) : 0;
        bool pre = (cur.preinfuse != 0) && (pct < 20u);
        uint8_t targetP = pre ? 30 : cur.bar_x10;
        if (pressX10 + 12u < targetP) pressX10 = (uint8_t)(pressX10 + 12u);
        else if (pressX10 < targetP) pressX10 = targetP;
        else if (pressX10 > targetP + 12u) pressX10 = (uint8_t)(pressX10 - 12u);
        else pressX10 = targetP;
        uiDirty = true;
      }
    } else if (mode == MODE_STEAM) {
      pressX10 = (tempX10 >= 1180) ? 18 : (uint8_t)((tempX10 > 930) ? (tempX10 - 930) * 18 / 250 : 0);
    } else if (mode == MODE_DONE && (uint32_t)(now - modeStartMs) >= 2500u) {
      mode = MODE_READY;
      modeStartMs = now;
      uiDirty = true;
    } else if (mode != MODE_BREWING) {
      pressX10 = 0;
    }
  }

  // RTC poll every 250 ms
  if ((uint32_t)(now - lastRtcMs) >= 250u) {
    lastRtcMs = now;
    uint8_t oldS = rtcS;
    rtcRead();
    if (rtcS != oldS) uiDirty = true;
  }

  updateLeds(now);

  // Render OLED & LCD (150 ms animation tick or immediate on dirty state)
  if ((uint32_t)(now - lastRenderMs) >= 150u) {
    lastRenderMs = now;
    animFrame++;
    renderOled(now);
    renderLcd(now);
    uiDirty = false;
  } else if (uiDirty && (mode != MODE_BREWING && mode != MODE_HEATING)) {
    lastRenderMs = now;
    renderOled(now);
    renderLcd(now);
    uiDirty = false;
  }
}
