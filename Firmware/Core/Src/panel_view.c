#include "panel_view.h"

#include <math.h>
#include <stddef.h>

// Display-format clamps keep every row at most 16 characters.
static const uint32_t kDebounceMs = 20;
static const float kAccelLimitG = 9.99f;     // sensor clips at +-4 g anyway
static const float kGyroLimitDps = 9999.0f;  // sensor clips at +-2000 dps
static const float kAngleLimitDeg = 999.9f;  // yaw is unbounded, display is not
static const char* const kPanelErrorNames[kPanelErrorCount] = {
    "NONE",    "IMU ID",   "IMU CFG", "IMU SPI", "IMU TMO",
    "IMU DAT", "GYRO CAL", "OLED",    "OUTPUT"};

bool PanelButtonStep(PanelButton* button, bool raw_pressed, uint32_t now_ms) {
  if (button == NULL) {
    return false;
  }
  if (raw_pressed != button->raw) {
    button->raw = raw_pressed;
    button->since_ms = now_ms;
  } else if (button->stable != raw_pressed &&
             (uint32_t)(now_ms - button->since_ms) >= kDebounceMs) {
    button->stable = raw_pressed;
  }
  return button->stable;
}

// Fixed-width signed decimal: width counts the sign, the decimal point and
// every digit, e.g. width 5 / 2 decimals renders "+0.00" or "-9.99". Nonfinite
// input renders as dashes; magnitudes beyond the limit clamp. The caller
// provides out with room for width + 1 bytes (NUL included).
static void FormatSigned(char* out, uint8_t width, uint8_t decimals,
                         float limit, float value) {
  float scaled = value;
  char sign = '+';
  if (isfinite(scaled)) {
    if (scaled < 0.0f) {
      sign = '-';
      scaled = -scaled;
    }
    if (scaled > limit) {
      scaled = limit;
    }
  } else {
    for (uint8_t i = 0; i < width; ++i) {
      out[i] = '-';
    }
    out[width] = 0;
    return;
  }
  float power = 1.0f;
  for (uint8_t i = 0; i < decimals; ++i) {
    power *= 10.0f;
  }
  uint32_t digits = (uint32_t)(scaled * power + 0.5f);
  // scratch receives the least significant end first.
  char scratch[9];
  size_t count = 0;
  for (uint8_t i = 0; i < decimals; ++i) {
    scratch[count++] = (char)('0' + digits % 10U);
    digits /= 10U;
  }
  if (decimals > 0U) {
    scratch[count++] = '.';
  }
  const uint8_t integer_digits =
      (uint8_t)(width - 1U - decimals - (decimals > 0U ? 1U : 0U));
  uint8_t written = 0;
  do {
    scratch[count++] = (char)('0' + digits % 10U);
    digits /= 10U;
    ++written;
  } while (digits != 0U && written < integer_digits);
  while (written < integer_digits) {
    scratch[count++] = '0';
    ++written;
  }
  size_t position = 0;
  out[position++] = sign;
  while (count > 0U) {
    out[position++] = scratch[--count];
  }
  out[position] = 0;
}

static void AppendText(char* row, size_t* position, const char* text) {
  while (*text != 0 && *position < kPanelRowChars) {
    row[(*position)++] = *text++;
  }
}

static void PadRow(char* row, size_t position) {
  while (position < kPanelRowChars) {
    row[position++] = ' ';
  }
  row[position] = 0;
}

void PanelViewText(const PanelViewData* data, char rows[2][kPanelRowBytes]) {
  if (data == NULL || rows == NULL) {
    return;
  }
  size_t p0 = 0;
  size_t p1 = 0;
  char value[10];
  switch (data->mode) {
    case kPanelViewInit:
      AppendText(rows[0], &p0, "HUIYA PANEL");
      AppendText(rows[1], &p1, "INIT");
      break;
    case kPanelViewCalibrating:
      AppendText(rows[0], &p0, "GYRO CAL");
      AppendText(rows[1], &p1, "KEEP STILL");
      break;
    case kPanelViewError: {
      AppendText(rows[0], &p0, "PANEL ERROR");
      AppendText(
          rows[1], &p1,
          data->error < kPanelErrorCount ? kPanelErrorNames[data->error] : "?");
      break;
    }
    case kPanelViewRunning:
      switch (data->page % kPanelPageCount) {
        case kPanelPageAccel:
          AppendText(rows[0], &p0, "AX");
          FormatSigned(value, 5, 2, kAccelLimitG, data->accel_g[0]);
          AppendText(rows[0], &p0, value);
          AppendText(rows[0], &p0, " AY");
          FormatSigned(value, 5, 2, kAccelLimitG, data->accel_g[1]);
          AppendText(rows[0], &p0, value);
          AppendText(rows[1], &p1, "AZ");
          FormatSigned(value, 5, 2, kAccelLimitG, data->accel_g[2]);
          AppendText(rows[1], &p1, value);
          AppendText(rows[1], &p1, "     1/3");
          break;
        case kPanelPageGyro:
          AppendText(rows[0], &p0, "GX");
          FormatSigned(value, 5, 0, kGyroLimitDps, data->gyro_dps[0]);
          AppendText(rows[0], &p0, value);
          AppendText(rows[0], &p0, " GY");
          FormatSigned(value, 5, 0, kGyroLimitDps, data->gyro_dps[1]);
          AppendText(rows[0], &p0, value);
          AppendText(rows[1], &p1, "GZ");
          FormatSigned(value, 5, 0, kGyroLimitDps, data->gyro_dps[2]);
          AppendText(rows[1], &p1, value);
          AppendText(rows[1], &p1, "     2/3");
          break;
        default:
          AppendText(rows[0], &p0, "R");
          if (data->attitude_valid) {
            FormatSigned(value, 6, 1, kAngleLimitDeg, data->roll_deg);
            AppendText(rows[0], &p0, value);
          } else {
            AppendText(rows[0], &p0, " --.- ");
          }
          AppendText(rows[0], &p0, " P");
          if (data->attitude_valid) {
            FormatSigned(value, 6, 1, kAngleLimitDeg, data->pitch_deg);
            AppendText(rows[0], &p0, value);
          } else {
            AppendText(rows[0], &p0, " --.- ");
          }
          AppendText(rows[1], &p1, "YR");
          if (data->attitude_valid) {
            FormatSigned(value, 6, 1, kAngleLimitDeg, data->yaw_deg);
            AppendText(rows[1], &p1, value);
          } else {
            AppendText(rows[1], &p1, " --.- ");
          }
          AppendText(rows[1], &p1, "    3/3");
          break;
      }
      break;
    default:
      break;
  }
  PadRow(rows[0], p0);
  PadRow(rows[1], p1);
}

// 5x7 font, 6x8 cell. Bit 0 of each byte is the top row, matching SS
// page format with normal COM scan. Index order: ' ', '+', '-', '.', '/',
// '0'..'9', 'A'..'Z', 'a'..'z', ':', '%', '<', '>'. Unknown characters render
// as blanks. Lowercase has its own shapes, preserving mixed-case legibility.
static const uint8_t kFont[71][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00},  // space
    {0x08, 0x08, 0x3e, 0x08, 0x08},  // +
    {0x08, 0x08, 0x08, 0x08, 0x08},  // -
    {0x00, 0x60, 0x60, 0x00, 0x00},  // .
    {0x20, 0x10, 0x08, 0x04, 0x02},  // /
    {0x3e, 0x51, 0x49, 0x45, 0x3e},  // 0
    {0x00, 0x42, 0x7f, 0x40, 0x00},  // 1
    {0x42, 0x61, 0x51, 0x49, 0x46},  // 2
    {0x21, 0x41, 0x45, 0x4b, 0x31},  // 3
    {0x18, 0x14, 0x12, 0x7f, 0x10},  // 4
    {0x27, 0x45, 0x45, 0x45, 0x39},  // 5
    {0x3c, 0x4a, 0x49, 0x49, 0x30},  // 6
    {0x01, 0x71, 0x09, 0x05, 0x03},  // 7
    {0x36, 0x49, 0x49, 0x49, 0x36},  // 8
    {0x06, 0x49, 0x49, 0x29, 0x1e},  // 9
    {0x7e, 0x11, 0x11, 0x11, 0x7e},  // A
    {0x7f, 0x49, 0x49, 0x49, 0x36},  // B
    {0x3e, 0x41, 0x41, 0x41, 0x22},  // C
    {0x7f, 0x41, 0x41, 0x22, 0x1c},  // D
    {0x7f, 0x49, 0x49, 0x49, 0x41},  // E
    {0x7f, 0x09, 0x09, 0x09, 0x01},  // F
    {0x3e, 0x41, 0x49, 0x49, 0x7a},  // G
    {0x7f, 0x08, 0x08, 0x08, 0x7f},  // H
    {0x00, 0x41, 0x7f, 0x41, 0x00},  // I
    {0x20, 0x40, 0x41, 0x3f, 0x01},  // J
    {0x7f, 0x08, 0x14, 0x22, 0x41},  // K
    {0x7f, 0x40, 0x40, 0x40, 0x40},  // L
    {0x7f, 0x02, 0x0c, 0x02, 0x7f},  // M
    {0x7f, 0x04, 0x08, 0x10, 0x7f},  // N
    {0x3e, 0x41, 0x41, 0x41, 0x3e},  // O
    {0x7f, 0x09, 0x09, 0x09, 0x06},  // P
    {0x3e, 0x41, 0x51, 0x21, 0x5e},  // Q
    {0x7f, 0x09, 0x19, 0x29, 0x46},  // R
    {0x46, 0x49, 0x49, 0x49, 0x31},  // S
    {0x01, 0x01, 0x7f, 0x01, 0x01},  // T
    {0x3f, 0x40, 0x40, 0x40, 0x3f},  // U
    {0x1f, 0x20, 0x40, 0x20, 0x1f},  // V
    {0x3f, 0x40, 0x38, 0x40, 0x3f},  // W
    {0x63, 0x14, 0x08, 0x14, 0x63},  // X
    {0x07, 0x08, 0x70, 0x08, 0x07},  // Y
    {0x61, 0x51, 0x49, 0x45, 0x43},  // Z
    {0x20, 0x54, 0x54, 0x54, 0x78},  // a
    {0x7f, 0x48, 0x44, 0x44, 0x38},  // b
    {0x38, 0x44, 0x44, 0x44, 0x20},  // c
    {0x38, 0x44, 0x44, 0x48, 0x7f},  // d
    {0x38, 0x54, 0x54, 0x54, 0x18},  // e
    {0x08, 0x7e, 0x09, 0x01, 0x02},  // f
    {0x0c, 0x52, 0x52, 0x52, 0x3e},  // g
    {0x7f, 0x08, 0x04, 0x04, 0x78},  // h
    {0x00, 0x44, 0x7d, 0x40, 0x00},  // i
    {0x20, 0x40, 0x44, 0x3d, 0x00},  // j
    {0x7f, 0x10, 0x28, 0x44, 0x00},  // k
    {0x00, 0x41, 0x7f, 0x40, 0x00},  // l
    {0x7c, 0x04, 0x18, 0x04, 0x78},  // m
    {0x7c, 0x08, 0x04, 0x04, 0x78},  // n
    {0x38, 0x44, 0x44, 0x44, 0x38},  // o
    {0x7c, 0x14, 0x14, 0x14, 0x08},  // p
    {0x08, 0x14, 0x14, 0x18, 0x7c},  // q
    {0x7c, 0x08, 0x04, 0x04, 0x08},  // r
    {0x48, 0x54, 0x54, 0x54, 0x20},  // s
    {0x04, 0x3f, 0x44, 0x40, 0x20},  // t
    {0x3c, 0x40, 0x40, 0x20, 0x7c},  // u
    {0x1c, 0x20, 0x40, 0x20, 0x1c},  // v
    {0x3c, 0x40, 0x30, 0x40, 0x3c},  // w
    {0x44, 0x28, 0x10, 0x28, 0x44},  // x
    {0x0c, 0x50, 0x50, 0x50, 0x3c},  // y
    {0x44, 0x64, 0x54, 0x4c, 0x44},  // z
    {0x00, 0x36, 0x36, 0x00, 0x00},  // :
    {0x23, 0x13, 0x08, 0x64, 0x62},  // %
    {0x08, 0x14, 0x22, 0x41, 0x00},  // <
    {0x00, 0x41, 0x22, 0x14, 0x08}   // >
};

static const uint8_t* Glyph(char c) {
  if (c >= '0' && c <= '9') {
    return kFont[5 + (c - '0')];
  }
  if (c >= 'A' && c <= 'Z') {
    return kFont[15 + (c - 'A')];
  }
  if (c >= 'a' && c <= 'z') {
    return kFont[41 + (c - 'a')];
  }
  switch (c) {
    case '+':
      return kFont[1];
    case '-':
      return kFont[2];
    case '.':
      return kFont[3];
    case '/':
      return kFont[4];
    case ':':
      return kFont[67];
    case '%':
      return kFont[68];
    case '<':
      return kFont[69];
    case '>':
      return kFont[70];
    default:
      return kFont[0];
  }
}

bool PanelViewRender(const char* const rows[2], uint8_t* frame,
                     size_t capacity) {
  if (rows == NULL || rows[0] == NULL || rows[1] == NULL || frame == NULL ||
      capacity < 192U) {
    return false;
  }
  for (size_t row = 0; row < 2U; ++row) {
    uint8_t* page = &frame[row * 96U];
    // Stop consuming the string at its NUL; the remaining columns render as
    // blanks so short rows never read uninitialized tail bytes.
    bool blank = false;
    for (size_t column = 0; column < kPanelRowChars; ++column) {
      char c = ' ';
      if (!blank) {
        c = rows[row][column];
        if (c == 0) {
          blank = true;
          c = ' ';
        }
      }
      const uint8_t* glyph = Glyph(c);
      uint8_t* cell = &page[column * 6U];
      for (size_t i = 0; i < 5U; ++i) {
        cell[i] = glyph[i];
      }
      cell[5] = 0;
    }
  }
  return true;
}
