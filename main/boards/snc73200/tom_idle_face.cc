#include "tom_idle_face.h"
#include "application.h"
#include "device_state.h"
#include "tom_spi_bridge.h"
#include "tom_sing_jpegs.h"
#include "tom_weather_sprites.h"
#include "qrcodegen.h"

#include <cJSON.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lwip/netdb.h>
#include <lwip/sockets.h>
#include <fcntl.h>
#include <nvs.h>
#include <sys/select.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <strings.h>

#define TAG "TomIdleFace"

namespace {

// 系统时间是否已同步：上游 ota.cc 会把服务器时间（含时区偏移）写入系统时钟，
// 未同步时 time() 接近 0；直接按年份判断（不依赖框架层的 HasServerTime）。
static bool ServerTimeReady() {
    return time(nullptr) > 1760000000;  // 2025-10 之后视为已同步
}

constexpr int kW = 256;
constexpr int kH = 128;

static inline uint16_t Rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(((r & 0xF8u) << 8) | ((g & 0xFCu) << 3) | (b >> 3));
}

static inline void PutPx(uint16_t* fb, int x, int y, uint16_t col) {
    if (x >= 0 && x < kW && y >= 0 && y < kH) {
        fb[y * kW + x] = col;
    }
}

static void FillRect(uint16_t* fb, int x, int y, int w, int h, uint16_t col) {
    int x0 = std::max(0, x);
    int y0 = std::max(0, y);
    int x1 = std::min(kW, x + w);
    int y1 = std::min(kH, y + h);
    for (int yy = y0; yy < y1; ++yy) {
        uint16_t* row = fb + yy * kW;
        for (int xx = x0; xx < x1; ++xx) {
            row[xx] = col;
        }
    }
}

static void DrawRectOutline(uint16_t* fb, int x, int y, int w, int h, uint16_t col) {
    FillRect(fb, x, y, w, 1, col);
    FillRect(fb, x, y + h - 1, w, 1, col);
    FillRect(fb, x, y, 1, h, col);
    FillRect(fb, x + w - 1, y, 1, h, col);
}

static void FillCircle(uint16_t* fb, int cx, int cy, int r, uint16_t col) {
    int r2 = r * r;
    for (int dy = -r; dy <= r; ++dy) {
        int yy = cy + dy;
        if (yy < 0 || yy >= kH) continue;
        int dx_max = static_cast<int>(sqrtf(static_cast<float>(r2 - dy * dy)));
        int x0 = std::max(0, cx - dx_max);
        int x1 = std::min(kW - 1, cx + dx_max);
        uint16_t* row = fb + yy * kW;
        for (int xx = x0; xx <= x1; ++xx) {
            row[xx] = col;
        }
    }
}

static void DrawRing(uint16_t* fb, int cx, int cy, int r_out, int r_in, uint16_t col) {
    int ro2 = r_out * r_out;
    int ri2 = r_in * r_in;
    for (int dy = -r_out; dy <= r_out; ++dy) {
        int yy = cy + dy;
        if (yy < 0 || yy >= kH) continue;
        uint16_t* row = fb + yy * kW;
        for (int dx = -r_out; dx <= r_out; ++dx) {
            int xx = cx + dx;
            if (xx < 0 || xx >= kW) continue;
            int d2 = dx * dx + dy * dy;
            if (d2 <= ro2 && d2 >= ri2) {
                row[xx] = col;
            }
        }
    }
}

// 7-segment sleek beveled digit (20x42 px, thickness=4)
// Bits: 0=A(top), 1=B(upper-right), 2=C(lower-right), 3=D(bottom), 4=E(lower-left), 5=F(upper-left), 6=G(mid)
static void DrawSeg7Digit(uint16_t* fb, int x, int y, int val, uint16_t col) {
    static const uint8_t kMask[11] = {
        0x3F,  // 0
        0x06,  // 1
        0x5B,  // 2
        0x4F,  // 3
        0x66,  // 4
        0x6D,  // 5
        0x7D,  // 6
        0x07,  // 7
        0x7F,  // 8
        0x6F,  // 9
        0x40,  // 10 = '-'
    };
    if (val < 0 || val > 10) return;
    uint8_t m = kMask[val];
    constexpr int W = 20;
    constexpr int H = 42;
    constexpr int T = 4;
    const int mid = H / 2 - T / 2;  // 19

    auto hseg = [&](int sx, int sy, int sw) {
        FillRect(fb, sx + 1, sy, sw - 2, 1, col);
        FillRect(fb, sx, sy + 1, sw, T - 2, col);
        FillRect(fb, sx + 1, sy + T - 1, sw - 2, 1, col);
    };
    auto vseg = [&](int sx, int sy, int sh) {
        FillRect(fb, sx + 1, sy, T - 2, 1, col);
        FillRect(fb, sx, sy + 1, T, sh - 2, col);
        FillRect(fb, sx + 1, sy + sh - 1, T - 2, 1, col);
    };

    if (m & 0x01) hseg(x + 2, y, W - 4);                          // A
    if (m & 0x02) vseg(x + W - T, y + 2, mid - 1);                // B
    if (m & 0x04) vseg(x + W - T, y + mid + T - 1, H - mid - T - 1); // C
    if (m & 0x08) hseg(x + 2, y + H - T, W - 4);                  // D
    if (m & 0x10) vseg(x, y + mid + T - 1, H - mid - T - 1);      // E
    if (m & 0x20) vseg(x, y + 2, mid - 1);                        // F
    if (m & 0x40) hseg(x + 2, y + mid, W - 4);                    // G
}

// Compact 5x7 full printable ASCII bitmap font (columns, bit0=top..bit6=bottom) for H1/H4 info screens
static const uint8_t kFont5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // ' ' (32)
    {0x00,0x00,0x5F,0x00,0x00}, // '!'
    {0x00,0x07,0x00,0x07,0x00}, // '"'
    {0x14,0x7F,0x14,0x7F,0x14}, // '#'
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$'
    {0x23,0x13,0x08,0x64,0x62}, // '%'
    {0x36,0x49,0x55,0x22,0x50}, // '&'
    {0x00,0x05,0x03,0x00,0x00}, // '''
    {0x00,0x1C,0x22,0x41,0x00}, // '('
    {0x00,0x41,0x22,0x1C,0x00}, // ')'
    {0x14,0x08,0x3E,0x08,0x14}, // '*'
    {0x08,0x08,0x3E,0x08,0x08}, // '+'
    {0x00,0x50,0x30,0x00,0x00}, // ','
    {0x08,0x08,0x08,0x08,0x08}, // '-'
    {0x00,0x60,0x60,0x00,0x00}, // '.'
    {0x20,0x10,0x08,0x04,0x02}, // '/'
    {0x3E,0x51,0x49,0x45,0x3E}, // '0'
    {0x00,0x42,0x7F,0x40,0x00}, // '1'
    {0x42,0x61,0x51,0x49,0x46}, // '2'
    {0x21,0x41,0x45,0x4B,0x31}, // '3'
    {0x18,0x14,0x12,0x7F,0x10}, // '4'
    {0x27,0x45,0x45,0x45,0x39}, // '5'
    {0x3C,0x4A,0x49,0x49,0x30}, // '6'
    {0x01,0x71,0x09,0x05,0x03}, // '7'
    {0x36,0x49,0x49,0x49,0x36}, // '8'
    {0x06,0x49,0x49,0x29,0x1E}, // '9'
    {0x00,0x36,0x36,0x00,0x00}, // ':'
    {0x00,0x56,0x36,0x00,0x00}, // ';'
    {0x08,0x14,0x22,0x41,0x00}, // '<'
    {0x14,0x14,0x14,0x14,0x14}, // '='
    {0x00,0x41,0x22,0x14,0x08}, // '>'
    {0x02,0x01,0x51,0x09,0x06}, // '?'
    {0x32,0x49,0x79,0x41,0x3E}, // '@'
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A'
    {0x7F,0x49,0x49,0x49,0x36}, // 'B'
    {0x3E,0x41,0x41,0x41,0x22}, // 'C'
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D'
    {0x7F,0x49,0x49,0x49,0x41}, // 'E'
    {0x7F,0x09,0x09,0x09,0x01}, // 'F'
    {0x3E,0x41,0x49,0x49,0x7A}, // 'G'
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H'
    {0x00,0x41,0x7F,0x41,0x00}, // 'I'
    {0x20,0x40,0x41,0x3F,0x01}, // 'J'
    {0x7F,0x08,0x14,0x22,0x41}, // 'K'
    {0x7F,0x40,0x40,0x40,0x40}, // 'L'
    {0x7F,0x02,0x0C,0x02,0x7F}, // 'M'
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N'
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O'
    {0x7F,0x09,0x09,0x09,0x06}, // 'P'
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q'
    {0x7F,0x09,0x19,0x29,0x46}, // 'R'
    {0x46,0x49,0x49,0x49,0x31}, // 'S'
    {0x01,0x01,0x7F,0x01,0x01}, // 'T'
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U'
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V'
    {0x3F,0x40,0x38,0x40,0x3F}, // 'W'
    {0x63,0x14,0x08,0x14,0x63}, // 'X'
    {0x07,0x08,0x70,0x08,0x07}, // 'Y'
    {0x61,0x51,0x49,0x45,0x43}, // 'Z'
    {0x00,0x7F,0x41,0x41,0x00}, // '['
    {0x02,0x04,0x08,0x10,0x20}, // '\'
    {0x00,0x41,0x41,0x7F,0x00}, // ']'
    {0x04,0x02,0x01,0x02,0x04}, // '^'
    {0x40,0x40,0x40,0x40,0x40}, // '_'
    {0x00,0x01,0x02,0x04,0x00}, // '`'
    {0x20,0x54,0x54,0x54,0x78}, // 'a'
    {0x7F,0x48,0x44,0x44,0x38}, // 'b'
    {0x38,0x44,0x44,0x44,0x20}, // 'c'
    {0x38,0x44,0x44,0x48,0x7F}, // 'd'
    {0x38,0x54,0x54,0x54,0x18}, // 'e'
    {0x08,0x7E,0x09,0x01,0x02}, // 'f'
    {0x0C,0x52,0x52,0x52,0x3E}, // 'g'
    {0x7F,0x08,0x04,0x04,0x78}, // 'h'
    {0x00,0x44,0x7D,0x40,0x00}, // 'i'
    {0x20,0x40,0x44,0x3D,0x00}, // 'j'
    {0x7F,0x10,0x28,0x44,0x00}, // 'k'
    {0x00,0x41,0x7F,0x40,0x00}, // 'l'
    {0x7C,0x04,0x18,0x04,0x78}, // 'm'
    {0x7C,0x08,0x04,0x04,0x78}, // 'n'
    {0x38,0x44,0x44,0x44,0x38}, // 'o'
    {0x7C,0x14,0x14,0x14,0x08}, // 'p'
    {0x08,0x14,0x14,0x18,0x7C}, // 'q'
    {0x7C,0x08,0x04,0x04,0x08}, // 'r'
    {0x48,0x54,0x54,0x54,0x20}, // 's'
    {0x04,0x3F,0x44,0x40,0x20}, // 't'
    {0x3C,0x40,0x40,0x20,0x7C}, // 'u'
    {0x1C,0x20,0x40,0x20,0x1C}, // 'v'
    {0x3C,0x40,0x30,0x40,0x3C}, // 'w'
    {0x44,0x28,0x10,0x28,0x44}, // 'x'
    {0x0C,0x50,0x50,0x50,0x3C}, // 'y'
    {0x44,0x64,0x54,0x4C,0x44}, // 'z'
};

static void DrawScaledText(uint16_t* fb, int x, int y, const std::string& text, int scale, uint16_t col) {
    int adv = 5 * scale + scale;
    for (char raw_ch : text) {
        int idx = static_cast<int>(static_cast<unsigned char>(raw_ch)) - 32;
        if (idx >= 0 && idx < static_cast<int>(sizeof(kFont5x7) / sizeof(kFont5x7[0]))) {
            for (int c = 0; c < 5; ++c) {
                uint8_t col_bits = kFont5x7[idx][c];
                for (int r = 0; r < 7; ++r) {
                    if (col_bits & (1u << r)) {
                        FillRect(fb, x + c * scale, y + r * scale, scale, scale, col);
                    }
                }
            }
        }
        x += adv;
    }
}

static void DrawCenteredTextInEye(uint16_t* fb, int eye_x0, int y, const std::string& text, int scale, uint16_t col) {
    if (text.empty()) return;
    int w = static_cast<int>(text.size()) * (6 * scale) - scale;
    int x = eye_x0 + (128 - w) / 2;
    DrawScaledText(fb, x, y, text, scale, col);
}

// Geometric Wi-Fi signal arcs icon centered at (cx, cy_base)
[[maybe_unused]] static void DrawWifiIcon(uint16_t* fb, int cx, int cy_base, uint16_t col) {
    FillCircle(fb, cx, cy_base, 3, col);
    const int radii[3] = {10, 17, 24};
    for (int r : radii) {
        int ro2 = (r + 1) * (r + 1);
        int ri2 = (r - 1) * (r - 1);
        for (int dy = -r - 1; dy <= 0; ++dy) {
            for (int dx = -r - 1; dx <= r + 1; ++dx) {
                if (abs(dx) > -dy + 2) continue;  // ~90-degree upper fan
                int d2 = dx * dx + dy * dy;
                if (d2 >= ri2 && d2 <= ro2) {
                    PutPx(fb, cx + dx, cy_base + dy, col);
                }
            }
        }
    }
}

// Crisp 8x12 compact ASCII glyphs (stored as 12 rows of uint8_t, MSB left)
struct Glyph8x12 {
    char ch;
    uint8_t rows[12];
};

static const Glyph8x12 kFont8x12[] = {
    {'0', {0x3C,0x66,0x6E,0x76,0x66,0x66,0x66,0x66,0x66,0x66,0x3C,0x00}},
    {'1', {0x18,0x38,0x78,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x7E,0x00}},
    {'2', {0x3C,0x66,0x66,0x06,0x0C,0x18,0x30,0x60,0x60,0x66,0x7E,0x00}},
    {'3', {0x3C,0x66,0x06,0x06,0x1C,0x06,0x06,0x06,0x06,0x66,0x3C,0x00}},
    {'4', {0x0C,0x1C,0x3C,0x6C,0x6C,0xCC,0xFE,0x0C,0x0C,0x0C,0x1E,0x00}},
    {'5', {0x7E,0x60,0x60,0x60,0x7C,0x06,0x06,0x06,0x06,0x66,0x3C,0x00}},
    {'6', {0x1C,0x30,0x60,0x60,0x7C,0x66,0x66,0x66,0x66,0x66,0x3C,0x00}},
    {'7', {0x7E,0x66,0x06,0x0C,0x0C,0x18,0x18,0x30,0x30,0x30,0x30,0x00}},
    {'8', {0x3C,0x66,0x66,0x66,0x3C,0x66,0x66,0x66,0x66,0x66,0x3C,0x00}},
    {'9', {0x3C,0x66,0x66,0x66,0x66,0x3E,0x06,0x06,0x0C,0x18,0x70,0x00}},
    {'-', {0x00,0x00,0x00,0x00,0x00,0x7E,0x7E,0x00,0x00,0x00,0x00,0x00}},
    {':', {0x00,0x00,0x18,0x18,0x00,0x00,0x00,0x18,0x18,0x00,0x00,0x00}},
    {'%', {0x62,0x64,0x04,0x08,0x08,0x10,0x10,0x20,0x26,0x46,0x00,0x00}},
    {'C', {0x3C,0x66,0x60,0x60,0x60,0x60,0x60,0x60,0x60,0x66,0x3C,0x00}},
    {'H', {0x66,0x66,0x66,0x66,0x66,0x7E,0x66,0x66,0x66,0x66,0x66,0x00}},
    {'G', {0x3C,0x66,0x60,0x60,0x60,0x6E,0x66,0x66,0x66,0x66,0x3E,0x00}},
    {' ', {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}},
};

static void DrawAsciiStr(uint16_t* fb, int x, int y, const char* s, uint16_t col) {
    while (s && *s) {
        const Glyph8x12* g = nullptr;
        for (const auto& item : kFont8x12) {
            if (item.ch == *s) { g = &item; break; }
        }
        if (g) {
            for (int row = 0; row < 12; ++row) {
                uint8_t bits = g->rows[row];
                for (int col_i = 0; col_i < 8; ++col_i) {
                    if (bits & (0x80u >> col_i)) {
                        PutPx(fb, x + col_i, y + row, col);
                    }
                }
            }
        }
        x += 8;
        s++;
    }
}

// 12x12 Chinese weekday glyphs: 0=周, 1=日, 2=一, 3=二, 4=三, 5=四, 6=五, 7=六
// Each row is uint16_t using top 12 bits (0x800 >> col)
static const uint16_t kCnWeekday[8][12] = {
    // 周
    {0x7FE,0x402,0x5FA,0x442,0x5FA,0x402,0x5FA,0x50A,0x50A,0x5FA,0x402,0x806},
    // 日
    {0x3FC,0x204,0x204,0x204,0x204,0x3FC,0x204,0x204,0x204,0x204,0x3FC,0x000},
    // 一
    {0x000,0x000,0x000,0x000,0x000,0x7FE,0x7FE,0x000,0x000,0x000,0x000,0x000},
    // 二
    {0x000,0x000,0x3FC,0x3FC,0x000,0x000,0x000,0x000,0x7FE,0x7FE,0x000,0x000},
    // 三
    {0x000,0x3FC,0x3FC,0x000,0x000,0x1F8,0x1F8,0x000,0x000,0x7FE,0x7FE,0x000},
    // 四
    {0x000,0x7FE,0x492,0x492,0x492,0x492,0x512,0x61C,0x402,0x402,0x7FE,0x000},
    // 五
    {0x000,0x7FE,0x080,0x080,0x3FC,0x084,0x084,0x084,0x084,0x084,0x7FE,0x000},
    // 六
    {0x040,0x040,0x000,0x7FE,0x000,0x000,0x110,0x110,0x208,0x208,0x404,0x802},
};

static void DrawCnGlyph12(uint16_t* fb, int x, int y, int idx, uint16_t col) {
    if (idx < 0 || idx >= 8) return;
    for (int r = 0; r < 12; ++r) {
        uint16_t bits = kCnWeekday[idx][r];
        for (int c = 0; c < 12; ++c) {
            if (bits & (0x800u >> c)) {
                PutPx(fb, x + c, y + r, col);
            }
        }
    }
}

// Draw a vector battery icon (22x12) + percentage text centered in left eye
// [P1] When <=5% and not charging, blink percentage text using existing 1Hz colon_on beat (0 extra redraws!)
static void DrawBatteryStrip(uint16_t* fb, int y, int pct, bool charging, bool night_now, bool blink_on) {
    uint16_t col = night_now ? Rgb565(180, 120, 48)
                             : (charging ? Rgb565(64, 235, 110)
                                         : (pct <= 20 ? Rgb565(255, 64, 64)
                                                      : Rgb565(110, 225, 255)));
    bool critical = (!charging && pct >= 0 && pct <= 5);
    char txt[16];
    if (pct < 0) {
        snprintf(txt, sizeof(txt), "--%%");
    } else if (charging) {
        snprintf(txt, sizeof(txt), "CHG %d%%", pct);
    } else {
        snprintf(txt, sizeof(txt), "%d%%", pct);
    }
    int tw = static_cast<int>(strlen(txt)) * 8;
    int icon_w = 24;
    int total_w = icon_w + 6 + tw;
    int x0 = (128 - total_w) / 2;

    // Battery body 21x12 + positive terminal tip 3x6
    DrawRectOutline(fb, x0, y, 21, 12, col);
    FillRect(fb, x0 + 21, y + 3, 3, 6, col);
    if (pct > 0 && (!critical || blink_on)) {
        int fill_w = std::clamp((pct * 17 + 50) / 100, 1, 17);
        FillRect(fb, x0 + 2, y + 2, fill_w, 8, col);
    }
    if (!critical || blink_on) {
        DrawAsciiStr(fb, x0 + icon_w + 6, y, txt, col);
    }
}

// [Stage 13] Draw crisp 2x temperature string with tight custom degree ring (e.g. "24°C" / "--°C")
static void DrawTempCentered(uint16_t* fb, int eye_cx, int y, bool wx_valid, int temp_c, uint16_t col) {
    char num[12];
    if (wx_valid) {
        snprintf(num, sizeof(num), "%d", std::clamp(temp_c, -99, 99));
    } else {
        snprintf(num, sizeof(num), "--");
    }
    constexpr int scale = 2;
    constexpr int char_w = 5 * scale;
    constexpr int adv = 6 * scale;
    int num_len = static_cast<int>(strlen(num));
    int deg_slot = 7;  // 5x5 hollow degree ring + 2px gap
    int total_w = num_len * adv + deg_slot + char_w;
    int x = eye_cx - total_w / 2;

    DrawScaledText(fb, x, y, num, scale, col);
    int dx = x + num_len * adv;
    // Crisp 5x5 hollow degree ring aligned to top of digits
    PutPx(fb, dx + 1, y,     col); PutPx(fb, dx + 2, y,     col); PutPx(fb, dx + 3, y,     col);
    PutPx(fb, dx,     y + 1, col); PutPx(fb, dx + 4, y + 1, col);
    PutPx(fb, dx,     y + 2, col); PutPx(fb, dx + 4, y + 2, col);
    PutPx(fb, dx,     y + 3, col); PutPx(fb, dx + 4, y + 3, col);
    PutPx(fb, dx + 1, y + 4, col); PutPx(fb, dx + 2, y + 4, col); PutPx(fb, dx + 3, y + 4, col);
    DrawScaledText(fb, dx + deg_slot, y, "C", scale, col);
}

// [Stage 13] Blit pre-rendered 104x78 movie-grade OLED weather sprite (256-color RGB565 LUT from Flash .rodata)
static void DrawWeatherSpriteEye(uint16_t* fb, uint8_t wx_type, int wx_frame,
                                 bool wx_valid, int temp_c, bool night_now) {
    constexpr int cx = 192;
    constexpr int cy = 64;
    const uint16_t bg_col   = night_now ? Rgb565(3, 5, 10)     : Rgb565(6, 10, 22);
    const uint16_t ring_col = night_now ? Rgb565(18, 26, 44)   : Rgb565(24, 52, 92);
    const uint16_t temp_col = night_now ? Rgb565(190, 132, 48) : Rgb565(255, 224, 112);

    FillRect(fb, 128, 0, 128, kH, bg_col);

    int wt = std::clamp<int>(wx_type, 0, kWxCount - 1);
    int wf = ((wx_frame % kWxFrames) + kWxFrames) % kWxFrames;
    const uint16_t* pal = kWxPalettes[wt];
    const uint8_t*  pix = kWxPixels[wt][wf];

    constexpr int x0 = 128 + (128 - kWxWidth) / 2;  // 140
    constexpr int y0 = 10;
    constexpr int r_clip2 = 59 * 59;

    for (int sy = 0; sy < kWxHeight; ++sy) {
        int dy = (y0 + sy) - cy;
        int dy2 = dy * dy;
        uint16_t* dst = fb + (y0 + sy) * kW + x0;
        const uint8_t* src = pix + sy * kWxWidth;
        for (int sx = 0; sx < kWxWidth; ++sx) {
            int dx = (x0 + sx) - cx;
            if (dx * dx + dy2 <= r_clip2) {
                uint16_t c = pal[src[sx]];
                if (night_now) {
                    // Gently dim sprite by ~50% in night mode to match left clock
                    c = static_cast<uint16_t>((c >> 1) & 0x7BEFu);
                }
                dst[sx] = c;
            }
        }
    }

    DrawRing(fb, cx, cy, 61, 59, ring_col);
    DrawTempCentered(fb, cx, 93, wx_valid, temp_c, temp_col);
}

static const char* WxTypeName(uint8_t t) {
    switch (t) {
        case kWxSun:   return "SUN";
        case kWxNight: return "NIGHT";
        case kWxCloud: return "CLOUD";
        case kWxRain:  return "RAIN";
        case kWxStorm: return "STORM";
        case kWxSnow:  return "SNOW";
        default:       return "SUN";
    }
}

static uint8_t MapWmoToWxType(int wmo_code, int is_day) {
    if (wmo_code >= 95) return kWxStorm;
    if ((wmo_code >= 71 && wmo_code <= 77) || wmo_code == 85 || wmo_code == 86) return kWxSnow;
    if ((wmo_code >= 51 && wmo_code <= 67) || (wmo_code >= 80 && wmo_code <= 82)) return kWxRain;
    if (wmo_code >= 2) return kWxCloud;
    return (is_day == 0) ? kWxNight : kWxSun;
}

}  // namespace

bool TomIdleFace::Initialize(std::function<bool()> is_cast_active_cb) {
    if (initialized_) return true;
    is_cast_active_cb_ = std::move(is_cast_active_cb);

    // Load NVS preferences (default: delay=60s, night=true)
    nvs_handle_t h = 0;
    if (nvs_open("tom_cfg", NVS_READONLY, &h) == ESP_OK) {
        uint16_t d = 60;
        if (nvs_get_u16(h, "idle_face_s", &d) == ESP_OK) {
            delay_sec_.store(d);
        }
        uint8_t n = 1;
        if (nvs_get_u8(h, "idle_night", &n) == ESP_OK) {
            night_en_.store(n != 0);
        }
        int32_t lat_e4 = 0, lon_e4 = 0;
        if (nvs_get_i32(h, "wx_lat_e4", &lat_e4) == ESP_OK &&
            nvs_get_i32(h, "wx_lon_e4", &lon_e4) == ESP_OK &&
            (lat_e4 != 0 || lon_e4 != 0)) {
            std::lock_guard<std::mutex> lk(wx_mutex_);
            wx_lat_ = static_cast<float>(lat_e4) / 10000.0f;
            wx_lon_ = static_cast<float>(lon_e4) / 10000.0f;
            wx_geo_done_ = true;
            char cbuf[48] = {0};
            size_t clen = sizeof(cbuf);
            if (nvs_get_str(h, "wx_city", cbuf, &clen) == ESP_OK) {
                wx_city_ = cbuf;
            }
        }
        nvs_close(h);
    }

    fb_ = static_cast<uint16_t*>(
        heap_caps_malloc(kW * kH * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!fb_) {
        ESP_LOGE(TAG, "Failed to allocate 64KB PSRAM framebuffer for TomIdleFace!");
        return false;
    }

    initialized_ = true;
    ESP_LOGI(TAG, "TomIdleFace initialized (delay=%us, night=%d, 64KB PSRAM fb, 0B DRAM task)",
             (unsigned)delay_sec_.load(), (int)night_en_.load());
    return true;
}

void TomIdleFace::SetDelaySeconds(uint16_t sec) {
    delay_sec_.store(sec);
    nvs_handle_t h = 0;
    if (nvs_open("tom_cfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u16(h, "idle_face_s", sec);
        nvs_commit(h);
        nvs_close(h);
    }
    if (sec == 0 && active_.load()) {
        Exit();
    }
    ESP_LOGI(TAG, "Idle watchface delay set to %us (0=disabled)", (unsigned)sec);
}

void TomIdleFace::SetNightModeEnabled(bool en) {
    night_en_.store(en);
    nvs_handle_t h = 0;
    if (nvs_open("tom_cfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "idle_night", en ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
    if (!en) {
        TomSpiBridge::GetInstance().SetNightDim(false);
    }
    ESP_LOGI(TAG, "Idle watchface night mode set to %d", (int)en);
}

bool TomIdleFace::ShowNow() {
    if (!initialized_ || !fb_) return false;
    auto& bridge = TomSpiBridge::GetInstance();
    if (bridge.IsRepeaterActive()) return false;
    if (is_cast_active_cb_ && is_cast_active_cb_()) return false;
    manual_show_.store(true);
    return true;
}

void TomIdleFace::ExitSingEye() {
    if (!sing_active_.exchange(false)) return;
    // Short 4s grace window bridges intro->song or verse->verse gaps without lingering into normal chat!
    RefreshSingGraceWindow(4000000LL);
    auto& bridge = TomSpiBridge::GetInstance();
    bridge.SetSingBrightness(0);
    if (info_mode_.load() == kInfoNone && !active_.load()) {
        bridge.SetLcdLiveMode(false);
        if (bridge.IsListenEyeAllowed()) {
            bridge.SendSonixText(bridge.DefaultBlinkCmd());
        }
    }
    ESP_LOGI(TAG, "Exited Radiant Starlight Stage Singing Eye");
}

void TomIdleFace::PrepareForInfoOverlay() {
    active_.store(false);
    manual_show_.store(false);
    if (sing_active_.exchange(false)) {
        ArmSingStage(false);
    }
    auto& bridge = TomSpiBridge::GetInstance();
    bridge.SetSingBrightness(0);
    // Halt any active Sonix .savi animation (e.g. THINK_FX) so its next frame never races the static info screen!
    bridge.SendSonixText("stopAnimation()");
}

void TomIdleFace::Exit(bool cancel_pending) {
    if (cancel_pending) {
        manual_show_.store(false);
        ExitSingEye();
    }
    // Note: Exit() only leaves the standby watchface; high-priority info overlays (Wi-Fi config,
    // activation code, LAN token) are managed explicitly via HideInfo() or their auto-expiry!
    if (!active_.exchange(false)) {
        return;
    }
    auto& bridge = TomSpiBridge::GetInstance();
    bridge.SetNightDim(false);
    if (info_mode_.load() == kInfoNone && !sing_active_.load()) {
        bridge.SetLcdLiveMode(false);
    }
    ESP_LOGI(TAG, "Exited idle watchface -> restoring normal eyes");
}

void TomIdleFace::ShowWifiConfig(const std::string& ap_ssid, const std::string& url) {
    if (!initialized_ || !fb_) return;
    PrepareForInfoOverlay();
    // [Q1] Force 100% brightness (overrides 23:00-07:00 night dim) for crisp QR scanning
    TomSpiBridge::GetInstance().SetForceFullBrightness(true);
    {
        std::lock_guard<std::mutex> lk(info_mutex_);
        info_s1_ = ap_ssid;
        info_s2_ = url;
        info_next_token_.clear();
        info_next_token_ms_ = 0;
        info_expire_us_ = 0;  // stays up until config exits
        info_mode_.store(kInfoWifiConfig);
        info_dirty_.store(true);
    }
    next_check_us_.store(0);
    ESP_LOGI(TAG, "InfoScreen -> WiFi QR Config (%s / %s)", ap_ssid.c_str(), url.c_str());
}

void TomIdleFace::ShowActivationCode(const std::string& code) {
    if (!initialized_ || !fb_) return;
    PrepareForInfoOverlay();
    auto& bridge = TomSpiBridge::GetInstance();
    bridge.SetForceFullBrightness(false);
    bridge.SetNightDim(false);
    {
        std::lock_guard<std::mutex> lk(info_mutex_);
        info_s1_ = code;
        info_s2_ = "xiaozhi.me";
        info_next_token_.clear();
        info_next_token_ms_ = 0;
        info_expire_us_ = 0;  // stays up until activation completes
        info_mode_.store(kInfoActivation);
        info_dirty_.store(true);
    }
    next_check_us_.store(0);
    ESP_LOGI(TAG, "InfoScreen -> Activation Code (%s)", code.c_str());
}

void TomIdleFace::ShowText(const std::string& left_line, const std::string& right_line, int duration_ms) {
    if (!initialized_ || !fb_) return;
    PrepareForInfoOverlay();
    auto& bridge = TomSpiBridge::GetInstance();
    bridge.SetForceFullBrightness(false);
    bridge.SetNightDim(false);
    {
        std::lock_guard<std::mutex> lk(info_mutex_);
        info_s1_ = left_line;
        info_s2_ = right_line;
        info_next_token_.clear();
        info_next_token_ms_ = 0;
        info_expire_us_ = (duration_ms > 0) ? (esp_timer_get_time() + static_cast<int64_t>(duration_ms) * 1000LL) : 0;
        info_mode_.store(kInfoText);
        info_dirty_.store(true);
    }
    next_check_us_.store(0);
}

void TomIdleFace::ShowToken(const std::string& token, int duration_ms, const std::string& ip) {
    if (!initialized_ || !fb_) return;
    PrepareForInfoOverlay();
    auto& bridge = TomSpiBridge::GetInstance();
    // [v1.8.13.17] Left eye shows pixel-perfect App Pairing QR -> force 100% brightness for instant scan!
    bridge.SetForceFullBrightness(true);
    bridge.SetNightDim(false);
    {
        std::lock_guard<std::mutex> lk(info_mutex_);
        info_s1_ = ip.empty() ? "KEY" : ip;
        info_s2_ = token;
        info_next_token_.clear();
        info_next_ip_.clear();
        info_next_token_ms_ = 0;
        info_expire_us_ = (duration_ms > 0) ? (esp_timer_get_time() + static_cast<int64_t>(duration_ms) * 1000LL) : 0;
        info_mode_.store(kInfoToken);
        info_dirty_.store(true);
    }
    next_check_us_.store(0);
    ESP_LOGI(TAG, "InfoScreen -> Displaying App Pairing QR + LAN Token on eyes (%dms, ip=%s)", duration_ms, ip.c_str());
}

void TomIdleFace::ShowWifiOkThenToken(const std::string& ssid, const std::string& token, const std::string& ip) {
    if (!initialized_ || !fb_) return;
    PrepareForInfoOverlay();
    auto& bridge = TomSpiBridge::GetInstance();
    bridge.SetForceFullBrightness(false);
    bridge.SetNightDim(false);
    {
        std::lock_guard<std::mutex> lk(info_mutex_);
        info_s1_ = "WIFI OK";
        info_s2_ = ssid;
        info_next_token_ = token;
        info_next_ip_ = ip;
        info_next_token_ms_ = 60000;
        info_expire_us_ = esp_timer_get_time() + 2500000LL;  // 2.5s WIFI OK -> 60s App Pairing QR + LAN Token
        info_mode_.store(kInfoText);
        info_dirty_.store(true);
    }
    next_check_us_.store(0);
}

bool TomIdleFace::CanEncodeUserQr(const std::string& payload) {
    if (payload.empty() || payload.size() > 200) return false;
    uint8_t temp_buf[qrcodegen_BUFFER_LEN_FOR_VERSION(7)];
    uint8_t qr_buf[qrcodegen_BUFFER_LEN_FOR_VERSION(7)];
    return qrcodegen_encodeText(
        payload.c_str(), temp_buf, qr_buf,
        qrcodegen_Ecc_LOW, 1, 7, qrcodegen_Mask_AUTO, true);
}

void TomIdleFace::ShowUserQr(const std::string& payload, const std::string& label,
                             bool both_eyes, int duration_ms) {
    if (!initialized_ || !fb_ || payload.empty()) return;
    PrepareForInfoOverlay();
    auto& bridge = TomSpiBridge::GetInstance();
    // Force 100% full brightness (overrides night dim) for instant 0.1s camera scanning!
    bridge.SetForceFullBrightness(true);
    bridge.SetNightDim(false);
    {
        std::lock_guard<std::mutex> lk(info_mutex_);
        info_s1_ = payload;
        info_s2_ = label.empty() ? "SCAN ME" : label;
        info_qr_both_.store(both_eyes);
        info_next_token_.clear();
        info_next_ip_.clear();
        info_next_token_ms_ = 0;
        info_expire_us_ = (duration_ms > 0) ? (esp_timer_get_time() + static_cast<int64_t>(duration_ms) * 1000LL) : 0;
        info_mode_.store(kInfoUserQr);
        info_dirty_.store(true);
    }
    next_check_us_.store(0);
    ESP_LOGI(TAG, "InfoScreen -> User QR (%uB, label=%s, both=%d, dur=%dms)",
             (unsigned)payload.size(), label.c_str(), both_eyes ? 1 : 0, duration_ms);
}

bool TomIdleFace::IsNightHoursNow() const {
    if (!night_en_.load()) return false;
    if (!ServerTimeReady()) return false;
    time_t t_now = time(nullptr);
    struct tm tm_loc{};
    gmtime_r(&t_now, &tm_loc);
    return (tm_loc.tm_hour >= 23 || tm_loc.tm_hour < 7);
}

void TomIdleFace::ShowLowBatteryFlash(int bat_pct) {
    if (!initialized_ || !fb_) return;
    // Never overwrite active Wi-Fi QR, activation code, or token screen!
    if (info_mode_.load() != kInfoNone) return;
    PrepareForInfoOverlay();
    char pbuf[16];
    snprintf(pbuf, sizeof(pbuf), "%d%%", std::clamp(bat_pct, 0, 100));
    int64_t now = esp_timer_get_time();
    {
        std::lock_guard<std::mutex> lk(info_mutex_);
        info_s1_ = "LOW BAT";
        info_s2_ = pbuf;
        info_next_token_.clear();
        info_next_token_ms_ = 0;
        info_expire_us_ = now + 2000000LL;  // 2s flashing red battery warning
        info_next_blink_us_ = now + 350000LL;
        info_blink_on_ = true;
        info_mode_.store(kInfoLowBatt);
        info_dirty_.store(true);
    }
    next_check_us_.store(0);
}

void TomIdleFace::HideInfo() {
    bool was = (info_mode_.exchange(kInfoNone) != kInfoNone);
    info_dirty_.store(false);
    auto& bridge = TomSpiBridge::GetInstance();
    bridge.SetForceFullBrightness(false);
    {
        std::lock_guard<std::mutex> lk(info_mutex_);
        info_expire_us_ = 0;
        info_next_token_.clear();
        info_next_ip_.clear();
        info_next_token_ms_ = 0;
    }
    if (was && !active_.load()) {
        bridge.SetLcdLiveMode(false);
        // Restore natural eyes immediately when idle & not running a custom skin loop
        if (bridge.IsListenEyeAllowed() && !bridge.IsCustomSkinMode() &&
            !bridge.IsSonixSpeakerBusy() && bridge.GetSpeakerQueued() == 0) {
            bridge.SendSonixText(bridge.DefaultBlinkCmd());
        }
        ESP_LOGI(TAG, "InfoScreen hidden -> restoring normal eyes");
    }
}

void TomIdleFace::HideActivationIfShown() {
    if (info_mode_.load() == kInfoActivation) {
        HideInfo();
    }
}

void TomIdleFace::RenderInfoScreen(uint8_t mode, const std::string& s1, const std::string& s2, bool blink_on) {
    const uint16_t bg_col   = Rgb565(6, 12, 26);
    const uint16_t ring_l   = Rgb565(22, 74, 120);
    const uint16_t ring_r   = Rgb565(22, 92, 110);
    const uint16_t white    = 0xFFDE;
    const uint16_t cyan     = Rgb565(80, 230, 255);
    const uint16_t gold     = Rgb565(255, 210, 64);
    const uint16_t green    = Rgb565(72, 240, 120);

    FillRect(fb_, 0, 0, kW, kH, bg_col);
    DrawRing(fb_, 64, 64, 61, 59, ring_l);
    DrawRing(fb_, 192, 64, 61, 59, ring_r);

    if (mode == kInfoWifiConfig) {
        // Extract AP suffix (last 4 chars after '-') for right-eye backup display
        std::string suffix = s1;
        size_t dash = s1.rfind('-');
        if (dash != std::string::npos && dash + 1 < s1.size()) {
            suffix = s1.substr(dash + 1);
        } else if (s1.size() > 4) {
            suffix = s1.substr(s1.size() - 4);
        }

        // [Q1] Left eye (x 0..127): pure WHITE background + BLACK standard Wi-Fi QR code!
        // Format: WIFI:T:nopass;S:<escaped_ssid>;; (open hotspot only; NEVER contains home Wi-Fi or LAN token)
        std::string escaped_ssid;
        escaped_ssid.reserve(s1.size() + 4);
        for (char ch : s1) {
            if (ch == '\\' || ch == ';' || ch == ',' || ch == ':' || ch == '"') {
                escaped_ssid.push_back('\\');
            }
            escaped_ssid.push_back(ch);
        }
        std::string payload = "WIFI:T:nopass;S:" + escaped_ssid + ";;";

        uint8_t temp_buf[qrcodegen_BUFFER_LEN_FOR_VERSION(4)];
        uint8_t qr_buf[qrcodegen_BUFFER_LEN_FOR_VERSION(4)];
        bool qr_ok = qrcodegen_encodeText(
            payload.c_str(), temp_buf, qr_buf,
            qrcodegen_Ecc_MEDIUM, 1, 4, qrcodegen_Mask_AUTO, true);
        if (!qr_ok) {
            qr_ok = qrcodegen_encodeText(
                payload.c_str(), temp_buf, qr_buf,
                qrcodegen_Ecc_LOW, 1, 4, qrcodegen_Mask_AUTO, true);
        }

        if (qr_ok) {
            int qr_size = qrcodegen_getSize(qr_buf);
            // Pure white background across entire left eye gives generous quiet zone around all 4 edges!
            FillRect(fb_, 0, 0, 128, kH, 0xFFFF);
            int cell = std::max(1, 120 / (qr_size + 4));  // quiet zone >= 2 modules each side
            int draw_px = qr_size * cell;
            int ox = (128 - draw_px) / 2;
            int oy = (128 - draw_px) / 2;
            for (int y = 0; y < qr_size; ++y) {
                for (int x = 0; x < qr_size; ++x) {
                    if (qrcodegen_getModule(qr_buf, x, y)) {
                        FillRect(fb_, ox + x * cell, oy + y * cell, cell, cell, 0x0000);
                    }
                }
            }
            ESP_LOGI(TAG, "Rendered WiFi QR on left eye: '%s' (v=%d size=%d cell=%dpx)",
                     payload.c_str(), (qr_size - 17) / 4, qr_size, cell);
        } else {
            // Fallback text if QR encode unexpectedly fails
            DrawCenteredTextInEye(fb_, 0, 20, "WIFI AP", 1, cyan);
            DrawCenteredTextInEye(fb_, 0, 44, suffix, 3, gold);
            DrawCenteredTextInEye(fb_, 0, 84, "TalkingTom", 1, white);
        }

        // [Q1] Right eye (x 128..255): backup info -> SCAN QR + AP suffix (big) + 192.168.4.1
        std::string host = s2;
        if (host.rfind("http://", 0) == 0) host = host.substr(7);
        if (host.rfind("https://", 0) == 0) host = host.substr(8);
        while (!host.empty() && host.back() == '/') host.pop_back();
        if (host.empty()) host = "192.168.4.1";

        DrawCenteredTextInEye(fb_, 128, 22, "SCAN QR", 1, cyan);
        DrawCenteredTextInEye(fb_, 128, 42, suffix, 3, gold);
        DrawCenteredTextInEye(fb_, 128, 80, host.substr(0, 16), 1, white);
        DrawCenteredTextInEye(fb_, 128, 96, "TalkingTom", 1, cyan);
    } else if (mode == kInfoActivation) {
        // Left eye: first 3 digits in big 7-segment + xiaozhi.me
        // Right eye: last 3 digits in big 7-segment + BIND CODE
        auto draw_digit = [&](int eye_x0, int slot, char ch) {
            int v = (ch >= '0' && ch <= '9') ? (ch - '0') : 10;
            DrawSeg7Digit(fb_, eye_x0 + 24 + slot * 28, 28, v, gold);
        };
        for (int i = 0; i < 3; ++i) {
            draw_digit(0, i, (i < static_cast<int>(s1.size())) ? s1[i] : '-');
        }
        DrawCenteredTextInEye(fb_, 0, 86, "xiaozhi.me", 1, cyan);

        for (int i = 0; i < 3; ++i) {
            int idx = i + 3;
            draw_digit(128, i, (idx < static_cast<int>(s1.size())) ? s1[idx] : '-');
        }
        DrawCenteredTextInEye(fb_, 128, 86, "BIND CODE", 1, white);
    } else if (mode == kInfoToken) {
        // [v1.8.13.17] Left eye: 100% brightness pixel-perfect App Pairing QR ("tomone://pair?ip=...&k=...")
        bool has_ip = (!s1.empty() && s1 != "KEY");
        std::string pair_payload = has_ip
            ? ("tomone://pair?ip=" + s1 + "&k=" + s2)
            : ("tomone://pair?k=" + s2);

        uint8_t temp_buf[qrcodegen_BUFFER_LEN_FOR_VERSION(6)];
        uint8_t qr_buf[qrcodegen_BUFFER_LEN_FOR_VERSION(6)];
        // Prefer QR V1..V3 with ECC_LOW (up to 53B -> 29x29 modules = huge 3px/module = 87x87px!)
        bool qr_ok = qrcodegen_encodeText(
            pair_payload.c_str(), temp_buf, qr_buf,
            qrcodegen_Ecc_LOW, 1, 3, qrcodegen_Mask_AUTO, true);
        if (!qr_ok) {
            qr_ok = qrcodegen_encodeText(
                pair_payload.c_str(), temp_buf, qr_buf,
                qrcodegen_Ecc_LOW, 1, 6, qrcodegen_Mask_AUTO, true);
        }

        if (qr_ok) {
            FillRect(fb_, 0, 0, 128, kH, 0xFFFF);
            int qr_size = qrcodegen_getSize(qr_buf);
            int cell = std::max(1, 90 / qr_size);
            int draw_px = qr_size * cell;
            int ox = (128 - draw_px) / 2;
            int oy = (128 - draw_px) / 2;
            for (int y = 0; y < qr_size; ++y) {
                for (int x = 0; x < qr_size; ++x) {
                    if (qrcodegen_getModule(qr_buf, x, y)) {
                        FillRect(fb_, ox + x * cell, oy + y * cell, cell, cell, 0x0000);
                    }
                }
            }
            ESP_LOGI(TAG, "Rendered App Pairing QR on left eye: v=%d size=%d cell=%dpx (%uB)",
                     (qr_size - 17) / 4, qr_size, cell, (unsigned)pair_payload.size());
        } else {
            DrawCenteredTextInEye(fb_, 0, 28, "KEY", 3, gold);
            DrawCenteredTextInEye(fb_, 0, 60, "LAN TOKEN", 1, cyan);
            if (has_ip) DrawCenteredTextInEye(fb_, 0, 78, s1.substr(0, 16), 1, white);
        }

        // Right eye: SCAN APP + 16-char token (2 crisp lines) + LAN IP
        std::string line1 = s2.substr(0, std::min<size_t>(8, s2.size()));
        std::string line2 = (s2.size() > 8) ? s2.substr(8, 8) : "";
        DrawCenteredTextInEye(fb_, 128, 22, "SCAN APP", 1, cyan);
        DrawCenteredTextInEye(fb_, 128, 38, line1, 2, white);
        if (!line2.empty()) {
            DrawCenteredTextInEye(fb_, 128, 58, line2, 2, gold);
        }
        if (has_ip) {
            DrawCenteredTextInEye(fb_, 128, 82, s1.substr(0, 16), 1, cyan);
            DrawCenteredTextInEye(fb_, 128, 96, "PAIR CODE", 1, white);
        } else {
            DrawCenteredTextInEye(fb_, 128, 86, "PAIR CODE", 1, cyan);
        }
    } else if (mode == kInfoUserQr) {
        // [v1.8.13.15] Pixel-perfect lossless RGB565 QR code fitted cleanly inside the 90x90 inscribed square
        // of each 128x128 round LCD (V1..V7 = 21..45 modules, >=2px/module, pure white quiet zone all around!)
        uint8_t temp_buf[qrcodegen_BUFFER_LEN_FOR_VERSION(7)];
        uint8_t qr_buf[qrcodegen_BUFFER_LEN_FOR_VERSION(7)];
        bool qr_ok = qrcodegen_encodeText(
            s1.c_str(), temp_buf, qr_buf,
            qrcodegen_Ecc_MEDIUM, 1, 7, qrcodegen_Mask_AUTO, true);
        if (!qr_ok) {
            qr_ok = qrcodegen_encodeText(
                s1.c_str(), temp_buf, qr_buf,
                qrcodegen_Ecc_LOW, 1, 7, qrcodegen_Mask_AUTO, true);
        }

        auto draw_qr_eye = [&](int eye_x0) {
            // Pure white background across entire circular eye -> generous quiet zone around all 4 edges!
            FillRect(fb_, eye_x0, 0, 128, kH, 0xFFFF);
            int qr_size = qrcodegen_getSize(qr_buf);
            // Max inscribed square inside r=64 circle is 90.5px; 90/qr_size guarantees >=2px/module for V1..V7
            int cell = std::max(1, 90 / qr_size);
            int draw_px = qr_size * cell;
            int ox = eye_x0 + (128 - draw_px) / 2;
            int oy = (128 - draw_px) / 2;
            for (int y = 0; y < qr_size; ++y) {
                for (int x = 0; x < qr_size; ++x) {
                    if (qrcodegen_getModule(qr_buf, x, y)) {
                        FillRect(fb_, ox + x * cell, oy + y * cell, cell, cell, 0x0000);
                    }
                }
            }
        };

        if (qr_ok) {
            bool both = info_qr_both_.load();
            draw_qr_eye(0);
            if (both) {
                draw_qr_eye(128);
            } else {
                // Right eye: crisp dark cyber card with label
                std::string lbl = s2.empty() ? "SCAN ME" : s2;
                int sc = (lbl.size() <= 7) ? 2 : 1;
                DrawCenteredTextInEye(fb_, 128, 28, "SCAN QR", 1, cyan);
                DrawCenteredTextInEye(fb_, 128, sc == 2 ? 54 : 58, lbl.substr(0, 16), sc, gold);
                DrawCenteredTextInEye(fb_, 128, 88, "MY CODE", 1, white);
            }
            ESP_LOGI(TAG, "Rendered User QR: v=%d size=%d cell=%dpx both=%d",
                     (qrcodegen_getSize(qr_buf) - 17) / 4, qrcodegen_getSize(qr_buf),
                     std::max(1, 90 / qrcodegen_getSize(qr_buf)), both ? 1 : 0);
        } else {
            DrawCenteredTextInEye(fb_, 0, 50, "QR ERR", 2, gold);
            DrawCenteredTextInEye(fb_, 128, 54, "TOO LONG", 1, white);
        }
    } else if (mode == kInfoLowBatt) {
        // [P1] Severe <=5% low-battery 2s red flashing battery icon on both eyes
        const uint16_t red_hi = Rgb565(255, 42, 42);
        const uint16_t red_lo = Rgb565(96, 16, 16);
        const uint16_t col = blink_on ? red_hi : red_lo;
        DrawRing(fb_, 64, 64, 61, 59, col);
        DrawRing(fb_, 192, 64, 61, 59, col);
        auto draw_big_bat = [&](int eye_x0) {
            int bx = eye_x0 + 30;
            int by = 36;
            // Thick 60x32 battery outline + 6x14 terminal cap
            DrawRectOutline(fb_, bx, by, 60, 32, col);
            DrawRectOutline(fb_, bx + 1, by + 1, 58, 30, col);
            FillRect(fb_, bx + 60, by + 9, 6, 14, col);
            if (blink_on) {
                FillRect(fb_, bx + 5, by + 5, 8, 22, red_hi);
            }
        };
        draw_big_bat(0);
        DrawCenteredTextInEye(fb_, 0, 80, s1, 1, col);
        draw_big_bat(128);
        DrawCenteredTextInEye(fb_, 128, 76, s2, 2, col);
    } else {
        // Generic two-eye text (e.g. WIFI OK / SSID, WIFI SET / Starting)
        uint16_t c1 = (s1.find("OK") != std::string::npos) ? green : gold;
        int sc1 = (s1.size() <= 8) ? 2 : 1;
        DrawCenteredTextInEye(fb_, 0, sc1 == 2 ? 54 : 58, s1.substr(0, 16), sc1, c1);
        int sc2 = (s2.size() <= 8) ? 2 : 1;
        DrawCenteredTextInEye(fb_, 128, sc2 == 2 ? 54 : 58, s2.substr(0, 16), sc2, white);
    }
}

void TomIdleFace::RenderLeftEye(bool has_time, int hour, int min, int month, int day, int wday,
                                bool colon_on, int info_page, int bat_pct, bool charging,
                                bool night_now) {
    const uint16_t bg_col   = night_now ? Rgb565(3, 5, 10)   : Rgb565(6, 10, 22);
    const uint16_t ring_col = night_now ? Rgb565(18, 26, 44) : Rgb565(24, 52, 92);
    const uint16_t dig_col  = night_now ? Rgb565(200, 136, 48) : 0xFFDE;  // warm white
    const uint16_t sub_col  = night_now ? Rgb565(160, 110, 44) : Rgb565(130, 210, 255);

    // Clear left eye (0..127)
    FillRect(fb_, 0, 0, 128, kH, bg_col);
    DrawRing(fb_, 64, 64, 61, 59, ring_col);

    // Top tiny crescent moon indicator in night mode
    if (night_now) {
        FillCircle(fb_, 64, 15, 5, Rgb565(215, 175, 70));
        FillCircle(fb_, 67, 13, 4, bg_col);
    }

    // Left Eye: Big 7-segment HH:MM
    if (has_time) {
        DrawSeg7Digit(fb_, 10, 26, (hour / 10) % 10, dig_col);
        DrawSeg7Digit(fb_, 35, 26, hour % 10, dig_col);
        DrawSeg7Digit(fb_, 73, 26, (min / 10) % 10, dig_col);
        DrawSeg7Digit(fb_, 98, 26, min % 10, dig_col);
    } else {
        DrawSeg7Digit(fb_, 10, 26, 10, dig_col);
        DrawSeg7Digit(fb_, 35, 26, 10, dig_col);
        DrawSeg7Digit(fb_, 73, 26, 10, dig_col);
        DrawSeg7Digit(fb_, 98, 26, 10, dig_col);
    }
    if (colon_on) {
        FillRect(fb_, 61, 36, 5, 5, dig_col);
        FillRect(fb_, 61, 54, 5, 5, dig_col);
    }

    // Bottom info strip (alternating Date+Weekday <-> Battery)
    if (info_page == 0 && has_time) {
        char dbuf[12];
        snprintf(dbuf, sizeof(dbuf), "%02d-%02d ", month, day);
        // 6 ASCII chars (48px) + 周 (12px) + 2px + X (12px) = 74px -> centered at x=27
        int x0 = 27;
        DrawAsciiStr(fb_, x0, 84, dbuf, sub_col);
        DrawCnGlyph12(fb_, x0 + 48, 84, 0, sub_col);
        DrawCnGlyph12(fb_, x0 + 62, 84, 1 + (wday % 7), sub_col);
    } else {
        DrawBatteryStrip(fb_, 84, bat_pct, charging, night_now, colon_on);
    }
}

void TomIdleFace::RenderRightEye(uint8_t wx_type, int wx_frame, bool wx_valid, int temp_c, bool night_now) {
    if (wx_type == 0xFF) {
        // No current or cached forecast. Avoid substituting a fictitious sunny sky.
        FillRect(fb_, 128, 0, 128, 128, Rgb565(6, 10, 22));
        DrawCenteredTextInEye(fb_, 128, 48, "NO DATA", 2, Rgb565(158, 186, 218));
        DrawTempCentered(fb_, 192, 78, false, 0, Rgb565(158, 186, 218));
        return;
    }
    DrawWeatherSpriteEye(fb_, wx_type, wx_frame, wx_valid, temp_c, night_now);
}

void TomIdleFace::SetWeatherOverride(const std::string& mode) {
    std::string u;
    u.reserve(mode.size());
    for (char c : mode) {
        if (!std::isspace(static_cast<unsigned char>(c))) {
            u.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
        }
    }
    if (u == "RESET" || u == "RELOC" || u == "CLEAR_GEO") {
        ClearWeatherGeoCache();
        return;
    }
    if (u == "REFRESH" || u == "SYNC") {
        wx_force_refresh_.store(true);
        ESP_LOGI(TAG, "Weather manual refresh requested");
        return;
    }
    int8_t ov = -1;
    if (u == "SUN" || u == "SUNNY" || u == "CLEAR") ov = kWxSun;
    else if (u == "NIGHT" || u == "MOON") ov = kWxNight;
    else if (u == "CLOUD" || u == "CLOUDY") ov = kWxCloud;
    else if (u == "RAIN" || u == "RAINY") ov = kWxRain;
    else if (u == "STORM" || u == "THUNDER") ov = kWxStorm;
    else if (u == "SNOW" || u == "SNOWY") ov = kWxSnow;
    else ov = -1;  // AUTO
    {
        std::lock_guard<std::mutex> lk(wx_mutex_);
        wx_override_ = ov;
    }
    wx_dirty_.store(true);
    ESP_LOGI(TAG, "Weather mode -> %s", (ov < 0) ? "AUTO" : WxTypeName(static_cast<uint8_t>(ov)));
}

bool TomIdleFace::ClearWeatherGeoCache() {
    nvs_handle_t h = 0;
    if (nvs_open("tom_cfg", NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = true;
    for (const char* key : {"wx_lat_e4", "wx_lon_e4", "wx_city"}) {
        esp_err_t rc = nvs_erase_key(h, key);
        if (rc != ESP_OK && rc != ESP_ERR_NVS_NOT_FOUND) ok = false;
    }
    ok = nvs_commit(h) == ESP_OK && ok;
    nvs_close(h);
    if (!ok) return false;
    {
        std::lock_guard<std::mutex> lk(wx_mutex_);
        wx_geo_done_ = false;
        wx_lat_ = 0.0f;
        wx_lon_ = 0.0f;
        wx_city_.clear();
        wx_valid_ = false;
        wx_last_sync_us_ = 0;
    }
    wx_force_refresh_.store(true);
    wx_dirty_.store(true);
    ESP_LOGI(TAG, "Cleared cached weather geolocation (will re-detect city on next idle)");
    return true;
}

std::string TomIdleFace::GetWeatherSummary() const {
    std::lock_guard<std::mutex> lk(wx_mutex_);
    char buf[96];
    uint8_t eff = (wx_override_ >= 0) ? static_cast<uint8_t>(wx_override_) : wx_type_;
    if (wx_valid_) {
        snprintf(buf, sizeof(buf), "%s %dC%s%s",
                 WxTypeName(eff), wx_temp_c_,
                 wx_city_.empty() ? "" : " ",
                 wx_city_.c_str());
    } else if (wx_override_ >= 0) {
        snprintf(buf, sizeof(buf), "%s --C (manual)", WxTypeName(eff));
    } else {
        snprintf(buf, sizeof(buf), "pending");
    }
    return std::string(buf);
}

// [v1.8.13.3] Ultra-lightweight plain HTTP/1.0 GET via direct lwIP socket + PSRAM buffer.
// Eliminates EspHttp/EspTcp's extra 4KB DRAM tcp_receive task & internal rx_buffer (~10KB DRAM saved!),
// so weather sync succeeds reliably even when fragmented Idle dram_blk is ~6KB!
static bool HttpGetJsonLwip(const char* host, const char* path, char* psram_buf, size_t buf_cap,
                            const char** body_out) {
    auto is_idle = []() {
        return Application::GetInstance().GetDeviceState() == kDeviceStateIdle;
    };
    if (!psram_buf || buf_cap < 256 || !body_out || !is_idle()) return false;
    *body_out = nullptr;

    struct addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    struct addrinfo* res = nullptr;
    if (getaddrinfo(host, "80", &hints, &res) != 0 || !res) {
        return false;
    }
    if (!is_idle()) {
        freeaddrinfo(res);
        return false;
    }

    int fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd < 0) {
        freeaddrinfo(res);
        return false;
    }

    // Bounded non-blocking connect (max 4.5s, polled in 250ms slices so wake aborts immediately!)
    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    int rc = connect(fd, res->ai_addr, res->ai_addrlen);
    freeaddrinfo(res);
    if (rc < 0 && errno != EINPROGRESS) {
        close(fd);
        return false;
    }
    if (rc < 0) {
        bool connected = false;
        for (int slice = 0; slice < 18; ++slice) {  // 18 * 250ms = 4.5s max
            if (!is_idle()) { close(fd); return false; }
            fd_set wfds;
            FD_ZERO(&wfds);
            FD_SET(fd, &wfds);
            struct timeval ctv{0, 250000};
            int sel = select(fd + 1, nullptr, &wfds, nullptr, &ctv);
            if (sel < 0) { close(fd); return false; }
            if (sel > 0) {
                int so_err = 0;
                socklen_t so_len = sizeof(so_err);
                if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &so_len) == 0 && so_err == 0) {
                    connected = true;
                }
                break;
            }
        }
        if (!connected) {
            close(fd);
            return false;
        }
    }
    fcntl(fd, F_SETFL, flags);
    if (!is_idle()) {
        close(fd);
        return false;
    }

    struct timeval tv{0, 250000};  // 250ms recv slice timeout so wake aborts cleanly!
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    struct timeval stv{2, 500000};
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));

    char req[320];
    int rlen = snprintf(req, sizeof(req),
                        "GET %s HTTP/1.0\r\nHost: %s\r\nUser-Agent: TomOne\r\nConnection: close\r\n\r\n",
                        path, host);
    if (rlen <= 0 || rlen >= (int)sizeof(req)) {
        close(fd);
        return false;
    }
    int sent = 0;
    while (sent < rlen) {
        if (!is_idle()) { close(fd); return false; }
        int w = send(fd, req + sent, rlen - sent, 0);
        if (w <= 0) { close(fd); return false; }
        sent += w;
    }

    size_t total = 0;
    int expected_total = -1;
    int64_t rx_deadline = esp_timer_get_time() + 4500000LL;  // 4.5s total recv budget
    while (total + 1 < buf_cap && esp_timer_get_time() < rx_deadline) {
        if (!is_idle()) { close(fd); return false; }
        int r = recv(fd, psram_buf + total, buf_cap - 1 - total, 0);
        if (r < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) continue;
            break;
        }
        if (r == 0) break;
        total += static_cast<size_t>(r);
        psram_buf[total] = '\0';
        if (expected_total < 0) {
            char* he = strstr(psram_buf, "\r\n\r\n");
            if (he) {
                for (char* p = psram_buf; p + 15 < he; ++p) {
                    if (strncasecmp(p, "Content-Length:", 15) == 0) {
                        int cl = atoi(p + 15);
                        if (cl >= 0) {
                            expected_total = static_cast<int>((he - psram_buf) + 4 + cl);
                        }
                        break;
                    }
                }
            }
        }
        if (expected_total > 0 && static_cast<int>(total) >= expected_total) {
            break;
        }
    }
    close(fd);
    if (total < 16 || !is_idle()) return false;
    psram_buf[total] = '\0';

    char* hdr_end = strstr(psram_buf, "\r\n\r\n");
    if (!hdr_end) return false;
    // Verify HTTP 200 status line
    if (strncmp(psram_buf, "HTTP/1.", 7) != 0) return false;
    char* sp = strchr(psram_buf, ' ');
    if (!sp || sp >= hdr_end || strncmp(sp + 1, "200", 3) != 0) return false;
    *body_out = hdr_end + 4;
    return true;
}

void TomIdleFace::MaybeStartWeatherSync(int64_t now, bool can_sync) {
    if (!can_sync || wx_sync_in_flight_.load()) return;

    bool force = wx_force_refresh_.exchange(false);
    bool valid = false;
    int64_t last_us = 0;
    {
        std::lock_guard<std::mutex> lk(wx_mutex_);
        valid = wx_valid_;
        last_us = wx_last_sync_us_;
    }

    // Retry every 60s when weather is not yet synced (e.g. interrupted by early chat), every 30 min once valid
    bool due = force ||
               (last_us == 0 && now >= 15000000LL) ||
               (last_us > 0 && (now - last_us >= (valid ? 1800000000LL : 60000000LL)));
    if (!due) return;

    // [v1.8.13.3] Direct lwIP socket uses only 3.5KB task stack + PSRAM rx buf (zero EspTcp 4KB sub-task!),
    // so >=4.5KB largest DRAM block & >=14KB free DRAM is both safe AND works on fragmented post-chat Idle!
    auto& bridge = TomSpiBridge::GetInstance();
    if (!force && (now - bridge.GetLastActivityUs() < 10000000LL)) {
        return;
    }
    size_t dram_blk = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t dram_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (dram_blk < 5120U || dram_free < 14336U) {
        if (force) wx_force_refresh_.store(true);
        return;
    }

    {
        std::lock_guard<std::mutex> lk(wx_mutex_);
        wx_last_sync_us_ = now;
    }
    if (wx_sync_in_flight_.exchange(true)) return;

    // Short-lived one-shot Core 1 task (4KB stack freed immediately upon exit -> 0B persistent DRAM!)
    BaseType_t ok = xTaskCreatePinnedToCore(
        WeatherSyncTaskEntry, "tom_wx", 4096, this, 1, nullptr, 1);
    if (ok != pdPASS) {
        wx_sync_in_flight_.store(false);
        if (force) wx_force_refresh_.store(true);
        ESP_LOGW(TAG, "Failed to spawn one-shot weather sync task");
    }
}

void TomIdleFace::WeatherSyncTaskEntry(void* arg) {
    auto* self = static_cast<TomIdleFace*>(arg);
    self->RunWeatherSyncOnce();
    self->wx_sync_in_flight_.store(false);
    vTaskDelete(nullptr);
}

void TomIdleFace::RunWeatherSyncOnce() {
    auto is_idle = []() {
        return Application::GetInstance().GetDeviceState() == kDeviceStateIdle;
    };
    if (!is_idle()) return;

    char* rx_buf = static_cast<char*>(heap_caps_malloc(4096, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!rx_buf) return;

    bool geo_done = false;
    float lat = 0.0f, lon = 0.0f;
    {
        std::lock_guard<std::mutex> lk(wx_mutex_);
        geo_done = wx_geo_done_;
        lat = wx_lat_;
        lon = wx_lon_;
    }

    // 1) Plain-HTTP/1.0 IP geolocation with fast China-direct fallbacks:
    //    ipinfo.io (~0.38s) -> ipwho.is (~1.07s) -> ip-api.com (slow fallback), cached once in NVS!
    auto save_geo = [&](float la, float lo, const char* city_s) {
        lat = la;
        lon = lo;
        geo_done = true;
        {
            std::lock_guard<std::mutex> lk(wx_mutex_);
            wx_lat_ = lat;
            wx_lon_ = lon;
            wx_geo_done_ = true;
            if (city_s && city_s[0]) wx_city_ = city_s;
        }
        nvs_handle_t h = 0;
        if (nvs_open("tom_cfg", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_i32(h, "wx_lat_e4", static_cast<int32_t>(lroundf(lat * 10000.0f)));
            nvs_set_i32(h, "wx_lon_e4", static_cast<int32_t>(lroundf(lon * 10000.0f)));
            if (city_s && city_s[0]) nvs_set_str(h, "wx_city", city_s);
            nvs_commit(h);
            nvs_close(h);
        }
        ESP_LOGI(TAG, "Weather IP geo cached: %s (%.4f, %.4f)",
                 (city_s && city_s[0]) ? city_s : "?", lat, lon);
    };

    if (!geo_done && is_idle()) {
        const char* body = nullptr;
        // 1a) ipinfo.io (~0.38s direct from China)
        if (HttpGetJsonLwip("ipinfo.io", "/json", rx_buf, 4096, &body) && body) {
            cJSON* root = cJSON_Parse(body);
            if (root) {
                cJSON* jloc = cJSON_GetObjectItem(root, "loc");
                cJSON* jcity = cJSON_GetObjectItem(root, "city");
                if (cJSON_IsString(jloc) && jloc->valuestring) {
                    float la = 0.0f, lo = 0.0f;
                    if (sscanf(jloc->valuestring, "%f,%f", &la, &lo) == 2 && (la != 0.0f || lo != 0.0f)) {
                        save_geo(la, lo, cJSON_IsString(jcity) ? jcity->valuestring : "");
                    }
                }
                cJSON_Delete(root);
            }
        }
    }
    if (!geo_done && is_idle()) {
        const char* body = nullptr;
        // 1b) ipwho.is (~1.07s direct from China)
        if (HttpGetJsonLwip("ipwho.is", "/?fields=success,latitude,longitude,city", rx_buf, 4096, &body) && body) {
            cJSON* root = cJSON_Parse(body);
            if (root) {
                cJSON* jlat = cJSON_GetObjectItem(root, "latitude");
                cJSON* jlon = cJSON_GetObjectItem(root, "longitude");
                cJSON* jcity = cJSON_GetObjectItem(root, "city");
                if (cJSON_IsNumber(jlat) && cJSON_IsNumber(jlon)) {
                    save_geo(static_cast<float>(jlat->valuedouble), static_cast<float>(jlon->valuedouble),
                             cJSON_IsString(jcity) ? jcity->valuestring : "");
                }
                cJSON_Delete(root);
            }
        }
    }
    if (!geo_done && is_idle()) {
        const char* body = nullptr;
        // 1c) ip-api.com (final fallback)
        if (HttpGetJsonLwip("ip-api.com", "/json/?fields=status,lat,lon,city", rx_buf, 4096, &body) && body) {
            cJSON* root = cJSON_Parse(body);
            if (root) {
                cJSON* jlat = cJSON_GetObjectItem(root, "lat");
                cJSON* jlon = cJSON_GetObjectItem(root, "lon");
                cJSON* jcity = cJSON_GetObjectItem(root, "city");
                if (cJSON_IsNumber(jlat) && cJSON_IsNumber(jlon)) {
                    save_geo(static_cast<float>(jlat->valuedouble), static_cast<float>(jlon->valuedouble),
                             cJSON_IsString(jcity) ? jcity->valuestring : "");
                }
                cJSON_Delete(root);
            }
        }
    }
    if (!is_idle()) {
        free(rx_buf);
        return;
    }
    if (!geo_done) {
        free(rx_buf);
        ESP_LOGW(TAG, "Weather geo lookup failed; will retry in 60s");
        return;
    }

    // 2) Plain-HTTP/1.0 Open-Meteo real-time forecast (no API key, 0 TLS, 4KB PSRAM buf!)
    char path[180];
    snprintf(path, sizeof(path),
             "/v1/forecast?latitude=%.4f&longitude=%.4f"
             "&current=temperature_2m,weather_code,is_day&timezone=auto",
             lat, lon);
    const char* body = nullptr;
    if (HttpGetJsonLwip("api.open-meteo.com", path, rx_buf, 4096, &body) && body) {
        cJSON* root = cJSON_Parse(body);
        if (root) {
            cJSON* cur = cJSON_GetObjectItem(root, "current");
            if (cJSON_IsObject(cur)) {
                cJSON* jtemp = cJSON_GetObjectItem(cur, "temperature_2m");
                cJSON* jwmo  = cJSON_GetObjectItem(cur, "weather_code");
                cJSON* jday  = cJSON_GetObjectItem(cur, "is_day");
                if (cJSON_IsNumber(jtemp) && cJSON_IsNumber(jwmo)) {
                    int tc = static_cast<int>(lround(jtemp->valuedouble));
                    int wmo = jwmo->valueint;
                    int is_day = cJSON_IsNumber(jday) ? jday->valueint : 1;
                    uint8_t wt = MapWmoToWxType(wmo, is_day);
                    {
                        std::lock_guard<std::mutex> lk(wx_mutex_);
                        wx_temp_c_ = tc;
                        wx_type_ = wt;
                        wx_valid_ = true;
                    }
                    wx_dirty_.store(true);
                    ESP_LOGI(TAG, "Weather synced: %s %dC (WMO=%d is_day=%d)",
                             WxTypeName(wt), tc, wmo, is_day);
                }
            }
            cJSON_Delete(root);
        }
    }
    free(rx_buf);
}

void TomIdleFace::Tick() {
    if (!initialized_ || !fb_) return;
    int64_t now = esp_timer_get_time();
    if (now < next_check_us_.load()) return;

    auto& app = Application::GetInstance();
    auto& bridge = TomSpiBridge::GetInstance();
    bool cast_on = is_cast_active_cb_ && is_cast_active_cb_();

    // 小智设备状态切换算一次活动（重置 idle 表盘倒计时），离开 Speaking 时退出唱歌眼。
    {
        int st = static_cast<int>(app.GetDeviceState());
        if (st != prev_app_state_) {
            prev_app_state_ = st;
            bridge.NoteActivity();
            if (st != static_cast<int>(kDeviceStateSpeaking)) {
                ExitSingEye();
            }
        }
    }

    // [H1 + H4] High-priority Info Screen Overlay (Wi-Fi Config / Activation Code / LAN Token / Status)
    uint8_t imode = info_mode_.load();
    if (imode != kInfoNone) {
        if (cast_on) {
            HideInfo();
            return;
        }
        bool need_draw = info_dirty_.exchange(false);
        std::string s1, s2;
        bool expired = false;
        bool blink_on = true;
        std::string next_tok, next_ip;
        int next_tok_ms = 0;
        {
            std::lock_guard<std::mutex> lk(info_mutex_);
            if (info_expire_us_ > 0 && now >= info_expire_us_) {
                expired = true;
                next_tok = info_next_token_;
                next_ip = info_next_ip_;
                next_tok_ms = info_next_token_ms_;
            } else {
                if (imode == kInfoLowBatt && now >= info_next_blink_us_) {
                    info_blink_on_ = !info_blink_on_;
                    info_next_blink_us_ = now + 350000LL;
                    need_draw = true;
                }
                if (need_draw) {
                    s1 = info_s1_;
                    s2 = info_s2_;
                    blink_on = info_blink_on_;
                }
            }
        }
        if (expired) {
            if (!next_tok.empty()) {
                ShowToken(next_tok, next_tok_ms, next_ip);
                return;
            }
            HideInfo();
            next_check_us_.store(now + 200000LL);
            return;
        }
        if (need_draw) {
            info_epoch_ = bridge.BeginLcdFrameEpoch();
            RenderInfoScreen(imode, s1, s2, blink_on);
            if (bridge.PushLcdFrame565(fb_, info_epoch_)) {
                frames_sent_.fetch_add(1);
            }
        }
        next_check_us_.store(now + (imode == kInfoLowBatt ? 100000LL : 150000LL));
        return;
    }

    // [Stage 14 v1.8.10] Silky 16.7fps 24-Frame Continuous Radiant Starlight Stage Singing Eye!
    // Monotonic unidirectional 24-frame rotation (0 backwards jumps, 0 freezes!) + vocal-driven tempo,
    // hardware PWM starlight beat-pulse (72..100%), and beat-synced ear bobbing!
    bool want_sing = (app.GetDeviceState() == kDeviceStateSpeaking) &&
                     IsSingStageArmed() &&
                     !cast_on && !bridge.IsRepeaterActive() && !bridge.IsUploadBusy() &&
                     bridge.IsSingEyeAllowed();
    if (want_sing) {
        if (active_.exchange(false)) {
            bridge.SetNightDim(false);
        }
        if (!sing_active_.load()) {
            sing_epoch_ = bridge.BeginLcdFrameEpoch();
            sing_env_ = 0.25f;
            sing_frame_idx_ = 0;
            last_sing_push_us_ = 0;
            last_ear_beat_us_ = 0;
            ear_beat_high_ = true;
            sing_active_.store(true);
            ESP_LOGI(TAG, "Entered silky 16.7fps 24-frame Radiant Starlight Stage Singing Eye");
        }
        // Smooth real-time vocal envelope updated every 20ms tick
        int lvl = GetOutputAudioLevel();
        float target = std::clamp((static_cast<float>(lvl) - 100.0f) / 2400.0f, 0.0f, 1.0f);
        float alpha = (target > sing_env_) ? 0.65f : 0.22f;
        sing_env_ += (target - sing_env_) * alpha;

        // Analog hardware PWM backlight beat sparkle (72%..100%) synced directly to singing volume!
        int bri_pct = 72 + static_cast<int>(sing_env_ * 28.0f + 0.5f);
        bridge.SetSingBrightness(std::clamp(bri_pct, 72, 100));

        // Constant silky unidirectional frame advance: 56ms (~16.7fps on 20ms ticks) when singing, 76ms (~12.5fps) quiet
        int64_t step_us = (sing_env_ >= 0.22f) ? 56000LL : 76000LL;
        if (last_sing_push_us_ == 0 || (now - last_sing_push_us_ >= step_us)) {
            int idx = sing_frame_idx_ % kSingJpegCount;
            if (sing_active_.load() &&
                bridge.PushLcdJpegEpoch(kSingJpegData[idx], kSingJpegLen[idx], sing_epoch_)) {
                frames_sent_.fetch_add(1);
                sing_frame_idx_ = (idx + 1) % kSingJpegCount;
                last_sing_push_us_ = esp_timer_get_time();
            }
            // Subtle beat-synced hardware ear bobbing on chorus peaks (0 SD-NAND!)
            if (sing_env_ >= 0.68f && (now - last_ear_beat_us_ >= 480000LL)) {
                last_ear_beat_us_ = now;
                ear_beat_high_ = !ear_beat_high_;
                bridge.SendTomExt(0x03, ear_beat_high_ ? 3 : 2, 0, 0, 0, 0, true);
            }
        }
        // Check every 20ms IdleTaskLoop tick so 60ms cadence stays razor-steady with zero jitter!
        next_check_us_.store(now + 15000LL);
        return;
    } else if (sing_active_.load()) {
        ExitSingEye();
    }

    // [v1.8.4] Self-healing invariant: if nothing owns live LCD in Idle, release it and blink alive!
    if (!active_.load() && !cast_on && !bridge.IsRepeaterActive() && !bridge.IsUploadBusy() &&
        app.GetDeviceState() == kDeviceStateIdle && bridge.IsLcdLiveMode() &&
        (now - last_live_heal_us_ >= 500000LL)) {
        last_live_heal_us_ = now;
        bridge.SetLcdLiveMode(false);
        if (bridge.IsListenEyeAllowed()) {
            bridge.SendSonixText(bridge.DefaultBlinkCmd());
        }
        ESP_LOGI(TAG, "Released live LCD on Idle -> restored living eyes");
    }

    // [Stage 13] Opportunistic plain-HTTP live weather sync (only while Idle & connected, 0 persistent tasks!)
    bool can_wx_sync = ServerTimeReady() && (app.GetDeviceState() == kDeviceStateIdle) &&
                       !cast_on && !bridge.IsUploadBusy() && !bridge.IsRepeaterActive();
    MaybeStartWeatherSync(now, can_wx_sync);

    if (!active_.load()) {
        bool want_manual = false;
        bool want_auto = false;
        bool is_idle = (app.GetDeviceState() == kDeviceStateIdle);

        // Manual "显示时钟" triggers as soon as AI finishes its confirmation sentence and enters Idle
        if (manual_show_.load() && is_idle && !cast_on && !bridge.IsRepeaterActive() &&
            bridge.GetSpeakerQueued() == 0 && !bridge.IsSonixSpeakerBusy()) {
            want_manual = manual_show_.exchange(false);
        }

        uint16_t dsec = delay_sec_.load();
        if (!want_manual && dsec > 0 && !cast_on && !bridge.IsLcdLiveMode() &&
            is_idle && bridge.IsIdleFaceAllowed()) {
            int64_t idle_us = now - bridge.GetLastActivityUs();
            if (idle_us >= static_cast<int64_t>(dsec) * 1000000LL) {
                want_auto = true;
            }
        }

        if ((want_manual || want_auto) && !cast_on && !bridge.IsRepeaterActive()) {
            ESP_LOGI(TAG, "Entering idle watchface (%s)", want_manual ? "manual" : "auto");
            // [J2] Atomically start a fresh frame epoch before pushing frame #1
            face_epoch_ = bridge.BeginLcdFrameEpoch();
            active_.store(true);
            prev_sec_ = -1;
            prev_page_ = -1;
            prev_bat_ = -2;
            prev_chg_ = false;
            prev_wx_type_ = -1;
            prev_wx_frame_ = -1;
            prev_wx_temp_ = -999;
            prev_wx_valid_ = false;
            prev_night_ = false;
            wx_frame_ = 0;
            next_wx_anim_us_ = now + 250000LL;
            last_push_us_ = 0;
        } else {
            next_check_us_.store(now + 250000LL);
            return;
        }
    }

    // Safety exit check if device left Idle or cast/repeater became active
    if (cast_on || bridge.IsRepeaterActive() || app.GetDeviceState() != kDeviceStateIdle) {
        Exit(false);
        next_check_us_.store(now + 100000LL);
        return;
    }

    // System time is already stored as local time via ota.cc -> ALWAYS use gmtime_r()!
    bool has_time = ServerTimeReady();
    time_t t_now = time(nullptr);
    struct tm tm_loc{};
    gmtime_r(&t_now, &tm_loc);
    int cur_sec = has_time ? tm_loc.tm_sec : static_cast<int>((now / 1000000LL) % 60LL);
    int hour = tm_loc.tm_hour;
    int min  = tm_loc.tm_min;
    int mon  = tm_loc.tm_mon + 1;
    int mday = tm_loc.tm_mday;
    int wday = tm_loc.tm_wday;
    bool colon_on = (cur_sec & 1) == 0;
    int info_page = static_cast<int>((now / 4000000LL) % 2LL);  // rotate every 4s

    bool night_now = has_time && night_en_.load() && (hour >= 23 || hour < 7);
    bridge.SetNightDim(night_now);

    // [Stage 13] Advance pre-rendered right-eye weather animation (4fps daytime, 2fps night)
    int64_t wx_step_us = night_now ? 500000LL : 250000LL;
    if (now >= next_wx_anim_us_) {
        wx_frame_ = (wx_frame_ + 1) % kWxFrames;
        next_wx_anim_us_ = now + wx_step_us;
    }

    uint8_t cur_wx_type = 0xFF;  // pending / offline without cache
    int cur_wx_temp = 0;
    bool cur_wx_valid = false;
    {
        std::lock_guard<std::mutex> lk(wx_mutex_);
        cur_wx_valid = wx_valid_;
        cur_wx_temp = wx_temp_c_;
        if (wx_override_ >= 0) {
            cur_wx_type = static_cast<uint8_t>(wx_override_);
        } else if (wx_valid_) {
            cur_wx_type = wx_type_;
        }
    }

    int bat_pct = bridge.GetCalibratedBatteryPct();
    bool chg = bridge.GetCharging() > 0;

    // [J3] Split dirty rendering: left eye updates at 1Hz, right eye blits Flash weather LUT at 4fps!
    bool left_dirty  = (prev_sec_ < 0) || (cur_sec != prev_sec_) || (info_page != prev_page_) ||
                       (night_now != prev_night_) || (bat_pct != prev_bat_) || (chg != prev_chg_);
    bool right_dirty = wx_dirty_.exchange(false) || (prev_wx_frame_ != wx_frame_) ||
                       (prev_wx_type_ != static_cast<int>(cur_wx_type)) ||
                       (prev_wx_temp_ != cur_wx_temp) || (prev_wx_valid_ != cur_wx_valid) ||
                       (night_now != prev_night_);

    // Cap frame rate <= 5fps (>= 200ms between pushes) so WakeNet & SPI stay ultra-light!
    if ((left_dirty || right_dirty) && (now - last_push_us_ >= 200000LL)) {
        if (left_dirty) {
            RenderLeftEye(has_time, hour, min, mon, mday, wday,
                          colon_on, info_page, bat_pct, chg, night_now);
        }
        if (right_dirty) {
            RenderRightEye(cur_wx_type, wx_frame_, cur_wx_valid, cur_wx_temp, night_now);
        }

        if (active_.load() && bridge.PushLcdFrame565(fb_, face_epoch_)) {
            frames_sent_.fetch_add(1);
            last_push_us_ = esp_timer_get_time();
            prev_sec_ = cur_sec;
            prev_page_ = info_page;
            prev_bat_ = bat_pct;
            prev_chg_ = chg;
            prev_wx_type_ = static_cast<int>(cur_wx_type);
            prev_wx_frame_ = wx_frame_;
            prev_wx_temp_ = cur_wx_temp;
            prev_wx_valid_ = cur_wx_valid;
            prev_night_ = night_now;
        }
    }

    next_check_us_.store(now + 80000LL);
}

// ---- Radiant Starlight Stage：原 TomSync::OnUserText / OnAssistantText / ArmSingStage 的最小子集 ----
void TomIdleFace::ArmSingStage(bool en) {
    if (en) {
        sing_turn_blocked_.store(false);  // 显式武装（MCP sing_fx / 助手 cue）优先解除本轮 block
        sing_expire_us_.store(esp_timer_get_time() + 25000000LL);
        sing_stage_armed_.store(true);
    } else {
        sing_stage_armed_.store(false);
        sing_expire_us_.store(0);
        out_level_avg_.store(0);
    }
}

void TomIdleFace::RefreshSingGraceWindow(int64_t grace_us) {
    if (!sing_stage_armed_.load()) return;
    sing_expire_us_.store(esp_timer_get_time() + grace_us);
}

bool TomIdleFace::IsSingStageArmed() const {
    if (!sing_stage_armed_.load()) return false;
    // Speaking 期间不超时（原 TomSync 同逻辑：speak_state_ 为真时不看 deadline）
    if (Application::GetInstance().GetDeviceState() != kDeviceStateSpeaking) {
        int64_t exp = sing_expire_us_.load();
        if (exp > 0 && esp_timer_get_time() > exp) {
            return false;
        }
    }
    return true;
}

void TomIdleFace::FeedOutputPcmLevel(const int16_t* pcm, size_t n) {
    if (!sing_stage_armed_.load() || !pcm || n == 0) return;
    int64_t sum = 0;
    size_t cnt = 0;
    for (size_t i = 0; i < n; i += 8) {
        int32_t v = pcm[i];
        sum += (v < 0) ? -v : v;
        ++cnt;
    }
    if (cnt > 0) {
        out_level_avg_.store(static_cast<int>(sum / static_cast<int64_t>(cnt)));
    }
}

void TomIdleFace::FeedUserText(const std::string& text) {
    if (text.empty()) return;
    sing_turn_blocked_.store(false);  // 新一轮用户输入先解除上一轮的“别唱”block（TomSync [U3]）
    static const char* kBlockWords[] = {
        "别唱", "不要唱", "停唱", "停止", "闭嘴", "别放", "不要放",
        "暂停", "不要播", "别播", "停播", "诗", "故事", "新闻", "天气", "有声书", "相声",
        "MV", "mv", "DJ", "dj", "迪斯科", "六哥", "木鱼", "关掉唱歌"
    };
    for (const char* w : kBlockWords) {
        if (text.find(w) != std::string::npos) {
            sing_turn_blocked_.store(true);
            ArmSingStage(false);
            return;
        }
    }
    static const char* kSingWords[] = {
        "唱歌", "唱首", "唱一", "唱个", "唱段", "唱给", "唱《", "唱两句", "唱几句", "再唱", "清唱",
        "放首", "放一首", "放个歌", "放音乐", "来首歌", "来一首歌", "来点音乐",
        "播首", "播一首", "播放歌", "播放音乐", "点歌", "点一首",
        "听歌", "听首", "听一首", "听音乐", "哼首", "哼一", "哼段", "星光舞台"
    };
    for (const char* w : kSingWords) {
        if (text.find(w) != std::string::npos) {
            ArmSingStage(true);
            ESP_LOGI(TAG, "Armed Radiant Starlight Stage from user speech: %s", text.c_str());
            return;
        }
    }
    ArmSingStage(false);
}

void TomIdleFace::FeedAssistantText(const std::string& text) {
    if (text.empty() || sing_turn_blocked_.load()) return;  // 本轮被“别唱/停止…”block 后不再被音乐 cue 武装
    static const char* kMusicCues[] = {
        "♪", "♫", "🎵", "🎶", "正在播放", "为你播放", "开始播放", "请欣赏", "为你唱", "给你唱"
    };
    for (const char* w : kMusicCues) {
        if (text.find(w) != std::string::npos) {
            if (!sing_stage_armed_.load()) {
                ArmSingStage(true);
                ESP_LOGI(TAG, "Armed Radiant Starlight Stage from assistant musical cue");
            }
            return;
        }
    }
}
