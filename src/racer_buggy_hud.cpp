#include "racer_buggy_hud.hpp"

#include "gfx/racer_linemodel.hpp"
#include "racer_terrain.hpp"

#include <math.h>
#include <tyra>

namespace Racer {
namespace BuggyHud {

namespace {

Reading gRead{0.0F, 0.0F, 0};
bool gVisible = false;

// 5x7, bit 4 is the left pixel. Only the glyphs this HUD needs.
void glyphRows(char ch, unsigned char out[7]) {
  const unsigned char* g = nullptr;
  switch (ch) {
    case '0': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E};
      g = r;
      break;
    }
    case '1': {
      static const unsigned char r[7] = {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E};
      g = r;
      break;
    }
    case '2': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F};
      g = r;
      break;
    }
    case '3': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x01, 0x06, 0x01, 0x11, 0x0E};
      g = r;
      break;
    }
    case '4': {
      static const unsigned char r[7] = {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02};
      g = r;
      break;
    }
    case '5': {
      static const unsigned char r[7] = {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E};
      g = r;
      break;
    }
    case '6': {
      static const unsigned char r[7] = {0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E};
      g = r;
      break;
    }
    case '7': {
      static const unsigned char r[7] = {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08};
      g = r;
      break;
    }
    case '8': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E};
      g = r;
      break;
    }
    case '9': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E};
      g = r;
      break;
    }
    case 'H': {
      static const unsigned char r[7] = {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11};
      g = r;
      break;
    }
    case 'K': {
      static const unsigned char r[7] = {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11};
      g = r;
      break;
    }
    case 'M': {
      static const unsigned char r[7] = {0x11, 0x1B, 0x15, 0x11, 0x11, 0x11, 0x11};
      g = r;
      break;
    }
    case 'N': {
      static const unsigned char r[7] = {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11};
      g = r;
      break;
    }
    case 'R': {
      static const unsigned char r[7] = {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11};
      g = r;
      break;
    }
    case '/': {
      static const unsigned char r[7] = {0x01, 0x02, 0x04, 0x04, 0x08, 0x10, 0x10};
      g = r;
      break;
    }
    case '-': {
      static const unsigned char r[7] = {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00};
      g = r;
      break;
    }
    default:
      break;
  }
  for (int i = 0; i < 7; i++) out[i] = g ? g[i] : 0;
}

void drawGlyph(char ch, float x, float y, float s, const Tyra::Color& c) {
  unsigned char rows[7];
  glyphRows(ch, rows);
  for (int row = 0; row < 7; row++) {
    unsigned char bits = rows[row];
    int col = 0;
    while (col < 5) {
      if ((bits & static_cast<unsigned char>(0x10 >> col)) == 0) {
        col++;
        continue;
      }
      int run = col;
      while (run < 5 && (bits & static_cast<unsigned char>(0x10 >> run)) != 0)
        run++;
      float yy = y + static_cast<float>(row) * s;
      Lines::pushScreenRect(x + static_cast<float>(col) * s, yy,
                            x + static_cast<float>(run) * s, yy + s, c);
      col = run;
    }
  }
}

void drawText(const char* s, float x, float y, float scale, float adv,
              const Tyra::Color& c) {
  for (int i = 0; s[i] != '\0'; i++) {
    if (s[i] != ' ') drawGlyph(s[i], x + adv * static_cast<float>(i), y, scale, c);
  }
}

void formatSpeed(char* out, int kmh) {
  if (kmh < 0) kmh = -kmh;
  if (kmh > 999) kmh = 999;
  out[0] = static_cast<char>('0' + (kmh / 100));
  out[1] = static_cast<char>('0' + ((kmh / 10) % 10));
  out[2] = static_cast<char>('0' + (kmh % 10));
  out[3] = '\0';
  if (out[0] == '0') {
    out[0] = ' ';
    if (out[1] == '0') out[1] = ' ';
  }
}

}  // namespace

void set(const Reading& r) {
  gRead = r;
  if (!(gRead.speedKmh == gRead.speedKmh) || gRead.speedKmh > 1.0e6F ||
      gRead.speedKmh < -1.0e6F) {
    gRead.speedKmh = 0.0F;
  }
  if (!(gRead.rpm == gRead.rpm) || gRead.rpm < 0.0F) gRead.rpm = 0.0F;
  if (gRead.rpm > 1.0F) gRead.rpm = 1.0F;
}

const Reading& get() { return gRead; }

void fillFromSpeed(float speedUnitsPerSec) {
  if (!(speedUnitsPerSec == speedUnitsPerSec) || speedUnitsPerSec > 1.0e6F ||
      speedUnitsPerSec < -1.0e6F) {
    speedUnitsPerSec = 0.0F;
  }
  const float kKmhPerUnit = 3.6F / Terrain::kUnitsPerMetre;
  gRead.speedKmh = speedUnitsPerSec * kKmhPerUnit;
  float absKmh = gRead.speedKmh < 0.0F ? -gRead.speedKmh : gRead.speedKmh;

  if (gRead.speedKmh < -1.0F) {
    gRead.gear = -1;
  } else if (absKmh < 1.2F) {
    gRead.gear = 0;
  } else if (absKmh < 18.0F) {
    gRead.gear = 1;
  } else if (absKmh < 34.0F) {
    gRead.gear = 2;
  } else if (absKmh < 52.0F) {
    gRead.gear = 3;
  } else {
    gRead.gear = 4;
  }

  float rpm = 0.14F;
  if (gRead.gear == 0) {
    rpm = 0.14F + 0.10F * (absKmh / 1.2F);
  } else if (gRead.gear < 0) {
    rpm = 0.22F + 0.55F * (absKmh / 24.0F);
  } else {
    float lo = 0.0F, hi = 18.0F;
    if (gRead.gear == 2) {
      lo = 18.0F;
      hi = 34.0F;
    } else if (gRead.gear == 3) {
      lo = 34.0F;
      hi = 52.0F;
    } else if (gRead.gear == 4) {
      lo = 52.0F;
      hi = 74.0F;
    }
    float t = (absKmh - lo) / (hi - lo);
    if (t < 0.0F) t = 0.0F;
    if (t > 1.0F) t = 1.0F;
    rpm = 0.28F + 0.70F * t;
  }
  if (rpm > 1.0F) rpm = 1.0F;
  gRead.rpm = rpm;
}

void setVisible(bool on) { gVisible = on; }

void draw() {
  if (!gVisible) return;

  // Bottom-left cluster. Top-left stays with the controls bubble; the
  // opposite corner (top-right / bottom-right) is left free for a minimap.
  const float x = 12.0F;
  const float y = 372.0F;
  const float w = 118.0F;
  const float h = 64.0F;
  const Tyra::Color fill(28.0F, 16.0F, 42.0F);
  const Tyra::Color edge(255.0F, 236.0F, 214.0F);
  const Tyra::Color ink(255.0F, 236.0F, 214.0F);
  const Tyra::Color accent(255.0F, 200.0F, 60.0F);
  const Tyra::Color barBg(54.0F, 36.0F, 70.0F);
  const Tyra::Color barLo(80.0F, 200.0F, 120.0F);
  const Tyra::Color barHi(230.0F, 70.0F, 50.0F);

  Lines::pushScreenRect(x, y, x + w, y + h, fill);
  Lines::pushScreen(x, y, x + w, y, edge);
  Lines::pushScreen(x, y + h, x + w, y + h, edge);
  Lines::pushScreen(x, y, x, y + h, edge);
  Lines::pushScreen(x + w, y, x + w, y + h, edge);

  char spd[4];
  int kmh = static_cast<int>(gRead.speedKmh + (gRead.speedKmh >= 0.0F ? 0.5F : -0.5F));
  formatSpeed(spd, kmh);
  drawText(spd, x + 8.0F, y + 8.0F, 2.0F, 12.0F, ink);
  drawText("KM/H", x + 48.0F, y + 14.0F, 1.0F, 6.0F, accent);

  char gearCh = 'N';
  if (gRead.gear < 0) gearCh = 'R';
  else if (gRead.gear > 0) gearCh = static_cast<char>('0' + gRead.gear);
  Lines::pushScreenRect(x + 90.0F, y + 8.0F, x + 110.0F, y + 28.0F, barBg);
  drawGlyph(gearCh, x + 96.0F, y + 12.0F, 2.0F, accent);

  float rpm = gRead.rpm;
  if (rpm < 0.0F) rpm = 0.0F;
  if (rpm > 1.0F) rpm = 1.0F;
  const float bx = x + 8.0F;
  const float by = y + 46.0F;
  const float bw = 102.0F;
  const float bh = 8.0F;
  Lines::pushScreenRect(bx, by, bx + bw, by + bh, barBg);
  float fw = bw * rpm;
  if (fw > 1.0F) {
    Lines::pushScreenRect(bx, by, bx + fw, by + bh, rpm > 0.86F ? barHi : barLo);
  }
}

}  // namespace BuggyHud
}  // namespace Racer
