#include "racer_prof.hpp"

#if RACER_PROF

#include <stdio.h>
#include <string.h>

#include "gfx/racer_linemodel.hpp"

namespace Racer {
namespace Prof {
namespace {

constexpr int kMaxScopes = 16;
constexpr int kWindow = 60;
constexpr float kCyclesPerMs = 294912.0F;

struct Slot {
  char name[16];
  unsigned cur;
  unsigned ring[kWindow];
};

Slot gSlot[kMaxScopes];
int gN = 0;
int gHead = 0;
int gFilled = 0;
bool gOverlay = false;
bool gBlock = false;
unsigned gFrame0 = 0;
unsigned gFrameRing[kWindow];
unsigned gFrameCur = 0;

unsigned cycles() {
  unsigned c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
}

int find(const char* name) {
  for (int i = 0; i < gN; i++) {
    if (strcmp(gSlot[i].name, name) == 0) return i;
  }
  if (gN >= kMaxScopes) return -1;
  Slot& s = gSlot[gN];
  int n = 0;
  while (name[n] && n < 15) {
    s.name[n] = name[n];
    n++;
  }
  s.name[n] = '\0';
  s.cur = 0;
  for (int i = 0; i < kWindow; i++) s.ring[i] = 0;
  return gN++;
}

float avgMs(const unsigned* ring) {
  int n = gFilled > 0 ? gFilled : 1;
  unsigned long long sum = 0;
  for (int i = 0; i < n; i++) sum += ring[i];
  return static_cast<float>(sum) / (kCyclesPerMs * static_cast<float>(n));
}

void glyph(char ch, unsigned char out[7]) {
  for (int i = 0; i < 7; i++) out[i] = 0;
  const unsigned char* g = nullptr;
  switch (ch) {
    case '0': { static const unsigned char r[7] = {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E}; g = r; break; }
    case '1': { static const unsigned char r[7] = {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E}; g = r; break; }
    case '2': { static const unsigned char r[7] = {0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F}; g = r; break; }
    case '3': { static const unsigned char r[7] = {0x0E, 0x11, 0x01, 0x06, 0x01, 0x11, 0x0E}; g = r; break; }
    case '4': { static const unsigned char r[7] = {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02}; g = r; break; }
    case '5': { static const unsigned char r[7] = {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E}; g = r; break; }
    case '6': { static const unsigned char r[7] = {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E}; g = r; break; }
    case '7': { static const unsigned char r[7] = {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08}; g = r; break; }
    case '8': { static const unsigned char r[7] = {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E}; g = r; break; }
    case '9': { static const unsigned char r[7] = {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C}; g = r; break; }
    case 'A': { static const unsigned char r[7] = {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}; g = r; break; }
    case 'B': { static const unsigned char r[7] = {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E}; g = r; break; }
    case 'C': { static const unsigned char r[7] = {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E}; g = r; break; }
    case 'D': { static const unsigned char r[7] = {0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E}; g = r; break; }
    case 'E': { static const unsigned char r[7] = {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F}; g = r; break; }
    case 'F': { static const unsigned char r[7] = {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10}; g = r; break; }
    case 'G': { static const unsigned char r[7] = {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E}; g = r; break; }
    case 'H': { static const unsigned char r[7] = {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}; g = r; break; }
    case 'I': { static const unsigned char r[7] = {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E}; g = r; break; }
    case 'K': { static const unsigned char r[7] = {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11}; g = r; break; }
    case 'L': { static const unsigned char r[7] = {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F}; g = r; break; }
    case 'M': { static const unsigned char r[7] = {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11}; g = r; break; }
    case 'N': { static const unsigned char r[7] = {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11}; g = r; break; }
    case 'O': { static const unsigned char r[7] = {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}; g = r; break; }
    case 'P': { static const unsigned char r[7] = {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10}; g = r; break; }
    case 'R': { static const unsigned char r[7] = {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11}; g = r; break; }
    case 'S': { static const unsigned char r[7] = {0x0E, 0x11, 0x10, 0x0E, 0x01, 0x11, 0x0E}; g = r; break; }
    case 'T': { static const unsigned char r[7] = {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}; g = r; break; }
    case 'U': { static const unsigned char r[7] = {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}; g = r; break; }
    case 'V': { static const unsigned char r[7] = {0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04}; g = r; break; }
    case 'Y': { static const unsigned char r[7] = {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04}; g = r; break; }
    case '.': { static const unsigned char r[7] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C}; g = r; break; }
    case '-': { static const unsigned char r[7] = {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00}; g = r; break; }
    default: break;
  }
  if (!g) return;
  for (int i = 0; i < 7; i++) out[i] = g[i];
}

void ink(const char* s, float x, float y, const Tyra::Color& c) {
  for (int i = 0; s[i]; i++) {
    if (s[i] == ' ') continue;
    unsigned char rows[7];
    glyph(s[i], rows);
    float gx = x + 6.0F * static_cast<float>(i);
    for (int row = 0; row < 7; row++) {
      unsigned char bits = rows[row];
      int col = 0;
      while (col < 5) {
        if ((bits & static_cast<unsigned char>(0x10 >> col)) == 0) {
          col++;
          continue;
        }
        int run = col;
        while (run < 5 && (bits & static_cast<unsigned char>(0x10 >> run)) != 0) run++;
        float yy = y + static_cast<float>(row);
        Lines::pushScreen(gx + static_cast<float>(col), yy, gx + static_cast<float>(run), yy, c);
        col = run;
      }
    }
  }
}

void fmtMs(char* dst, float ms) {
  if (ms < 0.0F) ms = 0.0F;
  if (ms > 99.99F) ms = 99.99F;
  int h = static_cast<int>(ms * 100.0F + 0.5F);
  dst[0] = static_cast<char>('0' + (h / 1000) % 10);
  dst[1] = static_cast<char>('0' + (h / 100) % 10);
  dst[2] = '.';
  dst[3] = static_cast<char>('0' + (h / 10) % 10);
  dst[4] = static_cast<char>('0' + h % 10);
  dst[5] = '\0';
  if (dst[0] == '0') dst[0] = ' ';
}

}  // namespace

void beginFrame() {
  gFrame0 = cycles();
  gFrameCur = 0;
  for (int i = 0; i < gN; i++) gSlot[i].cur = 0;
}

void add(const char* name, unsigned cyc) {
  int i = find(name);
  if (i >= 0) gSlot[i].cur += cyc;
}

void endFrame() {
  gFrameCur = cycles() - gFrame0;
  gFrameRing[gHead] = gFrameCur;
  for (int i = 0; i < gN; i++) gSlot[i].ring[gHead] = gSlot[i].cur;
  gHead = (gHead + 1) % kWindow;
  if (gFilled < kWindow) gFilled++;

#ifdef RACER_PROF_LOG
  if (gFilled == kWindow && gHead == 0) {
    printf("RACERPROF frames=%d avg_ms=%.2f frame=%.2f", kWindow, avgMs(gFrameRing), avgMs(gFrameRing));
    for (int i = 0; i < gN; i++) printf(" %s=%.2f", gSlot[i].name, avgMs(gSlot[i].ring));
    printf("\n");
    fflush(stdout);
  }
#endif
}

void pollPad(Tyra::Engine* engine) {
  gBlock = false;
  if (!engine) return;
  const auto& held = engine->pad.getPressed();
  const auto& click = engine->pad.getClicked();
  gBlock = held.L3 && held.R3;
  if (gBlock && (click.L3 || click.R3)) gOverlay = !gOverlay;
}

bool blockSticks() { return gBlock; }
bool overlayVisible() { return gOverlay; }

void drawOverlay() {
  if (!gOverlay) return;
  const Tyra::Color inkc(255.0F, 236.0F, 180.0F);
  const Tyra::Color bar(120.0F, 200.0F, 255.0F);
  Lines::pushScreenRect(8.0F, 8.0F, 168.0F, 18.0F + 10.0F * static_cast<float>(gN + 1), Tyra::Color(8.0F, 12.0F, 22.0F));
  char line[24];
  char num[8];
  fmtMs(num, avgMs(gFrameRing));
  line[0] = 'F';
  line[1] = 'R';
  line[2] = 'A';
  line[3] = 'M';
  line[4] = 'E';
  line[5] = ' ';
  line[6] = num[0];
  line[7] = num[1];
  line[8] = num[2];
  line[9] = num[3];
  line[10] = num[4];
  line[11] = '\0';
  ink(line, 12.0F, 12.0F, inkc);
  for (int i = 0; i < gN; i++) {
    float y = 22.0F + 10.0F * static_cast<float>(i);
    char name[16];
    int n = 0;
    while (gSlot[i].name[n] && n < 8) {
      char ch = gSlot[i].name[n];
      if (ch >= 'a' && ch <= 'z') ch = static_cast<char>(ch - 32);
      name[n++] = ch;
    }
    while (n < 8) name[n++] = ' ';
    fmtMs(num, avgMs(gSlot[i].ring));
    name[8] = num[0];
    name[9] = num[1];
    name[10] = num[2];
    name[11] = num[3];
    name[12] = num[4];
    name[13] = '\0';
    ink(name, 12.0F, y, inkc);
    float ms = avgMs(gSlot[i].ring);
    float w = ms * (80.0F / 16.67F);
    if (w > 80.0F) w = 80.0F;
    if (w < 1.0F) w = 1.0F;
    Lines::pushScreenRect(86.0F, y + 1.0F, 86.0F + w, y + 6.0F, bar);
  }
}

}  // namespace Prof
}  // namespace Racer

#endif
