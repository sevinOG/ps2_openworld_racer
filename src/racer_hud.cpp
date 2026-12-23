#include "racer_hud.hpp"

#include <math.h>

#include "gfx/racer_linemodel.hpp"
#include "racer_terrain.hpp"
#include "racer_world.hpp"

namespace Racer {
namespace Hud {

using Tyra::Color;

// Terrain generator peaks, plus room for later named sites. Edit x/z here
// when the map lead moves content.
const Blip kPlaces[] = {
    {95.0F, 70.0F, BlipHill},
    {-120.0F, 30.0F, BlipHill},
    {20.0F, -110.0F, BlipHill},
};
const int kPlaceCount = static_cast<int>(sizeof(kPlaces) / sizeof(kPlaces[0]));

namespace {

constexpr float kRadarMetres = 420.0F;
constexpr int kRing = 16;

void line(float x0, float y0, float x1, float y1, const Color& c) {
  Lines::pushScreen(x0, y0, x1, y1, c);
}

void cross(float x, float y, float r, const Color& c) {
  line(x - r, y, x + r, y, c);
  line(x, y - r, x, y + r, c);
}

void box(float x, float y, float r, const Color& c) {
  line(x - r, y - r, x + r, y - r, c);
  line(x + r, y - r, x + r, y + r, c);
  line(x + r, y + r, x - r, y + r, c);
  line(x - r, y + r, x - r, y - r, c);
}

void diamond(float x, float y, float r, const Color& c) {
  line(x, y - r, x + r, y, c);
  line(x + r, y, x, y + r, c);
  line(x, y + r, x - r, y, c);
  line(x - r, y, x, y - r, c);
}

void tri(float x, float y, float r, const Color& c) {
  line(x, y - r, x + r, y + r, c);
  line(x + r, y + r, x - r, y + r, c);
  line(x - r, y + r, x, y - r, c);
}

void ring(float x, float y, float r, const Color& c) {
  float px = x + r;
  float py = y;
  for (int i = 1; i <= 6; i++) {
    float a = (static_cast<float>(i) / 6.0F) * 6.2831853F;
    float nx = x + r * cosf(a);
    float ny = y + r * sinf(a);
    line(px, py, nx, ny, c);
    px = nx;
    py = ny;
  }
}

void mark(float x, float y, unsigned char kind) {
  if (kind == BlipCabin) {
    box(x, y, 2.4F, Color(214.0F, 156.0F, 86.0F));
    return;
  }
  if (kind == BlipBridge) {
    line(x - 3.2F, y, x + 3.2F, y, Color(196.0F, 132.0F, 64.0F));
    line(x - 3.2F, y - 1.6F, x - 3.2F, y + 1.6F, Color(196.0F, 132.0F, 64.0F));
    line(x + 3.2F, y - 1.6F, x + 3.2F, y + 1.6F, Color(196.0F, 132.0F, 64.0F));
    return;
  }
  if (kind == BlipLake) {
    ring(x, y, 3.0F, Color(120.0F, 196.0F, 230.0F));
    return;
  }
  if (kind == BlipRamp) {
    tri(x, y, 2.6F, Color(240.0F, 196.0F, 64.0F));
    return;
  }
  if (kind == BlipPole) {
    line(x - 0.8F, y, x + 0.8F, y, Color(230.0F, 230.0F, 220.0F));
    line(x, y - 0.8F, x, y + 0.8F, Color(230.0F, 230.0F, 220.0F));
    return;
  }
  if (kind == BlipBench) {
    cross(x, y, 2.0F, Color(255.0F, 210.0F, 90.0F));
    return;
  }
  if (kind == BlipMachine) {
    cross(x, y, 2.0F, Color(120.0F, 210.0F, 255.0F));
    return;
  }
  if (kind == BlipHill) {
    diamond(x, y, 2.4F, Color(230.0F, 230.0F, 240.0F));
    return;
  }
  cross(x, y, 2.0F, Color(180.0F, 255.0F, 170.0F));
}

}  // namespace

void drawMinimap(float px, float pz, float heading, const Blip* blips, int n,
                 float screenW, float screenH) {
  const float size = 78.0F;
  const float pad = 10.0F;
  const float x0 = screenW - pad - size;
  const float y0 = screenH - pad - size;
  const float cx = x0 + size * 0.5F;
  const float cy = y0 + size * 0.5F;
  const float rad = size * 0.42F;
  const float radar = kRadarMetres * Terrain::kUnitsPerMetre;
  const float scale = rad / radar;

  Lines::pushScreenRect(x0, y0, x0 + size, y0 + size, Color(18.0F, 22.0F, 32.0F));
  const Color edge(210.0F, 206.0F, 190.0F);
  line(x0, y0, x0 + size, y0, edge);
  line(x0, y0 + size, x0 + size, y0 + size, edge);
  line(x0, y0, x0, y0 + size, edge);
  line(x0 + size, y0, x0 + size, y0 + size, edge);

  const Color ring(90.0F, 110.0F, 130.0F);
  float prevX = cx + rad;
  float prevY = cy;
  for (int i = 1; i <= kRing; i++) {
    float a = (static_cast<float>(i) / static_cast<float>(kRing)) * 6.2831853F;
    float x = cx + rad * cosf(a);
    float y = cy + rad * sinf(a);
    line(prevX, prevY, x, y, ring);
    prevX = x;
    prevY = y;
  }

  const float sy = sinf(heading);
  const float cyaw = cosf(heading);

  // North tick on the rim. +z is north; heading-up puts forward at the top.
  {
    // North is world +z. Heading-up: right = -sin(yaw), forward = cos(yaw).
    float rx = -sy;
    float fwd = cyaw;
    float tx = cx + rx * (rad + 1.0F);
    float ty = cy - fwd * (rad + 1.0F);
    line(cx + rx * (rad - 5.0F), cy - fwd * (rad - 5.0F), tx, ty,
         Color(255.0F, 80.0F, 70.0F));
    // Tiny N as two strokes.
    line(tx - 2.0F, ty + 3.0F, tx - 2.0F, ty - 3.0F, Color(255.0F, 80.0F, 70.0F));
    line(tx - 2.0F, ty - 3.0F, tx + 2.0F, ty + 3.0F, Color(255.0F, 80.0F, 70.0F));
    line(tx + 2.0F, ty - 3.0F, tx + 2.0F, ty + 3.0F, Color(255.0F, 80.0F, 70.0F));
  }

  const float world = World::kHalfUnits;
  for (int i = 0; i < n; i++) {
    float dx = blips[i].x - px;
    float dz = blips[i].z - pz;
    float dist2 = dx * dx + dz * dz;
    if (dist2 > radar * radar) continue;
    float right = dx * cyaw - dz * sy;
    float fwd = dx * sy + dz * cyaw;
    float sx = cx + right * scale;
    float syy = cy - fwd * scale;
    if (sx < x0 + 3.0F || sx > x0 + size - 3.0F || syy < y0 + 3.0F ||
        syy > y0 + size - 3.0F)
      continue;
    mark(sx, syy, blips[i].kind);
  }

  // Player arrow, pointing up (heading-up).
  const Color self(255.0F, 236.0F, 160.0F);
  line(cx, cy - 6.0F, cx - 3.5F, cy + 4.0F, self);
  line(cx, cy - 6.0F, cx + 3.5F, cy + 4.0F, self);
  line(cx - 3.5F, cy + 4.0F, cx + 3.5F, cy + 4.0F, self);

  // World-edge hint: if the rim of the square world is inside the radar,
  // mark the nearest edge so a 4 km map still reads at the border.
  float edgeX = 0.0F, edgeZ = 0.0F;
  float best = radar;
  const float cand[4][2] = {{-world, pz}, {world, pz}, {px, -world}, {px, world}};
  for (int i = 0; i < 4; i++) {
    float dx = cand[i][0] - px;
    float dz = cand[i][1] - pz;
    float d = sqrtf(dx * dx + dz * dz);
    if (d < best) {
      best = d;
      edgeX = cand[i][0];
      edgeZ = cand[i][1];
    }
  }
  if (best < radar) {
    float dx = edgeX - px;
    float dz = edgeZ - pz;
    float right = dx * cyaw - dz * sy;
    float fwd = dx * sy + dz * cyaw;
    cross(cx + right * scale, cy - fwd * scale, 3.0F, Color(255.0F, 140.0F, 90.0F));
  }
}

}  // namespace Hud
}  // namespace Racer
