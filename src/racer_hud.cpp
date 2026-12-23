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
    {95.0F, 70.0F, BlipHill},       // Spawn Peak
    {-120.0F, 30.0F, BlipHill},     // West Spawn Hill
    {20.0F, -110.0F, BlipHill},     // South Spawn Hill
    {420.0F, 540.0F, BlipHill},     // Northwind Summit
    {-90.0F, 690.0F, BlipHill},     // Glacier Spire
    {360.0F, 440.0F, BlipPlace},    // Summit Overlook
    {180.0F, -370.0F, BlipPlace},   // Timber Valley
};
const int kPlaceCount = static_cast<int>(sizeof(kPlaces) / sizeof(kPlaces[0]));

namespace {

constexpr float kRadarMetres = 420.0F;
constexpr int kRing = 16;
// Static radar ring, rebuilt only when the panel centre or radius changes.
float gRingX[kRing + 1];
float gRingY[kRing + 1];
float gRingCx = 0.0F, gRingCy = 0.0F, gRingRad = 0.0F;
bool gRingReady = false;

void ensureRing(float cx, float cy, float rad) {
  if (gRingReady && gRingCx == cx && gRingCy == cy && gRingRad == rad) return;
  for (int i = 0; i <= kRing; i++) {
    float a = (static_cast<float>(i) / static_cast<float>(kRing)) * 6.2831853F;
    gRingX[i] = cx + rad * cosf(a);
    gRingY[i] = cy + rad * sinf(a);
  }
  gRingCx = cx;
  gRingCy = cy;
  gRingRad = rad;
  gRingReady = true;
}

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
  if (kind == BlipGate) {
    line(x - 2.2F, y + 1.6F, x, y - 2.0F, Color(255.0F, 220.0F, 80.0F));
    line(x, y - 2.0F, x + 2.2F, y + 1.6F, Color(255.0F, 220.0F, 80.0F));
    line(x - 2.2F, y + 1.6F, x + 2.2F, y + 1.6F, Color(255.0F, 220.0F, 80.0F));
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
  ensureRing(cx, cy, rad);
  for (int i = 1; i <= kRing; i++) {
    line(gRingX[i - 1], gRingY[i - 1], gRingX[i], gRingY[i], ring);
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
  float best2 = radar * radar;
  const float cand[4][2] = {{-world, pz}, {world, pz}, {px, -world}, {px, world}};
  for (int i = 0; i < 4; i++) {
    float dx = cand[i][0] - px;
    float dz = cand[i][1] - pz;
    float d2 = dx * dx + dz * dz;
    if (d2 < best2) {
      best2 = d2;
      edgeX = cand[i][0];
      edgeZ = cand[i][1];
    }
  }
  if (best2 < radar * radar) {
    float dx = edgeX - px;
    float dz = edgeZ - pz;
    float right = dx * cyaw - dz * sy;
    float fwd = dx * sy + dz * cyaw;
    cross(cx + right * scale, cy - fwd * scale, 3.0F, Color(255.0F, 140.0F, 90.0F));
  }
}

namespace {

void fullMapLayout(float screenW, float screenH, float* x0, float* y0,
                   float* side) {
  float s = screenH - 36.0F;
  if (s > screenW - 168.0F) s = screenW - 168.0F;
  if (s < 80.0F) s = 80.0F;
  *side = s;
  *x0 = 14.0F;
  *y0 = (screenH - s) * 0.5F;
}

}  // namespace

void fullMapToScreen(float wx, float wz, float screenW, float screenH, float* sx,
                     float* sy) {
  float x0, y0, side;
  fullMapLayout(screenW, screenH, &x0, &y0, &side);
  const float half = World::kHalfUnits;
  float u = 0.5F;
  float v = 0.5F;
  if (half > 1.0F) {
    u = 0.5F + 0.5F * (wx / half);
    v = 0.5F - 0.5F * (wz / half);
  }
  if (u < 0.0F) u = 0.0F;
  if (u > 1.0F) u = 1.0F;
  if (v < 0.0F) v = 0.0F;
  if (v > 1.0F) v = 1.0F;
  *sx = x0 + u * side;
  *sy = y0 + v * side;
}

void drawFullMap(float px, float pz, float heading, const Blip* blips, int n,
                 const float* trailX, const float* trailZ, int trailN, int pick,
                 float screenW, float screenH) {
  float x0, y0, side;
  fullMapLayout(screenW, screenH, &x0, &y0, &side);
  const float x1 = x0 + side;
  const float y1 = y0 + side;

  Lines::pushScreenRect(0.0F, 0.0F, screenW, screenH, Color(8.0F, 10.0F, 16.0F));
  Lines::pushScreenRect(x0, y0, x1, y1, Color(22.0F, 28.0F, 38.0F));
  const Color edge(214.0F, 208.0F, 188.0F);
  line(x0, y0, x1, y0, edge);
  line(x1, y0, x1, y1, edge);
  line(x1, y1, x0, y1, edge);
  line(x0, y1, x0, y0, edge);

  // Light quarter grid so the square world reads at a glance.
  const Color grid(48.0F, 58.0F, 72.0F);
  for (int i = 1; i < 4; i++) {
    float t = static_cast<float>(i) * 0.25F;
    line(x0 + side * t, y0, x0 + side * t, y1, grid);
    line(x0, y0 + side * t, x1, y0 + side * t, grid);
  }

  // North mark: +z is up.
  line(x0 + side * 0.5F, y0 + 8.0F, x0 + side * 0.5F, y0 + 2.0F,
       Color(255.0F, 80.0F, 70.0F));

  if (trailX != nullptr && trailZ != nullptr && trailN > 1) {
    const Color trail(210.0F, 206.0F, 170.0F);
    float ax, ay, bx, by;
    fullMapToScreen(trailX[trailN - 1], trailZ[trailN - 1], screenW, screenH, &ax,
                    &ay);
    for (int i = 0; i < trailN; i++) {
      fullMapToScreen(trailX[i], trailZ[i], screenW, screenH, &bx, &by);
      line(ax, ay, bx, by, trail);
      ax = bx;
      ay = by;
    }
  }

  for (int i = 0; i < n; i++) {
    float sx, sy;
    fullMapToScreen(blips[i].x, blips[i].z, screenW, screenH, &sx, &sy);
    mark(sx, sy, blips[i].kind);
  }

  // Fast-travel sites, highlighted by pick.
  const float sites[5][2] = {{0.0F, -20.0F},
                             {-151.0F, 156.0F},
                             {-100.0F, -86.0F},
                             {-360.0F, 260.0F},
                             {8.0F, -40.0F}};
  for (int i = 0; i < 5; i++) {
    float sx, sy;
    fullMapToScreen(sites[i][0], sites[i][1], screenW, screenH, &sx, &sy);
    const Color c = (i == pick) ? Color(255.0F, 220.0F, 90.0F)
                                : Color(180.0F, 190.0F, 160.0F);
    box(sx, sy, i == pick ? 5.0F : 3.4F, c);
  }

  float psx, psy;
  fullMapToScreen(px, pz, screenW, screenH, &psx, &psy);
  const float syaw = sinf(heading);
  const float cyaw = cosf(heading);
  // Screen: +x right, +z up. Forward is (sin yaw, cos yaw).
  const float fx = syaw;
  const float fy = -cyaw;
  const float rx = cyaw;
  const float ry = syaw;
  const Color self(255.0F, 236.0F, 160.0F);
  line(psx + fx * 7.0F, psy + fy * 7.0F, psx - fx * 4.0F + rx * 3.5F,
       psy - fy * 4.0F + ry * 3.5F, self);
  line(psx + fx * 7.0F, psy + fy * 7.0F, psx - fx * 4.0F - rx * 3.5F,
       psy - fy * 4.0F - ry * 3.5F, self);
  line(psx - fx * 4.0F + rx * 3.5F, psy - fy * 4.0F + ry * 3.5F,
       psx - fx * 4.0F - rx * 3.5F, psy - fy * 4.0F - ry * 3.5F, self);

  // Travel list panel.
  const float lx = x1 + 10.0F;
  const float ly = y0;
  const float lw = screenW - lx - 10.0F;
  const float lh = side;
  if (lw > 40.0F) {
    Lines::pushScreenRect(lx, ly, lx + lw, ly + lh, Color(16.0F, 18.0F, 26.0F));
    line(lx, ly, lx + lw, ly, edge);
    line(lx + lw, ly, lx + lw, ly + lh, edge);
    line(lx + lw, ly + lh, lx, ly + lh, edge);
    line(lx, ly + lh, lx, ly, edge);
    for (int i = 0; i < 5; i++) {
      float ry0 = ly + 28.0F + static_cast<float>(i) * 16.0F;
      if (i == pick) {
        Lines::pushScreenRect(lx + 4.0F, ry0 - 2.0F, lx + lw - 4.0F, ry0 + 10.0F,
                              Color(48.0F, 42.0F, 22.0F));
      }
    }
  }
}

}  // namespace Hud
}  // namespace Racer
