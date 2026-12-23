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
    {-360.0F, 260.0F, BlipPlace},   // Mirror Lake
    {-152.0F, 174.0F, BlipPlace},   // Cabin Village
    {360.0F, 440.0F, BlipPlace},    // Summit Overlook
    {180.0F, -370.0F, BlipPlace},   // Timber Valley
    {560.0F, -560.0F, BlipPlace},   // South Tarn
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

Color colorOf(unsigned char kind) {
  if (kind == BlipBench) return Color(255.0F, 210.0F, 90.0F);
  if (kind == BlipMachine) return Color(120.0F, 210.0F, 255.0F);
  if (kind == BlipHill) return Color(230.0F, 230.0F, 240.0F);
  return Color(180.0F, 255.0F, 170.0F);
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
    cross(sx, syy, blips[i].kind == BlipHill ? 2.4F : 2.0F, colorOf(blips[i].kind));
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

}  // namespace Hud
}  // namespace Racer
