#pragma once
// M17: shared builders for the rounded solid look (Solid batches). All
// sizes in metres unless a name says world; a Frame maps (forward, up,
// right) metres to world points. Smooth faces carry per-vertex normals,
// panel edges stay hard. Solid::setLowDetail(true) (far machines) drops
// bevels and halves segment counts.

#include <tyra>

#include "racer_solid.hpp"

namespace Racer {
namespace Solid {

inline V3 v3(const Tyra::Vec4& v) { return V3(v.x, v.y, v.z); }
inline float dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(const V3& a, const V3& b) {
  return V3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
V3 unit(const V3& v);

struct Frame {
  V3 o, f, u, r;     // origin (world) and unit axes
  V3 fk, uk, rk;     // axes times units per metre
  float k = 1.0F;
  void set(const Tyra::Vec4& O, const Tyra::Vec4& F, const Tyra::Vec4& U, const Tyra::Vec4& R, float K);
  void set(const V3& O, const V3& F, const V3& U, const V3& R, float K);
  // Axes as given (any length, positions use them as is); unit copies for
  // the normals; k is the forward axis' length.
  void setRaw(const V3& O, const V3& F, const V3& U, const V3& R);
  V3 p(float a, float b, float c) const {
    return V3(o.x + fk.x * a + uk.x * b + rk.x * c, o.y + fk.y * a + uk.y * b + rk.y * c,
              o.z + fk.z * a + uk.z * b + rk.z * c);
  }
  V3 d(float a, float b, float c) const { return unit(f * a + u * b + r * c); }
};

void setLowDetail(bool low);
bool lowDetail();
// Unit circle point i of n (n = 4, 6, 8, 10, 12, 16).
void circ(int n, int i, float* c, float* s);
// Chamfered box lo..hi (f, u, r metres), bevel bv. paint: side faces in the
// worn-paint texture (Paint batch).
void cbox(const Frame& F, float f0, float f1, float u0, float u1, float r0, float r1, float bv,
          const Tyra::Color& c, bool paint = false);
// Cylinder between world points a and b, radius in metres (F.k scale given).
void prism(const V3& a, const V3& b, float radM, float k, int n, const V3& axHint, const Tyra::Color& c,
           bool capA = true, bool capB = true);
// Tyre: n-sided tread with rounded shoulders, outer sidewall and a hub with
// spokes that turn (spin), inner face closed. Radii and width in world units.
void wheel(const V3& c, const V3& axleOut, float radW, float halfWW, float spin, const Tyra::Color& tire,
           const Tyra::Color& hub, bool lugs = false);
// Prism of a closed (f, u) profile extruded across r0..r1 with a bevel bv:
// smooth wall (averaged normals) unless hard, flat caps (fan from centroid).
void extrude(const Frame& F, const float* pf, const float* pu, int n, float r0, float r1, float bv,
             const Tyra::Color& c, bool hard = false);
// Stadium track loop in a Frame: contact half length hc, end radius re,
// loop height h (re <= h / 2 ... the ends are half ellipses), shoe band
// r0..r1 (textured, moving with phase), side plates, idler/sprocket hubs.
void track(const Frame& F, float hc, float re, float h, float r0, float r1, float phase,
           const Tyra::Color& side, const Tyra::Color& hub);
// Open shell: an open (f, u) polyline swept across r0..r1 (buckets, blades)
// with averaged normals, plus flat side plates (fan from the centroid)
// unless plates is false. Edge 0 (first segment) in lipC.
void openShell(const Frame& F, const float* pf, const float* pu, int n, float r0, float r1, const Tyra::Color& c,
               const Tyra::Color& lipC, bool plates = true);
// Cab with rounded corners (plan), a domed roof and glass from gu0 up.
void cabin(const Frame& F, float f0, float f1, float u0, float u1, float r0, float r1, const Tyra::Color& c,
           const Tyra::Color& glass, float gu0);
// Round bar (6 sides) and a hydraulic ram (8-sided barrel, 6-sided rod)
// between world points, radius in metres, k units per metre.
void beam(const V3& a, const V3& b, float radM, float k, const Tyra::Color& c);
void ram(const V3& base, const V3& end, float radM, float k, const Tyra::Color& barrel, const Tyra::Color& rod);
// Selfclip: a cylinder pinned at base and end whose barrel keeps one length
// (barrelM, metres x k; see racer_rigs.hpp) and whose rod slides out of it,
// barrel and rod on the one pin-to-pin line.
void ramL(const V3& base, const V3& end, float radM, float k, float barrelM, const Tyra::Color& barrel,
          const Tyra::Color& rod);
// A pin / lug (radius radM) from a to b, both ends capped.
inline void lug(const V3& a, const V3& b, float radM, float k, const Tyra::Color& c) { beam(a, b, radM, k, c); }
// burn/realism: ramL plus a clevis cross pin at both mounts (axis pinAx,
// default horizontal across the ram); ends sit exactly on base and end.
void ramP(const V3& base, const V3& end, float radM, float k, float barrelM, const Tyra::Color& barrel,
          const Tyra::Color& rod, const V3* pinAx = nullptr);
// Arc fender: open shell over a wheel, centre c (world), in the plane of
// unit fwd/up axes, radius radW (world), across lateral lat0..lat1 along
// unit axis side (world units), from angle a0 to a1 (0 = forward, pi/2 up).
void fender(const V3& c, const V3& fwd, const V3& up, const V3& side, float radW, float lat0, float lat1, float a0,
            float a1, const Tyra::Color& col);
// burn/realism: beam with a top and a bottom (f, u) polyline (m <= 8
// stations each), across r0..r1; concave / bowed outlines are fine.
void sectionBeam(const Frame& F, const float* tf, const float* tu, const float* bf, const float* bu, int m, float r0,
                 float r1, const Tyra::Color& c);
// Camera position (Solid::begin) and a far test for level of detail.
V3 eye();
bool isFar(const Tyra::Vec4& o, float metres);
// Soft blob shadow on the terrain, half extents hf, hr metres.
void shadow(const Frame& F, float hf, float hr);

}  // namespace Solid
}  // namespace Racer
