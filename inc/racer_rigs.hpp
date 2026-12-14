#pragma once
// Burn track "selfclip" (Dec 2026): what keeps each machine's front end out
// of its own body, and where its hydraulic cylinders are pinned.
//
//  - Clear: body volumes as boxes / circles in each machine's side plane
//    (metres, the same frame its solid model uses), copied from the solid
//    models' panels. A joint step that brings the arm, stick, bucket or boom
//    closer than kBandM to a panel slows in proportion and stops kMinM off it.
//  - Rig: cylinder mount points (metres, machine or link frame) and each
//    cylinder's barrel length (its closed length, 0.95 x the shortest pin to
//    pin distance over the joint range), so the barrel stays one length and
//    only the rod slides out. A remodel should move these numbers with the
//    panels they sit on, not the draw code.

#include <math.h>

namespace Racer {
namespace Clear {

constexpr float kBandM = 0.25F;  // inside this, motion toward the body slows
constexpr float kMinM = 0.04F;   // it stops this far off the panel

// Signed distance (outside +) of (x, y) to a box and to a disc.
inline float box2(float x, float y, float x0, float x1, float y0, float y1) {
  float a = x0 - x, b = x - x1, c = y0 - y, d = y - y1;
  float m = a > b ? a : b;
  m = m > c ? m : c;
  return m > d ? m : d;
}
inline float disc2(float x, float y, float cx, float cy, float r) {
  float dx = x - cx, dy = y - cy;
  return sqrtf(dx * dx + dy * dy) - r;
}
inline float box3(float x, float y, float z, float x0, float x1, float y0, float y1, float z0, float z1) {
  float m = box2(x, y, x0, x1, y0, y1);
  float c = z0 - z, d = z - z1;
  m = m > c ? m : c;
  return m > d ? m : d;
}

// Joint by joint: a step that lowers the clearance while inside the band is
// scaled by how much room is left (a smooth stop), and one that would end
// under kMinM (and lower than now) is refused. A pose that starts inside the
// body can always move out. q is updated in place; clear(q) is the pose's
// clearance (metres). Returns true when some joint was slowed or held.
template <int N, class F>
inline bool guardStep(float* q, const float* qNew, F clear) {
  bool held = false;
  float c = clear(q);
  for (int j = 0; j < N; j++) {
    if (qNew[j] == q[j]) continue;
    float was = q[j];
    q[j] = qNew[j];
    float c1 = clear(q);
    if (c1 < c && c1 < kBandM) {
      float s = c >= kBandM ? 1.0F : (c <= kMinM ? 0.0F : (c - kMinM) / (kBandM - kMinM));
      if (s < 1.0F) {
        q[j] = was + (qNew[j] - was) * s;
        c1 = clear(q);
        held = true;
      }
      if (c1 < kMinM && c1 < c) {
        q[j] = was;
        c1 = c;
        held = true;
      }
    }
    c = c1;
  }
  return held;
}

}  // namespace Clear

namespace Rig {

// Two links pinned at A (length ra) and B (length rb) meet at H: the
// solution on the (px, py) side of A. Out of reach: H on the line A -> B at ra.
inline void linkJoint(float ax, float ay, float ra, float bx, float by, float rb, float px, float py, float* hx,
                      float* hy) {
  float ex = bx - ax, ey = by - ay;
  float d = sqrtf(ex * ex + ey * ey);
  if (d < 1e-4F || d > ra + rb || d < fabsf(ra - rb)) {
    float k = d > 1e-4F ? ra / d : 0.0F;
    *hx = ax + ex * k;
    *hy = ay + ey * k;
    return;
  }
  float a = (ra * ra - rb * rb + d * d) / (2.0F * d);
  float h = sqrtf(ra * ra - a * a > 0.0F ? ra * ra - a * a : 0.0F);
  float mx = ax + ex * a / d, my = ay + ey * a / d;
  float t1x = mx - ey * h / d, t1y = my + ex * h / d;
  float t2x = mx + ey * h / d, t2y = my - ex * h / d;
  bool first = (t1x - ax) * px + (t1y - ay) * py >= (t2x - ax) * px + (t2y - ay) * py;
  *hx = first ? t1x : t2x;
  *hy = first ? t1y : t2y;
}

// Excavator, boom plane (r out from the swing axis, y up from the track
// bottom, lateral x + right), metres.
namespace Excav {
// Body (house deck + cab from the front of the deck back, any height up to
// the cab roof; undercarriage + idlers at any swing).
constexpr float kHouseFrontR = 0.95F, kCabTopY = 2.86F;
constexpr float kUnderR = 1.45F, kUnderTopY = 0.75F;
// Twin boom cylinders: house front -> boom underside (t along foot->tip,
// n along the boom's up normal), at lateral +-kBoomCylLat; a cross pin
// through the boom carries the rod eyes.
constexpr float kBoomCylBaseR = 0.95F, kBoomCylBaseY = 1.05F, kBoomCylLat = 0.27F;
constexpr float kBoomCylT = 0.40F, kBoomCylN = -0.25F;
constexpr float kBoomCylBarrel = 0.85F;  // pin to pin 0.90 .. 1.75
// Stick cylinder: boom knee top (n above the knee line) -> stick heel.
constexpr float kStickCylBaseN = 0.06F;
constexpr float kStickHeelM = 0.45F;     // heel behind the boom/stick pin
constexpr float kStickCylBarrel = 1.67F;  // 1.76 .. 2.58
// Bucket cylinder: stick back (kBucketCylT past the boom pin, kBucketCylN
// off the stick line) -> the H-link joint H. Side links from the stick
// (kSideLinkBack behind the bucket pin) to H, H-link from H to the bucket's
// link pin (bucket frame u, v). H solves the four-bar each frame.
constexpr float kBucketCylT = 0.35F, kBucketCylN = 0.16F;
constexpr float kSideLinkBack = 0.30F, kSideLinkM = 0.42F, kHLinkM = 0.40F;
constexpr float kLinkPinU = 0.12F, kLinkPinV = -0.22F;
constexpr float kBucketCylBarrel = 1.14F;  // 1.20 .. 1.86
}  // namespace Excav

// Wheel loader, front frame (z forward from the articulation pin, y up from
// wheel-centre height, x right), world units as WheelLoader.
namespace Loader {
// Lift rams: front frame nose, low -> under each arm (t along the arm from
// its pivot, n off the arm line), in line with the arm (x +-kArmX).
constexpr float kArmX = 0.58F;
constexpr float kFrameSideX = 0.45F;  // a lug from the frame side out to the ram
constexpr float kLiftBaseZ = 1.62F, kLiftBaseY = -0.08F;
constexpr float kLiftRodT = 0.30F, kLiftRodN = -0.10F;
constexpr float kLiftBarrel = 1.20F;  // 1.27 .. 2.27
// Tilt ram: a cross tube between the arm towers -> the bell crank's bottom.
constexpr float kTowerX = 0.48F;
constexpr float kTiltBaseZ = 0.50F, kTiltBaseY = 1.20F;
constexpr float kTiltBarrel = 0.99F;  // 1.05 .. 2.16
// Body: front frame and the front tires (the bucket clears both at every
// lift and tilt; kept for the remodel).
}  // namespace Loader

// Skid steer, machine frame (f forward from the frame centre, u up from the
// track bottom, r right), metres.
namespace Skid {
constexpr float kArmR = 0.74F;        // arms (and rams) at r = +-kArmR
constexpr float kBodySideR = 0.62F;   // lug from the body side to the ram
constexpr float kTowerF = -0.55F, kTowerU = 1.70F;  // arm pivots
constexpr float kLiftBaseF = -0.95F, kLiftBaseU = 1.02F;
constexpr float kLiftRodT = 0.68F, kLiftRodN = 0.10F;  // along tower->bucket pivot, off it (up normal)
constexpr float kLiftBarrel = 1.60F;  // 1.69 .. 2.30
// Body: tracks (stadium, ends of radius kTrackEndM), body box, cab.
constexpr float kTrackEndF = 0.725F, kTrackEndM = 0.275F, kTrackTopU = 0.55F;
constexpr float kBodyFrontF = 0.75F, kBodyLoU = 0.35F, kBodyTopU = 1.05F;
constexpr float kCabFrontF = 0.70F, kCabTopU = 2.05F;
}  // namespace Skid

// Dozer, machine frame: hood top -> blade back.
namespace Dozer {
// burn/realism: base on lugs outside the remodelled hood (half width 0.70).
constexpr float kLiftBaseF = 1.30F, kLiftBaseU = 1.50F, kLiftBaseR = 0.80F;
constexpr float kLiftRodF = -0.30F, kLiftRodU = 1.00F, kLiftRodR = 0.90F;  // blade frame
constexpr float kLiftBarrel = 0.96F;  // 1.01 .. 1.46
}  // namespace Dozer

// Crane truck, truck frame: slew house -> boom (along its line).
namespace Crane {
constexpr float kLuffBaseAlong = 0.60F, kLuffBaseU = 1.80F, kLuffRodAlong = 1.80F;
constexpr float kLuffBarrel = 1.14F;  // 1.20 .. 1.69
// Body: carrier cab and deck (boom and jib keep clear of both).
constexpr float kCabF0 = 0.70F, kCabF1 = 2.70F, kCabU0 = 1.15F, kCabU1 = 2.90F, kCabHalfW = 1.00F;
constexpr float kDeckF0 = -3.40F, kDeckF1 = 2.70F, kDeckU1 = 1.15F, kDeckHalfW = 1.00F;
constexpr float kBoomRadM = 0.24F, kFlyRadM = 0.17F, kJibRadM = 0.09F;
}  // namespace Crane

}  // namespace Rig
}  // namespace Racer
