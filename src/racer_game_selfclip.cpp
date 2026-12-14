// Selfclip visual check build (-DRACER_TEST_SELFCLIP): each machine with an
// arm, bucket, blade or boom is driven to the ends of its joints, pushing
// toward its own body, from the seated (first-person) and chase cameras.
// Each phase shows its name with say() so screenshots label themselves, and
// prints the pose, the body clearance and whether a guard held a joint.
#include "racer_game.hpp"
#include "racer_solid.hpp"

#ifdef RACER_TEST_SELFCLIP
#include <math.h>
#include <stdio.h>

#include "racer_terrain.hpp"

namespace Racer {

using Tyra::Vec4;

namespace {
struct ScStep {
  int m;      // 0 excavator, 1 skid, 2 loader, 3 crane, 4 dozer
  float dur;
  bool fp;
  float a, b, c, d;
  const char* tag;
};
// Excavator a boom b stick c bucket; skid a lift b tilt; loader a lift b tilt;
// crane a outrig b boom c jib d extend; dozer a lift.
const ScStep kSteps[] = {
    {0, 8.0F, true, -0.5F, -1.0F, 1.0F, 0.0F, "EX FP CURL IN"},
    {0, 3.0F, false, 0.0F, 0.0F, 0.0F, 0.0F, "EX TP CURL IN"},
    {0, 8.0F, false, 1.0F, 1.0F, -1.0F, 0.0F, "EX TP FULL OUT"},
    {0, 3.0F, true, 0.0F, 0.0F, 0.0F, 0.0F, "EX FP FULL OUT"},
    {0, 7.0F, false, -1.0F, -1.0F, 1.0F, 0.0F, "EX TP LOW IN"},
    {0, 3.0F, true, 0.0F, 0.0F, 0.0F, 0.0F, "EX FP LOW IN"},
    {1, 7.0F, true, -1.0F, 1.0F, 0.0F, 0.0F, "SK FP RACK LOW"},
    {1, 3.0F, false, 0.0F, 0.0F, 0.0F, 0.0F, "SK TP RACK LOW"},
    {1, 8.0F, false, 1.0F, -1.0F, 0.0F, 0.0F, "SK TP UP DUMP"},
    {1, 3.0F, true, 0.0F, 0.0F, 0.0F, 0.0F, "SK FP UP DUMP"},
    {1, 3.0F, false, 0.0F, 1.0F, 0.0F, 0.0F, "SK TP UP RACK"},
    {2, 6.0F, false, -1.0F, 1.0F, 0.0F, 0.0F, "LD TP LOW RACK"},
    {2, 3.0F, true, 0.0F, 0.0F, 0.0F, 0.0F, "LD FP LOW RACK"},
    {2, 7.0F, false, 1.0F, 1.0F, 0.0F, 0.0F, "LD TP UP RACK"},
    {2, 4.0F, true, 0.0F, -1.0F, 0.0F, 0.0F, "LD FP UP DUMP"},
    {3, 7.0F, false, 1.0F, 0.0F, 0.0F, 0.0F, "CR OUTRIGGERS"},
    {3, 8.0F, false, 0.0F, -1.0F, 0.0F, 0.0F, "CR TP BOOM DOWN"},
    {3, 3.0F, true, 0.0F, 0.0F, 0.0F, 0.0F, "CR FP BOOM DOWN"},
    {3, 8.0F, false, 0.0F, 0.0F, -1.0F, 0.0F, "CR TP JIB DOWN"},
    {3, 3.0F, true, 0.0F, 0.0F, 0.0F, 0.0F, "CR FP JIB DOWN"},
    {4, 5.0F, false, 1.0F, 0.0F, 0.0F, 0.0F, "DZ TP BLADE UP"},
    {4, 3.0F, true, 0.0F, 0.0F, 0.0F, 0.0F, "DZ FP BLADE UP"},
    {4, 6.0F, false, -1.0F, 0.0F, 0.0F, 0.0F, "DZ TP BLADE DOWN"},
    {4, 3.0F, true, 0.0F, 0.0F, 0.0F, 0.0F, "DZ FP BLADE DOWN"},
};
constexpr int kStepN = sizeof(kSteps) / sizeof(kSteps[0]);
constexpr float kStart = 3.0F;
}  // namespace

void RacerGame::scLeaveSeat() {
  if (inLoader) exitLoader();
  if (inExcav) exitExcav();
  if (inDozer) exitDozer();
  if (inSkid) exitSkid();
  if (inGrader) exitGrader();
  if (inCrane) exitCrane();
  if (inAdt) exitAdt();
  if (inCar) inCar = false;
}

void RacerGame::scReport(const char* tag) {
  int m = scMachine;
  if (m == 0) {
    printf("SC %s t=%.1f q=(%.3f %.3f %.3f) clear %.3f held %d\n", tag, scClock, excav.q1, excav.q2, excav.q3,
           excav.bodyClearance(excav.q1, excav.q2, excav.q3), excav.bodyHeld ? 1 : 0);
  } else if (m == 1) {
    printf("SC %s t=%.1f armH %.3f curl %.3f clear %.3f held %d\n", tag, scClock, skid.armH, skid.curl,
           skid.bucketClearance(skid.armH, skid.curl), skid.bodyHeld ? 1 : 0);
  } else if (m == 2) {
    printf("SC %s t=%.1f lift %.3f tilt %.3f\n", tag, scClock, loader.lift, loader.tilt);
  } else if (m == 3) {
    printf("SC %s t=%.1f set %d slew %.3f elev %.3f ext %.3f jib %.3f clear %.3f held %d\n", tag, scClock,
           crane.outriggersSet() ? 1 : 0, crane.slew, crane.elev, crane.ext, crane.jibA,
           crane.bodyClearance(crane.slew, crane.elev, crane.ext, crane.jibA), crane.bodyHeld ? 1 : 0);
  } else if (m == 4) {
    printf("SC %s t=%.1f blade %.3f\n", tag, scClock, dozer.bladeH);
  }
  printf("SC nearclip tris %d\n", Solid::lastNearClipped());
}

void RacerGame::testSelfclip(float dt) {
  scClock += dt;
  scOn = false;
  if (scClock < kStart || scDone) return;
  float t = scClock - kStart;
  int k = 0;
  while (k < kStepN && t >= kSteps[k].dur) {
    t -= kSteps[k].dur;
    k++;
  }
  if (k >= kStepN) {
    if (!scDone) {
      scReport("end");
      scLeaveSeat();
      scDone = true;
      printf("SC DONE t=%.1f\n", scClock);
    }
    return;
  }
  const ScStep& s = kSteps[k];
  if (k != scStep) {
    if (scStep >= 0) scReport(kSteps[scStep].tag);
    scStep = k;
    if (s.m != scMachine) {
      scLeaveSeat();
      scMachine = s.m;
      switch (s.m) {
        case 0: enterExcav(); break;
        case 1: enterSkid(); break;
        case 2: enterLoader(); break;
        case 3: enterCrane(); break;
        default: enterDozer(); break;
      }
    }
    firstPerson = s.fp;
    say(s.tag);
    printf("SC step %s t=%.1f\n", s.tag, scClock);
  }
  scOn = true;
  ctlHold = 0.0F;
  ctlPinned = false;
  if (!s.fp) {
    // Close side view from the left (cab side), so a front end passing
    // into its own body would show.
    Vec4 c, f, r;
    float dist = 9.0F, up = 1.6F;
    if (s.m == 0) {
      c = excav.housePoint(0.8F, 1.2F, 0.0F);
      f = excav.hF;
      r = excav.hR;
      dist = 10.0F;
    } else if (s.m == 1) {
      c = skid.trackPoint(0.6F, 1.0F, 0.0F);
      f = skid.tF;
      r = skid.tR;
      dist = 6.5F;
    } else if (s.m == 2) {
      c = loader.joint + loader.fF * 1.0F;
      f = loader.fF;
      r = loader.fR;
      dist = 8.0F;
    } else if (s.m == 3) {
      c = crane.trackPoint(0.0F, 2.0F, 0.0F);
      f = Vec4(sinf(crane.yaw), 0.0F, cosf(crane.yaw));
      r = Vec4(cosf(crane.yaw), 0.0F, -sinf(crane.yaw));
      dist = 13.0F;
      up = 2.5F;
    } else {
      c = dozer.trackPoint(1.0F, 1.0F, 0.0F);
      f = Vec4(sinf(dozer.yaw), 0.0F, cosf(dozer.yaw));
      r = Vec4(cosf(dozer.yaw), 0.0F, -sinf(dozer.yaw));
      dist = 8.5F;
    }
    const float u = Terrain::kUnitsPerMetre;
    camPos = Vec4(c.x - r.x * dist * u + f.x * 1.5F * u, c.y + up * u, c.z - r.z * dist * u + f.z * 1.5F * u);
    camLook = Vec4(c.x, c.y, c.z);
  }
  scEx = ExcavatorInput{};
  scSk = SkidInput{};
  scLd = LoaderInput{};
  scCr = CraneInput{};
  scDz = DozerInput{};
  switch (s.m) {
    case 0:
      scEx.boom = s.a;
      scEx.stick = s.b;
      scEx.bucket = s.c;
      break;
    case 1:
      scSk.lift = s.a;
      scSk.tilt = s.b;
      break;
    case 2:
      scLd.lift = s.a;
      scLd.tilt = s.b;
      break;
    case 3:
      scCr.outrig = s.a;
      scCr.boom = s.b;
      scCr.jib = s.c;
      scCr.extend = s.d;
      break;
    default:
      scDz.lift = s.a;
      break;
  }
}

}  // namespace Racer
#endif
