// burn/digdepth A/B script (RACER_TEST_DIGDEPTH, test builds only). Seated
// in first person, each bucket machine in turn: lowers its bucket into the
// snow standing still, then digs on until well past full. Reports how deep
// the bucket shell sits inside ground (DIGT lines) next to what it holds.
// Build with -DRACER_DIG_LEGACY as well for the old behaviour.
#ifdef RACER_TEST_DIGDEPTH
#include <math.h>
#include <stdio.h>

#include "racer_dig.hpp"
#include "racer_game.hpp"
#include "racer_terrain.hpp"

namespace Racer {

using Tyra::Vec4;

namespace {
constexpr float kDU = Terrain::kUnitsPerMetre;
// Stage lengths (s): skid, loader, excavator.
constexpr float kStageT[3] = {26.0F, 28.0F, 26.0F};

float sunkAt(const Vec4& p) { return Dig::depthIn(p.x, p.y, p.z, Dig::kMaskAll, false) / kDU; }
}  // namespace

void RacerGame::digTestSetup() {
  skid.place(34.0F, -8.0F, 0.0F);
  loader.place(44.0F, -8.0F, 0.0F, corners[2].tire.radius);
  loader.hyd.setOilC(40.0F);
  excav.place(24.0F, -8.0F, 0.0F);
  excav.oilC = 40.0F;
  dozer.place(52.0F, -34.0F, 0.0F);
  adt.place(60.0F, -34.0F, 0.0F, corners[2].tire.radius);
  enterSkid();
  helpHold = 0.0F;
  if (!firstPerson) toggleView();
  digStage = 0;
  digT = 0.0F;
  printf("DIGT setup legacy=%d\n", Dig::kEnabled ? 0 : 1);
}

void RacerGame::digTestNext() {
  printf("DIGT stage %d END maxSunk %.3f m\n", digStage, digMaxSunk);
  if (digStage == 0) {
    exitSkid();
    enterLoader();
  } else if (digStage == 1) {
    exitLoader();
    enterExcav();
  }
  helpHold = 0.0F;
  if (!firstPerson) toggleView();
  digStage++;
  digT = 0.0F;
  digRep = 0.0F;
  digMaxSunk = 0.0F;
  if (digStage > 2) printf("DIGT SUMMARY done\n");
}

// 0-2 s settle; 2-7 lower standing still; 7-21 drive in, bucket down, on
// past full; 21-23 stop and curl; last 3 s chase camera.
void RacerGame::digTestSkidInput(float dt, SkidInput* in) {
  digT += dt;
  const float t = digT;
  if (t > 2.0F && t < 7.0F) in->lift = -1.0F;
  if (t >= 7.0F && t < 21.0F) {
    in->trackL = in->trackR = 0.45F;
    in->lift = -1.0F;
  }
  if (t >= 21.0F && t < 23.0F) in->tilt = 1.0F;
  if (t >= kStageT[0] - 3.0F && firstPerson) toggleView();
  float sunk = 0.0F;
  int worstK = -1;
  Vec4 worstP(0.0F, 0.0F, 0.0F);
  {
    const float prof[3][2] = {{0.85F, 0.0F}, {0.12F, -0.03F}, {-0.05F, 0.10F}};
    float pf = skid.edgeF() - SkidSteer::kLipReachM * cosf(skid.curl);
    float cc = cosf(skid.curl), sn = sinf(skid.curl);
    for (int k = 0; k < 3; k++) {
      for (int s = -1; s <= 1; s++) {
        Vec4 p = skid.trackPoint(pf + prof[k][0] * cc - prof[k][1] * sn, skid.armH + prof[k][0] * sn + prof[k][1] * cc,
                                 0.45F * SkidSteer::kBucketWM * static_cast<float>(s));
        float d = sunkAt(p);
        if (d > sunk) { sunk = d; worstK = k * 3 + s + 1; worstP = p; }
      }
    }
  }
  if (sunk > digMaxSunk) {
    if (sunk > 0.06F && sunk > digMaxSunk + 0.02F) printf("DIGT max stage %d t=%.2f sunk %.3f m\n", digStage, digT, sunk);
    digMaxSunk = sunk;
  }
  digRep += dt;
  if (digRep >= 0.5F) {
    digRep = 0.0F;
    printf("DIGT skid t=%.1f sunk %.3f m arms %.2f curl %.2f v %.2f load %.0f kg fill %.0f%% blocked %lld cut %.1f kN%s\n",
           t, sunk, skid.armH, skid.curl, skid.groundV, skid.loadKg(), skid.fill() * 100.0F,
           skid.blockedFrames, skid.fCutN * 1e-3F, skid.stalled ? " STALL" : "");
    if (worstK >= 0) {
      Terrain::Column col;
      Terrain::columnAt(Terrain::cellOf(worstP.x), Terrain::cellOf(worstP.z), &col);
      printf("DIGT skidpt k %d y %.3f spans", worstK, worstP.y);
      for (int i = 0; i < col.n; i++) printf(" [%d %.3f..%.3f d%d f%d]", col.s[i].mat, col.s[i].bot, col.s[i].top, col.s[i].dens, col.s[i].flags);
      printf("\n");
    }
  }
  if (t >= kStageT[0]) digTestNext();
}

void RacerGame::digTestLoaderInput(float dt, LoaderInput* in) {
  digT += dt;
  const float t = digT;
  if (t > 2.0F && t < 7.0F) in->lift = -1.0F;
  if (t >= 7.0F && t < 23.0F) {
    in->drive = 0.6F;
    in->lift = -0.6F;
  }
  if (t >= 23.0F && t < 25.0F) in->tilt = 1.0F;
  if (t >= kStageT[1] - 3.0F && firstPerson) toggleView();
  float sunk = 0.0F;
  for (int k = 0; k < 2; k++) {
    for (int s = -1; s <= 1; s++) {
      Vec4 p = loader.bucketPoint(WheelLoader::kProfile[k][0], WheelLoader::kProfile[k][1],
                                  0.9F * WheelLoader::kBucketHalfW * static_cast<float>(s));
      float d = sunkAt(p);
      if (d > sunk) sunk = d;
    }
  }
  if (sunk > digMaxSunk) {
    if (sunk > 0.06F && sunk > digMaxSunk + 0.02F) printf("DIGT max stage %d t=%.2f sunk %.3f m\n", digStage, digT, sunk);
    digMaxSunk = sunk;
  }
  digRep += dt;
  if (digRep >= 0.5F) {
    digRep = 0.0F;
    printf("DIGT loader t=%.1f sunk %.3f m lift %.2f tilt %.2f v %.2f load %.0f kg fill %.0f%% pushed %lld g blocked %lld dig %.1f kN\n", t,
           sunk, loader.lift, loader.tilt, loader.speed / kDU, static_cast<float>(loader.loadG) * 0.001F,
           loader.fill() * 100.0F, loader.pushedTotalG, loader.blockedFrames, loader.digResistN * 1e-3F);
  }
  if (t >= kStageT[1]) digTestNext();
}

// Joint-space operator: levers proportional to the error to an IK pose.
// 0-2 settle; 2-6 curled bucket over the ground (r 4.5 m, y +0.8); 6-11
// press it straight down, shell first (target y -0.8); 11-14 open and reach
// out (r 5.6, y +0.3, teeth down); 14-22 drag in to r 2.9 at y -0.7,
// curling as it comes (cuts until full, then the face is solid); 22-23
// lift out curled.
void RacerGame::digTestExcavInput(float dt, ExcavatorInput* in) {
  digT += dt;
  const float t = digT;
  float r = 4.5F, y = 0.8F, a3 = -2.6F;
  bool hold = t < 2.0F;
  if (t >= 6.0F && t < 11.0F) y = 0.8F - 1.6F * (t - 6.0F) / 3.0F;
  if (y < -0.8F) y = -0.8F;
  if (t >= 11.0F && t < 14.0F) { r = 5.6F; y = 0.3F; a3 = -1.6F; }
  if (t >= 14.0F && t < 22.0F) {
    float k = (t - 14.0F) / 6.0F;
    if (k > 1.0F) k = 1.0F;
    r = 5.6F - 2.7F * k;
    y = t < 15.0F ? 0.3F - 1.0F * (t - 14.0F) : -0.7F;
    a3 = -1.6F - 0.8F * k;
  }
  if (t >= 22.0F) { r = 3.5F; y = 1.6F; a3 = -2.6F; }
  if (!hold) {
    float q1t, q2t, q3t;
    excav.solveIK(r, y, a3, &q1t, &q2t, &q3t);
    auto lv = [](float e) { float v = e * 3.0F; return v > 1.0F ? 1.0F : (v < -1.0F ? -1.0F : v); };
    in->boom = lv(q1t - excav.q1);
    in->stick = lv(q2t - excav.q2);
    in->bucket = -lv(q3t - excav.q3);
  }
  if (t >= kStageT[2] - 3.0F && firstPerson) toggleView();
  float sunk = 0.0F;
  for (int i = 1; i <= 4; i++) {
    for (int s = -1; s <= 1; s++) {
      Vec4 p = excav.bucketPoint(Excavator::kProfile[i][0], Excavator::kProfile[i][1],
                                 0.85F * Excavator::kBucketHalfWM * static_cast<float>(s));
      float d = sunkAt(p);
      if (d > sunk) sunk = d;
    }
  }
  if (sunk > digMaxSunk) {
    if (sunk > 0.06F && sunk > digMaxSunk + 0.02F) printf("DIGT max stage %d t=%.2f sunk %.3f m\n", digStage, digT, sunk);
    digMaxSunk = sunk;
  }
  digRep += dt;
  if (digRep >= 0.5F) {
    digRep = 0.0F;
    printf("DIGT excav t=%.1f sunk %.3f m q %.2f %.2f %.2f tipY %.2f load %.0f kg fill %.0f%% blocked %lld dig %.1f kN\n", t, sunk,
           excav.q1, excav.q2, excav.q3, excav.tipY(), static_cast<float>(excav.loadG) * 0.001F, excav.fill() * 100.0F,
           excav.blockedFrames, excav.digResistN * 1e-3F);
  }
  if (t >= kStageT[2] && digStage == 2) digTestNext();
}

}  // namespace Racer
#endif  // RACER_TEST_DIGDEPTH
