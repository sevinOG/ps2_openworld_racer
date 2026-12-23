// RacerGame side of the parts depot (plan M10): the drive-in bay beside the
// bench, the bench's service mode (hoses off and on from the unlimited
// catalog, oil poured in), its drawing, and the RACER_TEST_DEPOT script.
#include <math.h>

#include "racer_game.hpp"
#include "racer_solid.hpp"
#include "racer_solidkit.hpp"
#include "racer_terrain.hpp"
#ifdef RACER_LOADER_TEST
#include <stdio.h>
#endif

namespace Racer {

using Tyra::Color;
using Tyra::Vec4;

namespace {
constexpr float kPourMlPerS = 30000.0F / 60.0F;  // catalog drum pump, 30 L/min

// Whole number into a text buffer (digits only; the HUD font has no
// punctuation).
int putInt(char* out, int v) {
  char tmp[12];
  int n = 0;
  if (v < 0) v = 0;
  do {
    tmp[n++] = static_cast<char>('0' + v % 10);
    v /= 10;
  } while (v > 0 && n < 11);
  for (int i = 0; i < n; i++) out[i] = tmp[n - 1 - i];
  return n;
}

float wrapAngle(float a) {
  while (a > 3.14159265F) a -= 6.2831853F;
  while (a < -3.14159265F) a += 6.2831853F;
  return a;
}

int putStr(char* out, const char* s) {
  int n = 0;
  while (s[n] != '\0') {
    out[n] = s[n];
    n++;
  }
  return n;
}
}  // namespace

bool RacerGame::loaderInBay() const {
  float dx = loader.joint.x - bayPos.x;
  float dz = loader.joint.z - bayPos.z;
  return fabsf(dx) < kBayHalfX && fabsf(dz) < kBayHalfZ;
}

void RacerGame::updateService(float dt, bool up, bool down, bool act, bool hold) {
  if (helpHold > 0.0F) {
    helpHold -= dt;
    if (helpHold < 0.0F) helpHold = 0.0F;
  }
  const int n = Damage::kHoseN + 1;
  if (up) serviceSel = (serviceSel + n - 1) % n;
  if (down) serviceSel = (serviceSel + 1) % n;
  if (serviceSel < Damage::kHoseN) {
    if (act) {
      if (!loader.dmg.hose[serviceSel].removed) {
        loader.dmg.removeHose(serviceSel);
        say("HOSE OFF - LINE OPEN");
      } else {
        loader.dmg.installHose(serviceSel);
        say("NEW HOSE FITTED");
      }
    }
    servicePourMl = 0.0F;
  } else if (hold) {
    servicePourMl += kPourMlPerS * dt;
    int whole = static_cast<int>(servicePourMl);
    servicePourMl -= static_cast<float>(whole);
    int got = loader.hyd.refill(whole);
    if (got == 0 && !serviceFullSaid) {
      say("TANK FULL");
      serviceFullSaid = true;
    }
    if (got > 0) serviceFullSaid = false;
  } else {
    servicePourMl = 0.0F;
  }
}

int RacerGame::serviceRows(char rows[6][28]) const {
  int r = 0;
  int k = putStr(rows[r], "SERVICE - LOADER IN BAY");
  rows[r++][k] = '\0';
  for (int i = 0; i < Damage::kHoseN; i++) {
    const Hose& h = loader.dmg.hose[i];
    k = putStr(rows[r], serviceSel == i ? "> " : "  ");
    k += putStr(rows[r] + k, i == 0 ? "L LIFT HOSE " : "R LIFT HOSE ");
    k += putStr(rows[r] + k, h.removed ? "OFF" : hoseStageName(h.stage));
    rows[r++][k] = '\0';
  }
  const HydraulicsState& st = loader.hyd.state();
  k = putStr(rows[r], serviceSel == Damage::kHoseN ? "> " : "  ");
  k += putStr(rows[r] + k, "OIL ");
  k += putInt(rows[r] + k, st.tankMl);
  k += putStr(rows[r] + k, " OF ");
  k += putInt(rows[r] + k, Hydraulics::kTankMl);
  rows[r++][k] = '\0';
  k = putStr(rows[r], serviceSel < Damage::kHoseN ? "SQUARE TAKES OFF OR FITS" : "HOLD SQUARE POURS OIL");
  rows[r++][k] = '\0';
  k = putStr(rows[r], "UP DOWN PICKS  TRIANGLE EXITS");
  rows[r++][k] = '\0';
  return r;
}

void RacerGame::drawDepot() {
  // Solid shaded steel service shed: four steel posts, side rails, back
  // corrugated rails, overhead yellow gantry I-beam + hoist trolley & hook.
  const bool occupied = loaderInBay();
  const float hx = kBayHalfX + 0.4F, hz = kBayHalfZ + 0.4F, roof = 3.4F;
  {
    Solid::Frame F;
    F.set(Solid::V3(bayPos.x, bayPos.y, bayPos.z),
          Solid::V3(0.0F, 0.0F, 1.0F), Solid::V3(0.0F, 1.0F, 0.0F),
          Solid::V3(1.0F, 0.0F, 0.0F), 1.0F);
    const Color steel(82.0F, 88.0F, 102.0F);
    const Color roofC(106.0F, 114.0F, 128.0F);
    const Color craneC(238.0F, 182.0F, 34.0F);
    const Color darkC(46.0F, 50.0F, 58.0F);
    const float p = 0.13F;
    // Four corner steel columns seated to each corner's terrain height (cached once)
    static bool sPostInit = false;
    static float y00, y10, y01, y11;
    if (!sPostInit) {
      y00 = Terrain::heightAt(bayPos.x - hx, bayPos.z - hz) - bayPos.y - 0.20F;
      y10 = Terrain::heightAt(bayPos.x + hx, bayPos.z - hz) - bayPos.y - 0.20F;
      y01 = Terrain::heightAt(bayPos.x - hx, bayPos.z + hz) - bayPos.y - 0.20F;
      y11 = Terrain::heightAt(bayPos.x + hx, bayPos.z + hz) - bayPos.y - 0.20F;
      sPostInit = true;
    }
    Solid::cbox(F, -hz - p, -hz + p, y00, roof, -hx - p, -hx + p, 0.0F, steel);
    Solid::cbox(F, -hz - p, -hz + p, y10, roof,  hx - p,  hx + p, 0.0F, steel);
    Solid::cbox(F,  hz - p,  hz + p, y01, roof, -hx - p, -hx + p, 0.0F, steel);
    Solid::cbox(F,  hz - p,  hz + p, y11, roof,  hx - p,  hx + p, 0.0F, steel);
    // Top roof perimeter beams
    Solid::cbox(F, -hz - p, hz + p, roof - 0.18F, roof + 0.04F, -hx - p, -hx + p, 0.0F, roofC);
    Solid::cbox(F, -hz - p, hz + p, roof - 0.18F, roof + 0.04F,  hx - p,  hx + p, 0.0F, roofC);
    Solid::cbox(F, -hz - p, -hz + p, roof - 0.18F, roof + 0.04F, -hx, hx, 0.0F, roofC);
    Solid::cbox(F,  hz - p,  hz + p, roof - 0.18F, roof + 0.04F, -hx, hx, 0.0F, roofC);
    // Closed back wall (+z end): horizontal steel cladding rails
    for (int k = 2; k <= 3; k++) {
      float y = roof * 0.25F * static_cast<float>(k);
      Solid::cbox(F, hz - 0.07F, hz + 0.07F, y - 0.10F, y + 0.10F, -hx, hx, 0.0F, steel);
    }
    // Overhead yellow gantry I-beam, hoist trolley, and hanging hook
    Solid::cbox(F, 0.68F, 0.92F, roof - 0.30F, roof - 0.08F, -hx + 0.05F, hx - 0.05F, 0.0F, craneC, true);
    Solid::cbox(F, 0.64F, 0.96F, roof - 0.44F, roof - 0.28F, -0.24F, 0.24F, 0.0F, darkC);
    Solid::cbox(F, 0.76F, 0.84F, roof - 1.10F, roof - 0.44F, -0.04F, 0.04F, 0.0F, craneC);
    Solid::cbox(F, 0.73F, 0.87F, roof - 1.24F, roof - 1.06F, -0.10F, 0.10F, 0.0F, darkC);
  }
  if (occupied) {
    Color floorC(255.0F, 200.0F, 90.0F);
    Vec4 c[4] = {Vec4(bayPos.x - hx, 0.0F, bayPos.z - hz), Vec4(bayPos.x + hx, 0.0F, bayPos.z - hz),
                 Vec4(bayPos.x + hx, 0.0F, bayPos.z + hz), Vec4(bayPos.x - hx, 0.0F, bayPos.z + hz)};
    for (int i = 0; i < 4; i++) c[i].y = Terrain::heightAt(c[i].x, c[i].z) + 0.04F;
    for (int i = 0; i < 4; i++) line(c[i], c[(i + 1) % 4], floorC);
  }

  // At the service table: the loader's hoses laid out on the bench, in
  // their stage colours (a removed one shows only its two fittings), and
  // the oil level as a bar.
  if (atBench && serviceMode) {
    float t = benchPos.y + 0.95F;
    Color ok(30.0F, 30.0F, 36.0F), weep(220.0F, 150.0F, 40.0F), split(235.0F, 40.0F, 30.0F);
    Color fit(206.0F, 204.0F, 214.0F), sel(255.0F, 236.0F, 214.0F);
    for (int i = 0; i < Damage::kHoseN; i++) {
      const Hose& h = loader.dmg.hose[i];
      float z = benchPos.z - 0.5F + 0.6F * static_cast<float>(i);
      Vec4 a(benchPos.x - 1.2F, t, z), b(benchPos.x + 1.2F, t, z);
      line(a, Vec4(a.x + 0.15F, t, z), fit);
      line(Vec4(b.x - 0.15F, t, z), b, fit);
      if (!h.removed) {
        const Color& col = h.stage == HoseOk ? ok : (h.stage == HoseWeep ? weep : split);
        line(Vec4(a.x + 0.15F, t, z), Vec4(b.x - 0.15F, t, z), col);
        line(Vec4(a.x + 0.15F, t + 0.03F, z), Vec4(b.x - 0.15F, t + 0.03F, z), col);
      }
      if (serviceSel == i) line(Vec4(a.x, t, z - 0.18F), Vec4(b.x, t, z - 0.18F), sel);
    }
    float lvl = static_cast<float>(loader.hyd.state().tankMl) / static_cast<float>(Hydraulics::kTankMl);
    Vec4 base(benchPos.x + 1.5F, t, benchPos.z + 0.9F);
    Color oil(120.0F, 80.0F, 30.0F);
    line(base, Vec4(base.x, t + 1.0F, base.z), fit);
    line(Vec4(base.x + 0.12F, t, base.z), Vec4(base.x + 0.12F, t + 1.0F * lvl, base.z), oil);
    line(Vec4(base.x + 0.08F, t, base.z), Vec4(base.x + 0.08F, t + 1.0F * lvl, base.z), oil);
    if (serviceSel == Damage::kHoseN) line(Vec4(base.x - 0.1F, t, base.z), Vec4(base.x - 0.1F, t + 1.0F, base.z), sel);
  }
}

#ifdef RACER_TEST_DEPOT
// M10 RACER_TEST_DEPOT: break the loader's lift hose as in M9 (rock ->
// pinhole -> burst at relief -> tank drained, cavitating), drive it into the
// depot bay, service it at the bench (hose off, new hose on, oil poured to
// the fill), then raise and hold: it works again. Books: oil (tank + leaked
// = fill + refilled), snow, wax.
void RacerGame::testDepotScript(LoaderInput* in) {
  const WheelLoader& L = loader;
  const HydraulicsState& h = L.hyd.state();
  auto book = [&]() {
    bool ok = h.tankMl + h.leakedMl == Hydraulics::kTankMl + h.refilledMl && h.tankMl >= 0;
    if (!ok) dpBookOk = false;
    return ok;
  };
  auto logLine = [&](const char* tag) {
    testSkipNext = true;
    bool ok = book();
    printf("DEPOT %s t=%.2f lift %.4f work %.1f bar cap %.1f bar leak %.2f L/min tank %d leaked %lld refilled %lld "
           "book %s%s hoses %s%s/%s%s bay %d joint (%.2f,%.2f) bay (%.2f,%.2f) wax %.1f\n",
           tag, testPhaseClock, L.lift, h.workP * 1e-5F, h.capP * 1e-5F, h.leakQ * 60000.0F, h.tankMl, h.leakedMl,
           h.refilledMl, ok ? "OK" : "BAD", h.cavitating ? " CAVITATING" : "", hoseStageName(L.dmg.hose[0].stage),
           L.dmg.hose[0].removed ? "(OFF)" : "", hoseStageName(L.dmg.hose[1].stage),
           L.dmg.hose[1].removed ? "(OFF)" : "", loaderInBay() ? 1 : 0, L.joint.x, L.joint.z, bayPos.x, bayPos.z,
           wax);
  };
  if (inLoader) in->tilt = -L.tilt * 3.0F;
  switch (testPhase) {
    case 0:
      if (testPhaseClock > 3.0F) {
        logLine("start");
        testPhaseTo(1, "RAISE ARMS");
      }
      break;
    case 1:
      in->lift = 1.0F;
      if (L.lift >= 0.15F) testPhaseTo(2, "HOLD");
      break;
    case 2:
      if (testPhaseClock > 1.0F) {
        Vec4 a, b;
        loader.hoseEnds(0, &a, &b);
        const float u = Terrain::kUnitsPerMetre;
        const float r = 0.15F * u;
        loader.dmg.dropRock(Vec4((a.x + b.x) * 0.5F, (a.y + b.y) * 0.5F + 3.0F * u + r, (a.z + b.z) * 0.5F), r,
                            38.0F);
        testPhaseTo(3, "ROCK FALLS");
      }
      break;
    case 3:
      if (L.dmg.rock.resting || testPhaseClock > 4.0F) {
        printf("DEPOT hit %.0f N s -> %s\n", L.dmg.lastHitNs, hoseStageName(L.dmg.hose[0].stage));
        testPhaseTo(4, "RAISE - BREAK IT");
      }
      break;
    case 4:
      in->lift = 1.0F;
      if (h.cavitating) dpCavSeen = true;
      if (testPhaseClock - dpLast >= 2.0F) {
        dpLast = testPhaseClock;
        logLine("breaking");
      }
      if ((dpCavSeen && h.tankMl < 1600) || testPhaseClock > 30.0F) {
        dpBroken = L.dmg.worstStage() == HoseBurst && dpCavSeen;
        logLine("broken");
        dpLast = 0.0F;
        testPhaseTo(5, "DRIVE TO THE DEPOT");
      }
      break;
    case 5: {
      // Drive into the bay, steering at its centre; stop with the joint
      // near the middle.
      float want = atan2f(bayPos.x - L.joint.x, bayPos.z - L.joint.z);
      float err = wrapAngle(want - (L.yawR + L.artic));
      float st = -2.5F * err;
      in->steer = st > 1.0F ? 1.0F : (st < -1.0F ? -1.0F : st);
      float dz = bayPos.z - L.joint.z;
      in->drive = dz > 2.0F ? 0.6F : (dz > 0.3F ? 0.25F : 0.0F);
      if (testPhaseClock - dpLast >= 2.0F) {
        dpLast = testPhaseClock;
        printf("DEPOT drive t=%.2f joint (%.2f,%.2f) v %.2f u/s dig %.1f kN fill %.0f%% bay %d\n", testPhaseClock,
               L.joint.x, L.joint.z, L.speed, L.digResistN * 1e-3F, L.fill() * 100.0F, loaderInBay() ? 1 : 0);
      }
      if ((dz <= 0.3F && fabsf(L.speed) < 0.05F) || testPhaseClock > 45.0F) {
        dpInBay = loaderInBay();
        logLine("parked");
        testPhaseTo(6, "IN THE BAY");
      }
      break;
    }
    case 6:
      if (testPhaseClock > 1.5F) {
        testScoopReport("in bay");
        // Out of the cab and over to the bench (the walk is not scripted:
        // on-foot input is the pad's).
        exitLoader();
        playerPos = Vec4(benchPos.x, 0.0F, benchPos.z - 2.0F);
        enterBench();
        printf("DEPOT bench: service mode %d\n", serviceMode ? 1 : 0);
        testPhaseTo(7, "SERVICE - HOSE OFF");
      }
      break;
    case 7:
      if (!dpActed && testPhaseClock > 1.0F) {
        dpActed = true;
        serviceSel = 0;
        svcIn.act = true;  // take the burst hose off
      }
      if (testPhaseClock > 2.0F) {
        dpRemovedOpen = L.dmg.hose[0].removed && L.dmg.liftCapLeakCdA() >= Damage::kOpenLineCdA;
        printf("DEPOT hose off: removed %d, line leak CdA %.2e m2\n", L.dmg.hose[0].removed ? 1 : 0,
               L.dmg.liftCapLeakCdA());
        svcIn.act = true;  // and fit a new one from the catalog
        testPhaseTo(8, "SERVICE - NEW HOSE");
      }
      break;
    case 8:
      if (testPhaseClock > 1.0F) {
        dpFixedOk = !L.dmg.hose[0].removed && L.dmg.hose[0].stage == HoseOk && L.dmg.hose[0].health == 1.0F &&
                    L.dmg.liftCapLeakCdA() == 0.0F;
        printf("DEPOT new hose: %s health %.3f, line leak CdA %.2e m2\n", hoseStageName(L.dmg.hose[0].stage),
               L.dmg.hose[0].health, L.dmg.liftCapLeakCdA());
        svcIn.down = true;
        serviceSel = Damage::kHoseN - 1;  // one more down lands on the oil
        dpTankBefore = h.tankMl;
        testPhaseTo(9, "SERVICE - POUR OIL");
      }
      break;
    case 9:
      svcIn.hold = true;
      if (testPhaseClock - dpLast >= 3.0F) {
        dpLast = testPhaseClock;
        logLine("pour");
      }
      if (h.tankMl >= Hydraulics::kTankMl && testPhaseClock > 1.0F) {
        dpRefillMl = h.tankMl - dpTankBefore;
        logLine("full");
        dpLast = 0.0F;
        testPhaseTo(10, "BACK IN THE CAB");
      }
      if (testPhaseClock > 60.0F) testPhaseTo(10, "BACK IN THE CAB");
      break;
    case 10:
      if (testPhaseClock > 1.0F) {
        atBench = false;
        serviceMode = false;
        engine->renderer.core.renderer3D.setFov(62.0F);
        enterLoader();
        testPhaseTo(11, "RAISE - WORKS AGAIN");
      }
      break;
    case 11:
      in->lift = 1.0F;
      if (h.workP > dpPeakP) dpPeakP = h.workP;
      if (h.leakQ > dpLeakMax) dpLeakMax = h.leakQ;
      if (h.cavitating) dpCavSeen = true;
      if (L.lift >= WheelLoader::kLiftMax - 1e-3F) dpTopReached = true;
      if (testPhaseClock - dpLast >= 1.0F) {
        dpLast = testPhaseClock;
        logLine("raise");
      }
      if ((dpTopReached && testPhaseClock > 4.0F) || testPhaseClock > 10.0F) {
        dpCavSeen = false;  // from here: no cavitation allowed
        testPhaseTo(12, "LOWER TO MID");
      }
      break;
    case 12:
      in->lift = -1.0F;
      if (h.cavitating) dpCavSeen = true;
      if (L.lift <= 0.15F || testPhaseClock > 6.0F) {
        dpLiftHold0 = L.lift;
        dpLast = 0.0F;
        testPhaseTo(13, "HOLD 10 S");
      }
      break;
    case 13:
      if (h.cavitating) dpCavSeen = true;
      if (h.leakQ > dpLeakMax) dpLeakMax = h.leakQ;
      // The lowering stops a frame after the spool centres: measure from
      // 0.5 s into the hold.
      if (testPhaseClock < 0.5F) {
        dpLiftHold0 = L.lift;
      } else if (fabsf(L.lift - dpLiftHold0) > dpDrift) {
        dpDrift = fabsf(L.lift - dpLiftHold0);
      }
      if (testPhaseClock - dpLast >= 2.0F) {
        dpLast = testPhaseClock;
        logLine("hold");
      }
      if (testPhaseClock > 10.5F) {
        testScoopReport("final");
        bool pOk = dpPeakP > 400.0e5F && dpTopReached;
        bool holdOk = dpDrift < 0.002F;
        bool leakOk = dpLeakMax == 0.0F && !dpCavSeen && h.tankMl == Hydraulics::kTankMl;
        bool waxOk = wax == testWax0;
        bool ok = book() && dpBookOk;
        printf("DEPOT SUMMARY broken (burst + cavitated) %s; in bay %s; hose off line open %s; new hose %s; "
               "refilled %d mL to %d %s; raise peak %.0f bar top %s %s; held drift %.5f rad %s; leak max %.3f "
               "L/min, cavitation %s, tank %d %s; wax %.1f -> %.1f %s; oil book tank+leaked=%lld fill+refilled=%lld "
               "%s\n",
               dpBroken ? "PASS" : "FAIL", dpInBay ? "PASS" : "FAIL", dpRemovedOpen ? "PASS" : "FAIL",
               dpFixedOk ? "PASS" : "FAIL", dpRefillMl, h.tankMl,
               dpRefillMl > 0 && h.tankMl == Hydraulics::kTankMl ? "PASS" : "FAIL", dpPeakP * 1e-5F,
               dpTopReached ? "yes" : "no", pOk ? "PASS" : "FAIL", dpDrift, holdOk ? "PASS" : "FAIL",
               dpLeakMax * 60000.0F, dpCavSeen ? "yes" : "no", h.tankMl, leakOk ? "PASS" : "FAIL", testWax0, wax,
               waxOk ? "PASS" : "FAIL", h.tankMl + h.leakedMl,
               static_cast<long long>(Hydraulics::kTankMl) + h.refilledMl, ok ? "PASS" : "FAIL");
        testPhaseTo(20, "DONE");
      }
      break;
    default:
      break;
  }
}
#endif

}  // namespace Racer
