// M14 visual check build (RACER_TEST_VIEWS): a tour of every seat so the
// controls bubble can be seen, camera rings around the parked machines at
// several distances, then a scripted deep dozer dig with a spike scan.
// Not part of the timed regression set; build with -DRACER_TEST_VIEWS
// (add -DRACER_PROFILE for frame-section timings).
#include "racer_game.hpp"
#include "racer_terrain.hpp"
#include "racer_solid.hpp"

#include <math.h>
#include <stdio.h>

namespace Racer {

#ifdef RACER_TEST_VIEWS
using Tyra::Vec4;

namespace {
constexpr float kVU = Terrain::kUnitsPerMetre;
constexpr float kSeatT = 4.0F;   // seconds in each seat
constexpr int kSeats = 8;
constexpr float kRingT = 8.0F;   // seconds per camera ring
constexpr int kRings = 5;
constexpr float kPassT = 6.0F;   // seconds per dozer pass
constexpr int kPasses = 14;
float gTop[96][360];
}  // namespace

void RacerGame::viewsLeaveSeat() {
  if (inLoader) exitLoader();
  if (inExcav) exitExcav();
  if (inDozer) exitDozer();
  if (inSkid) exitSkid();
  if (inGrader) exitGrader();
  if (inCrane) exitCrane();
  if (inAdt) exitAdt();
  if (inCar) inCar = false;
}

// Cells in the dig box: spikes (a top over 0.30 m above all four
// neighbours), the steepest step between neighbours, and how far the
// ground stands above / sits below the generated surface.
void RacerGame::viewsSpikeScan(const char* tag) {
  const int nx = 96, nz = 360;
  int ix0 = Terrain::cellOf(viewsDigX) - nx / 2;
  int iz0 = Terrain::cellOf(viewsDigZ) - nz / 2 + Terrain::cellOf(6.0F * kVU);
  for (int j = 0; j < nz; j++)
    for (int i = 0; i < nx; i++) {
      Terrain::Column c;
      Terrain::columnAt(ix0 + i, iz0 + j, &c);
      gTop[i][j] = c.n > 0 ? Terrain::columnTop(c) : 0.0F;
    }
  int spikes = 0, steep = 0, walls = 0;
  float worstWall = 0.0F;
  int wwI = 0, wwJ = 0;
  float worstSpike = 0.0F, worstStep = 0.0F, maxUp = -1e9F, maxDown = 1e9F;
  int wsI = 0, wsJ = 0, wtI = 0, wtJ = 0;
  for (int j = 1; j < nz - 1; j++)
    for (int i = 1; i < nx - 1; i++) {
      float t = gTop[i][j];
      float n0 = gTop[i - 1][j], n1 = gTop[i + 1][j], n2 = gTop[i][j - 1], n3 = gTop[i][j + 1];
      float nmax = fmaxf(fmaxf(n0, n1), fmaxf(n2, n3));
      float over = t - nmax;
      if (over > 0.30F * kVU) spikes++;
      if (over > worstSpike) {
        worstSpike = over;
        wsI = i;
        wsJ = j;
      }
      float nmin = fminf(fminf(n0, n1), fminf(n2, n3));
      float step = t - nmin;
      if (step > 1.0F * kVU) steep++;
      if (step > worstStep) {
        worstStep = step;
        wtI = i;
        wtJ = j;
      }
      float gen = Terrain::generator(Terrain::cellCentre(ix0 + i), Terrain::cellCentre(iz0 + j));
      float d = t - gen;
      // A wall standing above the old surface: over 0.6 m above its lowest
      // neighbour and over 0.5 m above the generated ground.
      if (step > 0.6F * kVU && d > 0.5F * kVU) {
        walls++;
        if (d > worstWall) {
          worstWall = d;
          wwI = i;
          wwJ = j;
        }
      }
      if (d > maxUp) maxUp = d;
      if (d < maxDown) maxDown = d;
    }
  printf("VIEWS WALLS %s t=%.1f cells=%d worst %.2f m above the old ground at (%.2f,%.2f) | relax-stalls %d\n", tag,
         viewsClock, walls, worstWall / kVU, Terrain::cellCentre(ix0 + wwI), Terrain::cellCentre(iz0 + wwJ),
         Terrain::refusedEdits());
  printf("VIEWS SPIKES %s t=%.1f spikes(>0.30m over all 4)=%d worst %.2f m at (%.2f,%.2f) | steps>1.0m %d worst %.2f m at "
         "(%.2f,%.2f) | above gen max %.2f m, below gen max %.2f m | dozer blade %.2f rip %.2f at (%.2f,%.2f)\n",
         tag, viewsClock, spikes, worstSpike / kVU, Terrain::cellCentre(ix0 + wsI), Terrain::cellCentre(iz0 + wsJ), steep,
         worstStep / kVU, Terrain::cellCentre(ix0 + wtI), Terrain::cellCentre(iz0 + wtJ), maxUp / kVU, -maxDown / kVU,
         dozer.bladeH, dozer.ripD, dozer.x, dozer.z);
}

void RacerGame::testViews(float dt) {
#ifdef RACER_VIEWS_DIGONLY
  if (viewsClock == 0.0F) viewsClock = 2.0F + kSeatT * kSeats + kRingT * kRings - 2.0F;
#endif
  viewsClock += dt;
  const float t = viewsClock;
  viewsCam = false;
#ifdef RACER_VIEWS_BIGMAP
  // Test-only visual tour of the 4 km x 4 km expanded map + FPS + far-area dig check.
  {
    if (t < 2.0F) return;
    static bool digDone = false;
    static int fpsFrames = 0;
    static float fpsTime = 0.0F;
    fpsFrames++;
    fpsTime += dt;
    if (fpsTime >= 2.0F) {
      printf("BIGMAP FPS t=%.1f fps=%.2f solidTris=%d\n", t, static_cast<float>(fpsFrames) / fpsTime, Solid::lastTris());
      fpsFrames = 0;
      fpsTime = 0.0F;
    }

    float px = 26.0F, pz = -26.0F, yaw = -0.35F, pitch = -0.14F, eye = 5.5F;
    float fx = 14.0F, fz = -8.0F;
    int pose = 1;
    if (t < 7.0F) {
      // Pose 1: Spawn Yard + Minimap + Machines
      pose = 1; px = 26.0F; pz = -26.0F; fx = 14.0F; fz = -8.0F; yaw = -0.35F; pitch = -0.14F; eye = 5.5F;
    } else if (t < 12.0F) {
      // Pose 2: Mirror Lake (Frozen Glacier Lake + Pier + Warming Lodge + Pines)
      pose = 2; px = -205.0F; pz = 198.0F; fx = -275.0F; fz = 235.0F; yaw = -1.12F; pitch = -0.16F; eye = 10.0F;
    } else if (t < 17.0F) {
      // Pose 3: Summit Overlook + Beacon Tower + Alpine Chalet + Northwind Ridge
      pose = 3; px = 334.0F; pz = 420.0F; fx = 360.0F; fz = 440.0F; yaw = 0.78F; pitch = -0.05F; eye = 7.0F;
    } else if (t < 22.0F) {
      // Pose 4: Timber Valley + Wooden Bridge + Graded Buggy Trail + Pines
      pose = 4; px = 136.0F; pz = -366.0F; fx = 180.0F; fz = -368.0F; yaw = 1.54F; pitch = -0.12F; eye = 6.5F;
    } else if (t < 27.0F) {
      // Pose 5: High-Altitude Overview over Mirror Lake, Pier, Trail & Pines
      pose = 5; px = -238.0F; pz = 138.0F; fx = -285.0F; fz = 210.0F; yaw = -0.58F; pitch = -0.58F; eye = 52.0F;
    } else {
      // Pose 6: Far-map Dig Verification (~365 u outside spawn, in Timber Valley)
      pose = 6; px = -112.0F; pz = -345.0F; fx = -100.0F; fz = -355.0F; yaw = 2.25F; pitch = -0.34F; eye = 5.8F;
      if (!digDone) {
        digDone = true;
        Terrain::setSimCenter(fx, fz);
        int cx0 = Terrain::cellOf(fx) - 18, cx1 = Terrain::cellOf(fx) + 18;
        int cz0 = Terrain::cellOf(fz) - 8, cz1 = Terrain::cellOf(fz) + 8;
        long long snowCut = 0, soilCut = 0;
        for (int iz = cz0; iz <= cz1; iz++) {
          for (int ix = cx0; ix <= cx1; ix++) {
            float cutY = Terrain::generator(Terrain::cellCentre(ix), Terrain::cellCentre(iz)) - 0.85F * kVU;
            int g1 = Terrain::carveAbove(ix, iz, cutY, Terrain::MatSnow, 1000000);
            int g2 = Terrain::carveAbove(ix, iz, cutY, Terrain::MatSoil, 1000000);
            snowCut += g1;
            soilCut += g2;
            if (g1 > 0) Terrain::deposit(ix, cz1 + 4 + (iz & 3), Terrain::MatSnow, g1);
            if (g2 > 0) Terrain::deposit(ix, cz0 - 4 - (iz & 3), Terrain::MatSoil, g2);
          }
        }
        Terrain::relax(cx0 - 6, cz0 - 10, cx1 + 6, cz1 + 10, 4);
        printf("BIGMAP DIG TEST at (%.1f, %.1f): snowCut=%lld g soilCut=%lld g anyEdits=%d\n",
               fx, fz, snowCut, soilCut, Terrain::anyEdits() ? 1 : 0);
      }
    }
    if (pose != viewsRing) {
      viewsRing = pose;
      printf("BIGMAP POSE %d t=%.2f cam=(%.1f,%.1f) focus=(%.1f,%.1f) solidTris=%d\n",
             pose, t, px, pz, fx, fz, Solid::lastTris());
    }
    playerPos.x = fx;
    playerPos.z = fz;
    playerPos.y = Terrain::heightAt(fx, fz);
    playerYaw = yaw;
    float gy = Terrain::heightAt(px, pz);
    float cp = cosf(pitch);
    viewsCamPos = Vec4(px, gy + eye, pz);
    viewsCamLook = Vec4(viewsCamPos.x + sinf(yaw) * cp * 24.0F, viewsCamPos.y + sinf(pitch) * 24.0F,
                        viewsCamPos.z + cosf(yaw) * cp * 24.0F);
    viewsCam = true;
    camPos = viewsCamPos;
    camLook = viewsCamLook;
    return;
  }
#endif
#ifdef RACER_VIEWS_POSES
  // V3 sky check: fixed world-space camera poses, identical on every build.
  // boot = default camera (t < 2). Then chase, first person, a camera turn
  // (yaw sweeps, mid-turn still at t 15), and a look toward the sun.
  {
    if (t < 2.0F) return;
    float px = 27.0F, pz = -14.0F;
    const float saz = atan2f(-0.459F, 0.408F);
    float yaw = 0.0F, pitch = 0.0F, eye = 3.0F, back = 0.0F;
    int pose = 0;
    if (t < 7.0F) { pose = 1; px = 40.0F; pz = 30.0F; yaw = 3.1415927F; pitch = -0.16F; eye = 6.0F; }  // chase
    else if (t < 11.0F) { pose = 2; px = 40.0F; pz = 12.0F; yaw = 3.1415927F; pitch = 0.04F; eye = 1.7F; }  // first person
    else if (t < 18.0F) { pose = 3; yaw = 0.6F + (t - 11.0F) * 0.45F; pitch = 0.10F; eye = 2.5F; }  // turn
    else { pose = 4; yaw = saz; pitch = 0.30F; eye = 2.5F; }                        // toward the sun
    if (pose != viewsRing) {
      viewsRing = pose;
      printf("POSE %d t=%.2f yaw=%.3f pitch=%.3f sunAz=%.3f\n", pose, t, yaw, pitch, saz);
    }
    float gy = Terrain::heightAt(px, pz);
    float cp = cosf(pitch);
    viewsCamPos = Vec4(px - sinf(yaw) * back, gy + eye, pz - cosf(yaw) * back);
    viewsCamLook = Vec4(viewsCamPos.x + sinf(yaw) * cp * 20.0F, viewsCamPos.y + sinf(pitch) * 20.0F,
                        viewsCamPos.z + cosf(yaw) * cp * 20.0F);
    viewsCam = true;
    camPos = viewsCamPos;
    camLook = viewsCamLook;
    return;
  }
#endif
#ifdef RACER_VIEWS_GALLERY
  // Burn/realism: fixed-camera gallery of every parked machine (front
  // 3/4 then rear 3/4, 4 s each) so before/after shots match exactly.
  {
    const float kShotT = 4.0F;
    const float t0 = 3.0F;
    if (t < t0) return;
    int s = static_cast<int>((t - t0) / kShotT);
    if (s >= 18) {
      if (!viewsDone) {
        viewsDone = true;
        printf("GALLERY DONE t=%.1f\n", t);
      }
      return;
    }
    int m = s >> 1;
    bool rear = (s & 1) != 0;
    Vec4 c, f, r;
    float d = 10.0F, h = 3.5F, lookU = 1.3F;
    switch (m) {
      case 0: c = excav.origin; f = excav.tF; r = excav.tR; d = 9.0F; h = 3.6F; lookU = 1.6F; break;
      case 1: c = skid.origin; f = skid.tF; r = skid.tR; d = 5.2F; h = 2.3F; lookU = 1.0F; break;
      case 2: c = loader.joint; f = loader.fF; r = loader.fR; d = 7.5F; h = 3.0F; lookU = 1.2F; break;
      case 3: c = dozer.origin; f = dozer.tF; r = dozer.tR; d = 8.0F; h = 3.2F; lookU = 1.3F; break;
      case 4: c = grader.origin; f = grader.tF; r = grader.tR; d = 11.0F; h = 3.8F; lookU = 1.4F; break;
      case 5: c = crane.origin; f = crane.tF; r = crane.tR; d = 12.0F; h = 4.2F; lookU = 2.0F; break;
      case 6: c = adt.joint; f = adt.cF; r = adt.cR; d = 8.5F; h = 3.2F; lookU = 1.0F; break;
      case 7: {
        Vec4 up;
        carBasis(&f, &r, &up);
        c = carPos; d = 7.0F; h = 2.6F; lookU = 0.6F;
        break;
      }
      default: {  // close front 3/4 of the excavator cab again (rounded reference)
        c = excav.origin; f = excav.tF; r = excav.tR; d = 7.0F; h = 3.0F; lookU = 2.0F;
        break;
      }
    }
    if (s != viewsRing) {
      viewsRing = s;
      printf("GALLERY shot %d machine %d %s t=%.2f\n", s, m, rear ? "rear" : "front", t);
      printf("GALLERY tris excav %d dozer %d skid %d loader %d grader %d crane %d adt %d car %d total %d\n",
             Solid::slotTris(Solid::kCacheExcav), Solid::slotTris(Solid::kCacheDozer), Solid::slotTris(Solid::kCacheSkid),
             Solid::slotTris(Solid::kCacheLoader), Solid::slotTris(Solid::kCacheGrader), Solid::slotTris(Solid::kCacheCrane),
             Solid::slotTris(Solid::kCacheAdt), Solid::slotTris(Solid::kCacheCar), Solid::lastTris());
    }
    float a = rear ? 0.75F + 3.1415927F : 0.75F;
    float ca = cosf(a), sa = sinf(a);
    Vec4 off((f.x * ca + r.x * sa) * d * kVU, 0.0F, (f.z * ca + r.z * sa) * d * kVU);
    viewsCamPos = Vec4(c.x + off.x, 0.0F, c.z + off.z);
    float gy = Terrain::heightAt(c.x, c.z);
    float ch = Terrain::heightAt(viewsCamPos.x, viewsCamPos.z);
    viewsCamPos.y = fmaxf(c.y, gy) + h * kVU;
    if (viewsCamPos.y < ch + 1.5F) viewsCamPos.y = ch + 1.5F;
    viewsCamLook = Vec4(c.x, fmaxf(c.y, gy) + lookU * kVU, c.z);
    // Robot parked 4 m behind the camera, out of the shot.
    {
      float ol = sqrtf(off.x * off.x + off.z * off.z);
      float kk = ol > 1e-3F ? (ol + 4.0F * kVU) / ol : 1.0F;
      float px = c.x + off.x * kk, pz = c.z + off.z * kk;
      playerPos = Vec4(px, Terrain::heightAt(px, pz), pz);
    }
    viewsCam = true;
    camPos = viewsCamPos;
    camLook = viewsCamLook;
    return;
  }
#endif
  // 1. Seat tour, 2 s on foot first.
#ifdef RACER_VIEWS_WALK
  // Test-only: walk forward 6 s first so the robot's walk cycle shows.
  const float t1 = 6.0F;
  if (t < t1) {
    firstPerson = false;  // third person, so the robot is in view
    playerYaw += dt * 0.25F;
    playerPos.x += sinf(playerYaw) * dt * 3.0F;
    playerPos.z += cosf(playerYaw) * dt * 3.0F;
    playerPos.y = Terrain::heightAt(playerPos.x, playerPos.z);
    return;
  }
#else
  const float t1 = 2.0F;
#endif
  if (t >= t1 && t < t1 + kSeatT * kSeats) {
    int k = static_cast<int>((t - t1) / kSeatT);
#ifdef RACER_VIEWS_FP
    firstPerson = true;  // burn/realism: seat tour in the operator's view
#endif
    if (k != viewsSeat) {
      viewsLeaveSeat();
      viewsSeat = k;
      printf("VIEWS seat %d t=%.1f\n", k + 1, t);
      switch (k) {
        case 0:
          inCar = true;
          camYaw = carYaw;
          break;
        case 1: enterLoader(); break;
        case 2: enterExcav(); break;
        case 3: enterDozer(); break;
        case 4: enterAdt(); break;
        case 5:
          enterSkid();
          say("PARK, ARMS DOWN, EMPTY TO SWAP");
          break;
        case 6: enterGrader(); break;
        default:
          enterCrane();
          say("HOOK OVER THE CRATE FIRST");
          break;
      }
    }
    return;
  }
  // 2. On foot, camera rings: grader + crane at 14 / 26 / 42 units, then
  //    the whole fleet at 30 and 55.
  const float t2 = t1 + kSeatT * kSeats;
  if (t >= t2 && t < t2 + kRingT * kRings) {
    if (viewsSeat >= 0) {
      viewsLeaveSeat();
      viewsSeat = -1;
      playerPos = Vec4(4.0F, 0.0F, -18.0F);
      playerPos.y = Terrain::heightAt(playerPos.x, playerPos.z);
    }
    int r = static_cast<int>((t - t2) / kRingT);
    float u = (t - t2) / kRingT - static_cast<float>(r);
    static const float cx[kRings] = {17.5F, 17.5F, 17.5F, 27.0F, 27.0F};
    static const float cz[kRings] = {-28.0F, -28.0F, -28.0F, -14.0F, -14.0F};
    static const float rad[kRings] = {14.0F, 26.0F, 42.0F, 30.0F, 55.0F};
    static const float hgt[kRings] = {6.0F, 8.0F, 10.0F, 9.0F, 14.0F};
    if (r != viewsRing) {
      viewsRing = r;
      printf("VIEWS ring %d t=%.1f centre (%.1f,%.1f) radius %.0f\n", r + 1, t, cx[r], cz[r], rad[r]);
    }
    float a = u * 6.2831853F;
    float gy = Terrain::heightAt(cx[r], cz[r]);
    viewsCamLook = Vec4(cx[r], gy + 1.5F, cz[r]);
    viewsCamPos = Vec4(cx[r] + sinf(a) * rad[r], 0.0F, cz[r] + cosf(a) * rad[r]);
    float ch = Terrain::heightAt(viewsCamPos.x, viewsCamPos.z);
    viewsCamPos.y = fmaxf(gy + hgt[r], ch + 2.0F);
    viewsCam = true;
    camPos = viewsCamPos;
    camLook = viewsCamLook;
    return;
  }
  // 3. Deep dozer dig: blade fully down, shanks down, forward and back over
  //    the same lane, a little steer on alternate passes.
  const float t3 = t2 + kRingT * kRings;
  if (t >= t3 && t < t3 + kPassT * kPasses) {
    if (!inDozer) {
      enterDozer();
      viewsDigX = dozer.x;
      viewsDigZ = dozer.z;
      viewsSpikeScan("before");
    }
    int p = static_cast<int>((t - t3) / kPassT);
    float u = (t - t3) / kPassT - static_cast<float>(p);
    if (p != viewsPass) {
      if (viewsPass >= 0) {
        char tag[16];
        snprintf(tag, sizeof(tag), "pass%d", viewsPass + 1);
        viewsSpikeScan(tag);
      }
      viewsPass = p;
    }
    viewsDozerOn = true;
    // Forward to 12 m past the start, back to the start, again and again.
    float goal = (p & 1) ? viewsDigZ : viewsDigZ + 12.0F * kVU;
    float v = (goal - dozer.z) * 0.6F;
    v = fmaxf(-1.0F, fminf(1.0F, v));
    if (u > 0.92F) v = 0.0F;
    viewsDozerIn.trackL = v;
    viewsDozerIn.trackR = v;
    viewsDozerIn.lift = -1.0F;
    viewsDozerIn.tilt = 0.0F;
    viewsDozerIn.ripper = -1.0F;
    return;
  }
  // 4. Look at the dig from around it.
  const float t4 = t3 + kPassT * kPasses;
  if (viewsDozerOn) {
    viewsDozerOn = false;
    viewsSpikeScan("final");
    viewsLeaveSeat();
    printf("VIEWS dig views t=%.1f\n", t);
  }
  if (t < t4 + 16.0F) {
    float u = (t - t4) / 16.0F;
    float a = u * 6.2831853F;
    float cx = viewsDigX, cz = viewsDigZ + 6.0F * kVU;
    float gy = Terrain::heightAt(cx, cz);
    viewsCamLook = Vec4(cx, gy, cz);
    viewsCamPos = Vec4(cx + sinf(a) * 16.0F, gy + 9.0F, cz + cosf(a) * 16.0F);
    camPos = viewsCamPos;
    camLook = viewsCamLook;
    viewsCam = true;
    return;
  }
  if (!viewsDone) {
    viewsDone = true;
    printf("VIEWS DONE t=%.1f\n", t);
  }
}
#endif

}  // namespace Racer
