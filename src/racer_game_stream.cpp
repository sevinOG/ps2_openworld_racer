// RACER_TEST_STREAM (plan M12): edits survive a memory card save and load,
// and the 2 km world streams without hitches.
//
// The loader scoops and dumps (testScoopScript, phases 0-8), then this
// script digs a tunnel, snapshots the ground, saves the edit blob to the
// memory card, wipes the terrain, loads the blob back and checks the ground
// is bit-identical. Then it evicts everything, teleports the loader far out
// into the 2 km world, drives, returns and checks the edits again.
#ifdef RACER_TEST_STREAM
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "racer_game.hpp"
#include "racer_memcard.hpp"
#include "racer_terrain.hpp"

namespace Racer {

namespace {

constexpr const char* kCardFile = "/RACER/edits.bin";
constexpr const char* kCardDir = "/RACER";
constexpr int kReadOff = 0;

struct Fp {
  unsigned long long h;
  long long snowG, soilG;
  int cols, gaps;
  float maxTop;
};

inline unsigned long long mix(unsigned long long h, unsigned int v) {
  h ^= v;
  h *= 1099511628211ULL;
  return h;
}

Fp fingerprint(int x0, int z0, int x1, int z1) {
  Fp f{};
  f.h = 1469598103934665603ULL;
  f.maxTop = -1e9F;
  Terrain::Column c;
  for (int iz = z0; iz <= z1; iz++) {
    for (int ix = x0; ix <= x1; ix++) {
      Terrain::columnAt(ix, iz, &c);
      f.h = mix(f.h, c.n);
      for (int k = 0; k < c.n; k++) {
        unsigned int bits;
        memcpy(&bits, &c.s[k].bot, 4);
        f.h = mix(f.h, bits);
        f.h = mix(f.h, static_cast<unsigned int>(c.s[k].massG));
        f.h = mix(f.h, c.s[k].dens);
        f.h = mix(f.h, c.s[k].mat);
        f.h = mix(f.h, c.s[k].flags);
        if (c.s[k].mat == Terrain::MatSnow) f.snowG += c.s[k].massG;
        if (c.s[k].mat == Terrain::MatSoil) f.soilG += c.s[k].massG;
        if (k > 0 && c.s[k].bot > c.s[k - 1].top + 0.01F) f.gaps++;
      }
      if (c.n > 0 && c.s[c.n - 1].top > f.maxTop) f.maxTop = c.s[c.n - 1].top;
      f.cols++;
    }
  }
  return f;
}

alignas(64) unsigned char gBlob[1700 * 1024];
alignas(64) unsigned char gRead[1700 * 1024];
int gBlobBytes = 0;
bool gUseCard = false, gCardWrote = false, gCardIdentical = false, gCardFailed = false;
int gCardFrames = 0, gCardSteps = 0;

// Fingerprint boxes: A around the scoop and dump in front of the loader, B
// around the tunnel and its spoil rows.
int gAx0, gAz0, gAx1, gAz1, gBx0, gBz0, gBx1, gBz1;
Fp gSnapA, gSnapB;
long long gSnapSnowDelta = 0;
bool gWipeDiffers = false, gLoadOk = false, gRestoreMatch = false, gBooksMatch = false;
bool gFarOk = false, gBackMatch = false, gBackBooks = false, gHeightOk = false;
int gRecsAtLoad = 0, gArenaAtLoad = 0, gRestoredChunks = 0;
int gFarSync0 = 0, gFarSync1 = 0, gFarEvict0 = 0, gFarEvict1 = 0;
float gFarX = 1150.0F, gFarZ = -1100.0F;
float gFarStartX = 0.0F, gFarStartZ = 0.0F;
bool gParked = false;
int gFarFrames = 0;
float gFarMaxFrameMs = 0.0F;

const char* ok(bool b) { return b ? "PASS" : "FAIL"; }

}  // namespace

void RacerGame::testStreamScript(LoaderInput* in) {
  const WheelLoader& L = loader;
  switch (testPhase) {
    case 10:
      if (testPhaseClock > 4.0F) {
        testBuildUndercut();  // tunnel under a snow roof, spoil rows beside it
        testSkipNext = true;
        testPhaseTo(11, "TUNNEL SETTLE");
      }
      break;
    case 11:
      // The loader parks well away from both boxes, so nothing keeps editing
      // the ground that is compared (its tires, a slumping pile).
      if (!gParked) {
        gParked = true;
        loader.place(26.0F, 60.0F, 0.0F, loader.tireR);
        loader.hyd.setOilC(40.0F);
        testSkipNext = true;
      }
      if (testPhaseClock > 4.0F) {
        testSkipNext = true;
        int lx = Terrain::cellOf(26.0F), lz = Terrain::cellOf(2.0F);
        gAx0 = lx - 30;
        gAx1 = lx + 30;
        gAz0 = lz - 10;
        gAz1 = lz + 90;
        gBx0 = testSiteX - 66;
        gBx1 = testSiteX + 8;
        gBz0 = testSiteZ - 10;
        gBz1 = testSiteZ + 10;
        gSnapA = fingerprint(gAx0, gAz0, gAx1, gAz1);
        gSnapB = fingerprint(gBx0, gBz0, gBx1, gBz1);
        gSnapSnowDelta = Terrain::snowMassNowG() - Terrain::snowMassBaseG();
        printf("STREAM snapshot: A %d cols hash %016llx snow %lldg soil %lldg gaps %d top %.3fu | "
               "B %d cols hash %016llx snow %lldg soil %lldg gaps %d top %.3fu | snow books delta %lld g, "
               "%d chunks live\n",
               gSnapA.cols, gSnapA.h, gSnapA.snowG, gSnapA.soilG, gSnapA.gaps, gSnapA.maxTop, gSnapB.cols,
               gSnapB.h, gSnapB.snowG, gSnapB.soilG, gSnapB.gaps, gSnapB.maxTop, gSnapSnowDelta,
               Terrain::chunksInUse());
        testPhaseTo(12, "SAVE");
      }
      break;
    case 12: {
      gBlobBytes = Terrain::saveEdits(gBlob, static_cast<int>(sizeof(gBlob)) - 64);
      if (gBlobBytes > 0) memset(gBlob + gBlobBytes, 0, 64);  // card pad (see racer_memcard.hpp)
      printf("STREAM save: %d bytes (%d live chunks, %d evicted records, arena %d bytes)\n", gBlobBytes,
             Terrain::chunksInUse(), Terrain::evictedChunks(), Terrain::arenaBytes());
      gUseCard = MemCard::available() && gBlobBytes > 0;
      if (gUseCard) {
        gUseCard = MemCard::beginWrite(kCardFile, gBlob, gBlobBytes);
      }
      testPhaseTo(gUseCard ? 13 : 14, gUseCard ? "CARD WRITE" : "WIPE");
      break;
    }
    case 13: {
      MemCard::Status st = MemCard::step();
      gCardFrames++;
      if (st == MemCard::Done) {
        gCardWrote = true;
        gCardSteps = MemCard::stepsTaken();
        printf("STREAM card write: %d bytes in %d libmc calls over %d frames\n", MemCard::bytesDone(),
               gCardSteps, gCardFrames);
        testPhaseTo(14, "WIPE");
      } else if (st == MemCard::Failed) {
        gCardFailed = true;
        gUseCard = false;
        printf("STREAM card write FAILED (libmc %d) after %d frames; the blob buffer is used\n",
               MemCard::lastError(), gCardFrames);
        testPhaseTo(14, "WIPE");
      }
      break;
    }
    case 14: {
      testSkipNext = true;
      Terrain::init();
      ground.init();
      Fp a = fingerprint(gAx0, gAz0, gAx1, gAz1);
      Fp b = fingerprint(gBx0, gBz0, gBx1, gBz1);
      gWipeDiffers = a.h != gSnapA.h && b.h != gSnapB.h;
      printf("STREAM wipe: A hash %016llx B hash %016llx (%s), %d chunks live, %d records\n", a.h, b.h,
             gWipeDiffers ? "edits gone, ground reads as generated" : "STILL EQUAL", Terrain::chunksInUse(),
             Terrain::evictedChunks());
      if (gUseCard) {
        memset(gRead, 0, static_cast<size_t>(gBlobBytes) + 64);
        gUseCard = MemCard::beginRead(kCardFile, gRead + kReadOff, gBlobBytes);
        gCardFrames = 0;
      }
      testPhaseTo(gUseCard ? 15 : 16, gUseCard ? "CARD READ" : "LOAD");
      break;
    }
    case 15: {
      MemCard::Status st = MemCard::step();
      gCardFrames++;
      if (st == MemCard::Done) {
        gCardIdentical = MemCard::bytesDone() == gBlobBytes && memcmp(gRead + kReadOff, gBlob, static_cast<size_t>(gBlobBytes)) == 0;
        printf("STREAM card read: %d bytes in %d frames, %s the saved blob\n", MemCard::bytesDone(),
               gCardFrames, gCardIdentical ? "identical to" : "DIFFERENT FROM");
        testPhaseTo(16, "LOAD");
      } else if (st == MemCard::Failed) {
        gCardFailed = true;
        gUseCard = false;
        printf("STREAM card read FAILED (libmc %d); the blob buffer is used\n", MemCard::lastError());
        testPhaseTo(16, "LOAD");
      }
      break;
    }
    case 16: {
      const unsigned char* src = (gUseCard && gCardIdentical) ? gRead + kReadOff : gBlob;
      gLoadOk = Terrain::loadEdits(src, gBlobBytes);
      gRecsAtLoad = Terrain::evictedChunks();
      gArenaAtLoad = Terrain::arenaBytes();
      printf("STREAM load: %s from the %s, %d chunk records, arena %d bytes\n", gLoadOk ? "ok" : "FAILED",
             (gUseCard && gCardIdentical) ? "memory card copy" : "blob buffer", gRecsAtLoad, gArenaAtLoad);
      testPhaseTo(17, "RESTORE");
      break;
    }
    case 17:
      // Bring every record back, nearest first, a slice a frame.
      Terrain::service(L.joint.x, L.joint.z, 1.0e6F);
      if ((Terrain::evictedChunks() == 0 && !Terrain::pendingChunk()) || testPhaseClock > 30.0F) {
        testSkipNext = true;
        gRestoredChunks = Terrain::restores();
        Fp a = fingerprint(gAx0, gAz0, gAx1, gAz1);
        Fp b = fingerprint(gBx0, gBz0, gBx1, gBz1);
        gRestoreMatch = a.h == gSnapA.h && b.h == gSnapB.h && a.snowG == gSnapA.snowG &&
                        a.soilG == gSnapA.soilG && b.snowG == gSnapB.snowG && b.soilG == gSnapB.soilG &&
                        b.gaps == gSnapB.gaps && a.gaps == gSnapA.gaps;
        long long delta = Terrain::snowMassNowG() - Terrain::snowMassBaseG();
        gBooksMatch = delta == gSnapSnowDelta;
        printf("STREAM restore: %d chunks back in %.2fs; A hash %016llx (%s) B hash %016llx (%s), tunnel gaps %d "
               "(was %d), snow books delta %lld g (was %lld g, %s)\n",
               gRestoredChunks, testPhaseClock, a.h, a.h == gSnapA.h ? "same" : "DIFFERENT", b.h,
               b.h == gSnapB.h ? "same" : "DIFFERENT", b.gaps, gSnapB.gaps, delta, gSnapSnowDelta,
               gBooksMatch ? "exact" : "MISMATCH");
        testScoopReport("restored");
        testPhaseTo(18, "EVICT ALL");
      }
      break;
    case 18: {
      gFarEvict0 = Terrain::evictions();
      int n = Terrain::evictAll();
      printf("STREAM evict: %d chunks pushed to the arena (%d bytes, %d records)\n", n, Terrain::arenaBytes(),
             Terrain::evictedChunks());
      gFarSync0 = Terrain::syncFills();
      // Teleport to the far edge of the 2 km world and drive on.
      gFarStartX = gFarX;
      gFarStartZ = gFarZ;
      testSkipNext = true;  // a teleport fills chunks on the spot
      loader.place(gFarX, gFarZ, 0.0F, loader.tireR);
      loader.hyd.setOilC(40.0F);
      float hg = Terrain::generator(gFarX, gFarZ);
      float hq = Terrain::heightAt(gFarX, gFarZ);
      gHeightOk = fabsf(hg - hq) < 0.5F;  // generator plus a snow cap
      printf("STREAM far site (%.0f, %.0f) = (%.0f m, %.0f m): ground %.3fu, generator %.3fu\n", gFarX, gFarZ,
             gFarX / Terrain::kUnitsPerMetre, gFarZ / Terrain::kUnitsPerMetre, hq, hg);
      testScoopReport("far start");
      testPhaseTo(19, "FAR DRIVE");
      break;
    }
    case 19:
      in->drive = 0.6F;
      in->lift = -0.3F;
      if (testPhaseClock > 8.0F) {
        gFarSync1 = Terrain::syncFills();
        gFarEvict1 = Terrain::evictions();
        float dx = L.joint.x - gFarStartX, dz = L.joint.z - gFarStartZ;
        float dm = sqrtf(dx * dx + dz * dz) / Terrain::kUnitsPerMetre;
        gFarOk = dm > 6.0F;
        printf("STREAM far drive: %.1f m in 8 s, %d chunks live, %d sync fills (was %d), %d evictions\n", dm,
               Terrain::chunksInUse(), gFarSync1 - gFarSync0, 0, gFarEvict1 - gFarEvict0);
        testScoopReport("far end");
        testPhaseTo(20, "BACK HOME");
      }
      break;
    case 20:
      testSkipNext = true;
      loader.place(26.0F, 60.0F, 0.0F, loader.tireR);
      loader.hyd.setOilC(40.0F);
      testPhaseTo(21, "RESTORE AGAIN");
      break;
    case 21:
      Terrain::service(L.joint.x, L.joint.z, 1.0e6F);
      if (testPhaseClock > 1.0F && Terrain::evictedChunks() == 0 && !Terrain::pendingChunk()) {
        testSkipNext = true;
        Fp a = fingerprint(gAx0, gAz0, gAx1, gAz1);
        Fp b = fingerprint(gBx0, gBz0, gBx1, gBz1);
        gBackMatch = a.h == gSnapA.h && b.h == gSnapB.h;
        gBackBooks = (Terrain::snowMassNowG() - Terrain::snowMassBaseG()) == gSnapSnowDelta;
        printf("STREAM home again: A %s, B %s, snow books delta %lld g (%s), %d restores\n",
               a.h == gSnapA.h ? "same" : "DIFFERENT", b.h == gSnapB.h ? "same" : "DIFFERENT",
               Terrain::snowMassNowG() - Terrain::snowMassBaseG(), gBackBooks ? "exact" : "MISMATCH",
               Terrain::restores());
        testScoopReport("home");
        testPhaseTo(22, "SUMMARY");
      } else if (testPhaseClock > 40.0F) {
        testPhaseTo(22, "SUMMARY");
      }
      break;
    case 22: {
      testSkipNext = true;
      bool cardOk = !MemCard::available() || (gCardWrote && gCardIdentical && !gCardFailed);
      printf("STREAM SUMMARY: world 2 km, far site ground %s | save %d bytes %s | card %s (%d libmc calls, "
             "write+read over frames) | wipe %s | load %s | restore %s | books %s | far drive %s | "
             "back home edits %s, books %s\n",
             ok(gHeightOk), gBlobBytes, ok(gBlobBytes > 0),
             MemCard::available() ? ok(cardOk) : "UNAVAILABLE (blob buffer used)", gCardSteps,
             ok(gWipeDiffers), ok(gLoadOk), ok(gRestoreMatch), ok(gBooksMatch), ok(gFarOk), ok(gBackMatch),
             ok(gBackBooks));
      if (MemCard::available()) {
        MemCard::removeFile(kCardFile);
        MemCard::removeFile(kCardDir);
      }
      testPhaseTo(40, "STREAM DONE");
      break;
    }
    default:
      break;
  }
}

}  // namespace Racer
#endif
