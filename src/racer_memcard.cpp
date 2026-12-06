#include "racer_memcard.hpp"

#include <kernel.h>
#include <libmc.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <stdio.h>
#include <string.h>

extern unsigned char mcman_irx[];
extern unsigned int size_mcman_irx;
extern unsigned char mcserv_irx[];
extern unsigned int size_mcserv_irx;

namespace Racer {
namespace MemCard {

namespace {
constexpr int kPort = 0;
constexpr int kSlot = 0;
constexpr int kOpenRead = 0x0001;
constexpr int kOpenWrite = 0x0002 | 0x0200 | 0x0400;  // WRONLY | CREAT | TRUNC

bool gInited = false;
bool gAvail = false;
bool gUnformatted = false;

enum Phase { PInfo, PMkdir, POpen, PXfer, PClose, PDone };
Phase gPhase = PDone;
Status gStatus = Idle;
bool gWrite = false;
bool gIssued = false;  // a libmc call is in flight; poll with mcSync(NOWAIT)
char gPath[64];
unsigned char* gBuf = nullptr;
const unsigned char* gSrc = nullptr;
int gTotal = 0;  // padded to 64 bytes
int gReq = 0;    // bytes the caller asked for
int gDone = 0;
int gFd = -1;
int gSteps = 0;
int gErr = 0;
int gChunk = 0;

// Poll the call in flight. 1 when it has finished (result in *res).
bool finished(int* res) {
  int cmd = 0;
  int r = mcSync(MC_NOWAIT, &cmd, res);
  return r != 0;  // 0 still running; -1 nothing pending (finished); else done
}

void fail(int err) {
  gErr = err;
  gStatus = Failed;
  gPhase = PDone;
  gIssued = false;
  if (gFd >= 0) {
    mcClose(gFd);
    int c, r;
    mcSync(MC_WAIT, &c, &r);
    gFd = -1;
  }
}
}  // namespace

bool init() {
  if (gInited) return gAvail;
  gInited = true;
  int ret = 0;
  int id = SifExecModuleBuffer(mcman_irx, size_mcman_irx, 0, nullptr, &ret);
  if (id < 0 || ret < 0) {
    printf("MEMCARD mcman load failed (%d, %d)\n", id, ret);
    return false;
  }
  id = SifExecModuleBuffer(mcserv_irx, size_mcserv_irx, 0, nullptr, &ret);
  if (id < 0 || ret < 0) {
    printf("MEMCARD mcserv load failed (%d, %d)\n", id, ret);
    return false;
  }
  if (mcInit(MC_TYPE_XMC) < 0) {
    printf("MEMCARD mcInit failed\n");
    return false;
  }
  static int type, freeKb, format;
  int cmd = 0, res = 0;
  mcGetInfo(kPort, kSlot, &type, &freeKb, &format);
  mcSync(MC_WAIT, &cmd, &res);
  printf("MEMCARD slot 1: result %d (0/-1 formatted, -2 unformatted)\n", res);
  (void)type; (void)freeKb; (void)format;
  // 0 same card, -1 new card: both usable. Anything lower is no card / bad.
  gUnformatted = res == -2;
  // Only the result is trusted: 0 same formatted card, -1 a new formatted
  // card, -2 an unformatted one, lower is no card. (The out values of
  // mcGetInfo are not reliable across the sync on this IOP stack.)
  gAvail = res >= -1;
  return gAvail;
}

bool unformatted() { return gUnformatted; }

bool formatCard() {
  if (!gInited || gAvail || !gUnformatted) return gAvail;
  int cmd = 0, res = 0;
  mcFormat(kPort, kSlot);
  mcSync(MC_WAIT, &cmd, &res);
  printf("MEMCARD format: result %d\n", res);
  static int type, freeKb, format;
  mcGetInfo(kPort, kSlot, &type, &freeKb, &format);
  mcSync(MC_WAIT, &cmd, &res);
  printf("MEMCARD after format: result %d\n", res);
  (void)type; (void)freeKb; (void)format;
  gUnformatted = res == -2;
  gAvail = res >= -1;
  return gAvail;
}

bool available() { return gAvail; }

static bool begin(const char* path, bool write, int total) {
  if (!gAvail || gStatus == Busy) return false;
  strncpy(gPath, path, sizeof(gPath) - 1);
  gPath[sizeof(gPath) - 1] = 0;
  gWrite = write;
  gReq = total;
  gTotal = (total + 63) & ~63;
  gDone = 0;
  gFd = -1;
  gSteps = 0;
  gErr = 0;
  gIssued = false;
  gChunk = 0;
  gStatus = Busy;
  gPhase = PInfo;
  return true;
}

bool beginWrite(const char* path, const void* data, int bytes) {
  if (!data || bytes <= 0) return false;
  gSrc = static_cast<const unsigned char*>(data);
  return begin(path, true, bytes);
}

bool beginRead(const char* path, void* dst, int cap) {
  if (!dst || cap <= 0) return false;
  gBuf = static_cast<unsigned char*>(dst);
  return begin(path, false, cap);
}

Status step() {
  if (gStatus != Busy) return gStatus;
  int res = 0;
  if (gIssued) {
    if (!finished(&res)) return Busy;
    gIssued = false;
  } else {
    res = 0;
  }
  switch (gPhase) {
    case PInfo:
      if (!gIssued && gSteps == 0) {
        // libmc stores these pointers and writes through them from the RPC
        // end callback, so they must outlive this call (not stack).
        static int t, f, fm;
        mcGetInfo(kPort, kSlot, &t, &f, &fm);
        gIssued = true;
        gSteps++;
        return Busy;
      }
      if (res < -1) return (fail(res), gStatus);
      if (gWrite) {
        // The save directory; -4 (exists) is fine.
        char dir[64];
        strncpy(dir, gPath, sizeof(dir) - 1);
        dir[sizeof(dir) - 1] = 0;
        char* slash = strrchr(dir, '/');
        if (slash && slash != dir) {
          *slash = 0;
          mcMkDir(kPort, kSlot, dir);
          gIssued = true;
          gSteps++;
          gPhase = PMkdir;
          return Busy;
        }
      }
      gPhase = PMkdir;
      res = 0;
      // fall through to open
    case PMkdir:
      mcOpen(kPort, kSlot, gPath, gWrite ? kOpenWrite : kOpenRead);
      gIssued = true;
      gSteps++;
      gPhase = POpen;
      return Busy;
    case POpen:
      if (res < 0) return (fail(res), gStatus);
      gFd = res;
      gPhase = PXfer;
      gChunk = 0;
      // fall through: first transfer call this same step
    case PXfer: {
      if (gChunk > 0) {
        if (res < 0 || res != gChunk) return (fail(res < 0 ? res : -1000), gStatus);
        gDone += res;
        if (!gWrite && res < gChunk) gTotal = gDone;  // short read: end of file
      }
      int left = gTotal - gDone;
      if (left <= 0) {
        mcClose(gFd);
        gIssued = true;
        gSteps++;
        gPhase = PClose;
        return Busy;
      }
      // Never leave a final slice of 64 bytes or less: the SDK mcserv sends back
      // a bad fix-up block for such a read (libmc then stores through a garbage
      // pointer), so the tail is folded into the previous slice instead.
      gChunk = left <= kSlice + 64 ? left : kSlice;
      if (gWrite) {
        mcWrite(gFd, gSrc + gDone, gChunk);
      } else {
        mcRead(gFd, gBuf + gDone, gChunk);
      }
      gIssued = true;
      gSteps++;
      return Busy;
    }
    case PClose:
      gFd = -1;
      if (res < 0) return (fail(res), gStatus);
      gPhase = PDone;
      gStatus = Done;
      return Done;
    case PDone:
      break;
  }
  return gStatus;
}

Status status() { return gStatus; }
int bytesDone() { return gDone < gReq ? gDone : gReq; }
int stepsTaken() { return gSteps; }
int lastError() { return gErr; }

bool removeFile(const char* path) {
  if (!gAvail) return false;
  int cmd = 0, res = 0;
  mcDelete(kPort, kSlot, path);
  mcSync(MC_WAIT, &cmd, &res);
  return res >= 0;
}

}  // namespace MemCard
}  // namespace Racer
