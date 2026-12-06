#pragma once
// Plan M13d: optional sandbox challenges. A challenge is a marked rectangle
// on the ground, a goal and a clock; it is scored straight from the terrain
// books (the snow grams stored in the cells inside the rectangle), so it
// works with any machine and cannot be gamed without moving real mass:
//  - Stockpile: put at least `targetG` more grams of snow inside the pad
//    than there were when the clock started;
//  - Clear lane: leave no more than `frac` of the starting snow inside the lane.
// The scan runs a few hundred cells a frame (one full pass is a few
// seconds), so scoring costs almost nothing. Medals by time used.

namespace Racer {

class Challenge {
 public:
  enum Kind { Stockpile = 0, ClearLane = 1 };
  enum State { Idle = 0, Running = 1, Won = 2, Failed = 3 };

  // Rectangle: centre (world units), heading yaw (forward = sin, cos), half
  // extents in metres along (halfF) and across (halfR) the heading.
  void setup(Kind k, float cx, float cz, float yaw, float halfF, float halfR, float limitS, long long targetG,
             float frac);
  void begin();                // arm: the first scan pass (a few frames) fixes the starting snow, then the clock starts
  void update(float dt);       // scan, check the goal and the clock
  long long measureNowG() const;  // a synchronous full pass (tests, begin)
  bool inside(float wx, float wz) const;
  void corner(int i, float* wx, float* wz) const;  // the four corners, world units
  int medal() const;           // 0 none, 1 bronze, 2 silver, 3 gold (only when Won)
  const char* name() const { return kind == Stockpile ? "STOCKPILE" : "CLEAR LANE"; }

  Kind kind = Stockpile;
  State state = Idle;
  float cx = 0.0F, cz = 0.0F, yaw = 0.0F, halfF = 1.0F, halfR = 1.0F;
  float limit = 120.0F, clock = 0.0F, doneAt = 0.0F;
  long long targetG = 0;
  float frac = 0.5F;
  long long baseG = 0, nowG = 0;  // snow grams inside at the start / at the last finished scan
  bool arming = false;            // waiting for the first pass
  int passes = 0;                 // finished scans since begin (the arming pass counts)
  int scanned = 0;                // cells visited, last frame
  float progress() const;         // 0..1 toward the goal

 private:
  int ix0 = 0, iz0 = 0, nx = 0, nz = 0;  // bounding cells
  int cursor = 0;
  long long acc = 0;
  void bounds();
};

}  // namespace Racer
