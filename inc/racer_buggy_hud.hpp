#pragma once

// Tiny driving HUD for the buggy. The physics lead fills Reading later;
// until then fillFromSpeed() derives the values from the current car.

namespace Racer {
namespace BuggyHud {

struct Reading {
  float speedKmh;  // signed, reverse is negative
  float rpm;       // 0 idle .. 1 redline
  int gear;        // -1 reverse, 0 neutral, 1..4 forward
};

void set(const Reading& r);
const Reading& get();
void fillFromSpeed(float speedUnitsPerSec);
void setVisible(bool on);
void draw();

}  // namespace BuggyHud
}  // namespace Racer
