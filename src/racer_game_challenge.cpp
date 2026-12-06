// Sandbox challenges (plan M13d): game glue. See racer_challenge.hpp.
#include <stdio.h>

#include "racer_game.hpp"
#include "racer_terrain.hpp"

using namespace Tyra;

namespace Racer {

namespace {
constexpr float kChU = Terrain::kUnitsPerMetre;
}

// The pad / lane is laid out ahead of the machine's pose when the clock
// starts: the stockpile pad is 3.2 x 2.8 m centred 6.2 m ahead (a 120 s
// clock, 200 kg of snow more than it holds now); the lane is 1.6 m wide
// and 10 m long starting 4 m ahead (180 s, at most 35% of its snow left).
void RacerGame::challengeStart(Challenge::Kind k, float x, float z, float yaw) {
  float fx = sinf(yaw), fz = cosf(yaw);
  if (k == Challenge::Stockpile) {
    float d = 6.2F * kChU;
    challenge.setup(k, x + fx * d, z + fz * d, yaw, 1.6F, 1.4F, 120.0F, 200000, 0.0F);
  } else {
    float d = 9.0F * kChU;
    challenge.setup(k, x + fx * d, z + fz * d, yaw, 5.0F, 0.8F, 180.0F, 0, 0.35F);
  }
  Terrain::setSimCenter(x, z);
  challenge.begin();
  challengeSay = 0.0F;
  char buf[32];
  snprintf(buf, sizeof(buf), "%s: GO", challenge.name());
  say(buf);
}

void RacerGame::challengeKey(float x, float z, float yaw) {
  if (challenge.state == Challenge::Idle || challenge.state == Challenge::Won || challenge.state == Challenge::Failed) {
    if (challenge.state == Challenge::Idle || challenge.kind == Challenge::ClearLane) {
      // Idle starts the stockpile; after a finished lane, switch off.
      if (challenge.state != Challenge::Idle) {
        challenge.state = Challenge::Idle;
        say("CHALLENGE OFF");
        return;
      }
      challengeStart(Challenge::Stockpile, x, z, yaw);
      return;
    }
    challengeStart(Challenge::ClearLane, x, z, yaw);
    return;
  }
  // Running: next one.
  if (challenge.kind == Challenge::Stockpile) {
    challengeStart(Challenge::ClearLane, x, z, yaw);
  } else {
    challenge.state = Challenge::Idle;
    say("CHALLENGE OFF");
  }
}

void RacerGame::challengeUpdate(float dt) {
  Challenge::State before = challenge.state;
  challenge.update(dt);
  if (before == Challenge::Running) {
    char buf[32];
    if (challenge.state == Challenge::Won) {
      static const char* const kMedal[4] = {"", "BRONZE", "SILVER", "GOLD"};
      snprintf(buf, sizeof(buf), "%s %.0fs", kMedal[challenge.medal()], challenge.doneAt);
      say(buf);
#ifdef RACER_LOADER_TEST
      printf("CHALLENGE %s WON in %.1f s (limit %.0f s) medal %d: base %lld g now %lld g target %lld g frac %.2f\n",
             challenge.name(), challenge.doneAt, challenge.limit, challenge.medal(), challenge.baseG, challenge.nowG,
             challenge.targetG, challenge.frac);
#endif
    } else if (challenge.state == Challenge::Failed) {
      say("TIME UP");
#ifdef RACER_LOADER_TEST
      printf("CHALLENGE %s FAILED at %.1f s: base %lld g now %lld g\n", challenge.name(), challenge.doneAt,
             challenge.baseG, challenge.nowG);
#endif
    } else {
      challengeSay -= dt;
      if (challengeSay <= 0.0F) {
        challengeSay = 2.0F;
        snprintf(buf, sizeof(buf), "%s %d%% %.0fs", challenge.name(), static_cast<int>(challenge.progress() * 100.0F),
                 challenge.limit - challenge.clock);
        say(buf);
      }
    }
  }
}

void RacerGame::drawChallenge() {
  if (challenge.state == Challenge::Idle) return;
  Color c = challenge.state == Challenge::Running ? Color(255.0F, 220.0F, 40.0F)
            : challenge.state == Challenge::Won   ? Color(60.0F, 255.0F, 90.0F)
                                                  : Color(255.0F, 70.0F, 60.0F);
  const int segs = 10;
  for (int e = 0; e < 4; e++) {
    float ax, az, bx, bz;
    challenge.corner(e, &ax, &az);
    challenge.corner((e + 1) & 3, &bx, &bz);
    Vec4 prev(ax, Terrain::heightAt(ax, az) + 0.12F, az);
    for (int i = 1; i <= segs; i++) {
      float t = static_cast<float>(i) / static_cast<float>(segs);
      float x = ax + (bx - ax) * t, z = az + (bz - az) * t;
      Vec4 cur(x, Terrain::heightAt(x, z) + 0.12F, z);
      line(prev, cur, c);
      prev = cur;
    }
  }
}

}  // namespace Racer
