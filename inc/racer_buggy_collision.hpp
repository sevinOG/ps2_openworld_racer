#pragma once

// Cheap solid collision for the off-road buggy. Shapes are spheres, upright
// capsules and yawed boxes, stored in a fixed spatial hash (no heap).
// The physics lead fills a Body, calls resolve(), and writes the result
// back into the vehicle state.

namespace Racer {
namespace BuggyHit {

enum Kind { Sphere = 0, Capsule = 1, Box = 2 };

enum Tag {
  TagWorld = 0,
  TagTree = 1,
  TagRock = 2,
  TagBuilding = 3,
  TagMachine = 4,
  TagBench = 5,
  TagCrate = 6,
  TagDepot = 7
};

// Buggy as a horizontal capsule along heading (sin yaw, cos yaw).
struct Body {
  float x, y, z;
  float vx, vy, vz;
  float yaw;
  float yawRate;
  float halfLen;  // half-length of the capsule spine
  float radius;   // capsule radius (half-width)
  float halfH;    // extra vertical half-extent around y
};

struct Contact {
  int id;
  unsigned char tag;
  float nx, ny, nz;  // from the solid toward the buggy
  float depth;
  float speed;  // closing speed, positive into the solid
};

// Yard solids, landmark cabins, poles, rails, the beacon, and the nearby
// pine/boulder set. The 4 km prop field is culled to nearby instances, so
// this cap stays well above one frame's registrations.
static const int kMaxColliders = 320;
static const int kMaxContacts = 8;

void reset();
int addSphere(float x, float y, float z, float radius, unsigned char tag,
              float bounce);
int addCapsule(float x, float y, float z, float radius, float halfH,
               unsigned char tag, float bounce);
int addBox(float x, float y, float z, float yaw, float hx, float hy, float hz,
           unsigned char tag, float bounce);
void rebuild();

// Push the body out of solids and apply bounce, speed loss and spin.
// Returns the number of contacts resolved this call.
int resolve(Body* body, float dt);

int lastContacts();
const Contact* lastContact(int i);
// Colliders registered since the last reset(). For the autodrive log.
int count();

}  // namespace BuggyHit
}  // namespace Racer
