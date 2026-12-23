#include "racer_buggy_collision.hpp"

#include <math.h>

namespace Racer {
namespace BuggyHit {

namespace {

// Spatial hash stays a hash, so a 4 km x 4 km world (half-extent 2000 m)
// does not need a dense grid. 10-unit cells keep cabin and rail queries
// local; extra buckets and links cover more solids spread across that map.
constexpr float kCell = 10.0F;
constexpr int kBuckets = 256;
constexpr int kMaxLinks = 4096;
constexpr float kSkin = 0.02F;
constexpr float kInertia = 4.2F;
constexpr float kMinBounceSpeed = 1.4F;

struct Collider {
  unsigned char kind;
  unsigned char tag;
  float bounce;
  float x, y, z;
  float yaw;
  float hx, hy, hz;  // sphere: hx=r; capsule: hx=r, hy=halfH; box: halves
  float minx, minz, maxx, maxz;
};

struct Link {
  short next;
  short id;
};

static_assert(kMaxColliders >= 160, "yard, landmarks, and 32 props must fit");
static_assert(kMaxLinks >= kMaxColliders, "hash needs at least one link per collider");
Collider gItems[kMaxColliders];
int gCount = 0;
short gHead[kBuckets];
Link gLinks[kMaxLinks];
int gLinkN = 0;
unsigned char gStamp[kMaxColliders];
unsigned char gStampGen = 1;
Contact gHits[kMaxContacts];
int gHitN = 0;
int gBuilt = 0;

float clampf(float v, float a, float b) {
  if (v < a) return a;
  if (v > b) return b;
  return v;
}

int bucketOf(int ix, int iz) {
  unsigned int h = static_cast<unsigned int>(ix) * 73856093u ^
                   static_cast<unsigned int>(iz) * 19349663u;
  return static_cast<int>(h & (kBuckets - 1));
}

int cellOf(float v) {
  float f = v / kCell;
  int i = static_cast<int>(f);
  if (static_cast<float>(i) > f) i--;
  return i;
}

void boundsOf(Collider* c) {
  float r = c->hx;
  if (c->kind == Sphere) {
    c->minx = c->x - r;
    c->maxx = c->x + r;
    c->minz = c->z - r;
    c->maxz = c->z + r;
    return;
  }
  if (c->kind == Capsule) {
    c->minx = c->x - r;
    c->maxx = c->x + r;
    c->minz = c->z - r;
    c->maxz = c->z + r;
    return;
  }
  float cs = cosf(c->yaw);
  float sn = sinf(c->yaw);
  float ex = fabsf(cs) * c->hx + fabsf(sn) * c->hz;
  float ez = fabsf(sn) * c->hx + fabsf(cs) * c->hz;
  c->minx = c->x - ex;
  c->maxx = c->x + ex;
  c->minz = c->z - ez;
  c->maxz = c->z + ez;
}

void insertLinks(int id) {
  const Collider& c = gItems[id];
  int x0 = cellOf(c.minx);
  int x1 = cellOf(c.maxx);
  int z0 = cellOf(c.minz);
  int z1 = cellOf(c.maxz);
  for (int iz = z0; iz <= z1; iz++) {
    for (int ix = x0; ix <= x1; ix++) {
      if (gLinkN >= kMaxLinks) return;
      int b = bucketOf(ix, iz);
      gLinks[gLinkN].id = static_cast<short>(id);
      gLinks[gLinkN].next = gHead[b];
      gHead[b] = static_cast<short>(gLinkN);
      gLinkN++;
    }
  }
}

void closestOnSeg(float ax, float ay, float az, float bx, float by, float bz,
                  float px, float py, float pz, float* qx, float* qy,
                  float* qz) {
  float dx = bx - ax, dy = by - ay, dz = bz - az;
  float len2 = dx * dx + dy * dy + dz * dz;
  float t = 0.0F;
  if (len2 > 1.0e-8F) {
    t = ((px - ax) * dx + (py - ay) * dy + (pz - az) * dz) / len2;
    t = clampf(t, 0.0F, 1.0F);
  }
  *qx = ax + dx * t;
  *qy = ay + dy * t;
  *qz = az + dz * t;
}

// Closest points between segments AB and CD.
void closestSegSeg(float ax, float ay, float az, float bx, float by, float bz,
                   float cx, float cy, float cz, float dx, float dy, float dz,
                   float* pax, float* pay, float* paz, float* pbx, float* pby,
                   float* pbz) {
  float ux = bx - ax, uy = by - ay, uz = bz - az;
  float vx = dx - cx, vy = dy - cy, vz = dz - cz;
  float wx = ax - cx, wy = ay - cy, wz = az - cz;
  float a = ux * ux + uy * uy + uz * uz;
  float b = ux * vx + uy * vy + uz * vz;
  float c = vx * vx + vy * vy + vz * vz;
  float d = ux * wx + uy * wy + uz * wz;
  float e = vx * wx + vy * wy + vz * wz;
  float D = a * c - b * b;
  float sN, sD = D, tN, tD = D;
  if (D < 1.0e-8F) {
    sN = 0.0F;
    sD = 1.0F;
    tN = e;
    tD = c;
  } else {
    sN = b * e - c * d;
    tN = a * e - b * d;
    if (sN < 0.0F) {
      sN = 0.0F;
      tN = e;
      tD = c;
    } else if (sN > sD) {
      sN = sD;
      tN = e + b;
      tD = c;
    }
  }
  if (tN < 0.0F) {
    tN = 0.0F;
    if (-d < 0.0F) {
      sN = 0.0F;
    } else if (-d > a) {
      sN = sD;
    } else {
      sN = -d;
      sD = a;
    }
  } else if (tN > tD) {
    tN = tD;
    if (-d + b < 0.0F) {
      sN = 0.0F;
    } else if (-d + b > a) {
      sN = sD;
    } else {
      sN = -d + b;
      sD = a;
    }
  }
  float sc = (fabsf(sD) < 1.0e-8F || fabsf(sN) < 1.0e-8F) ? 0.0F : sN / sD;
  float tc = (fabsf(tD) < 1.0e-8F || fabsf(tN) < 1.0e-8F) ? 0.0F : tN / tD;
  *pax = ax + ux * sc;
  *pay = ay + uy * sc;
  *paz = az + uz * sc;
  *pbx = cx + vx * tc;
  *pby = cy + vy * tc;
  *pbz = cz + vz * tc;
}

void worldToLocal(const Collider& c, float wx, float wy, float wz, float* lx,
                  float* ly, float* lz) {
  float cs = cosf(c.yaw);
  float sn = sinf(c.yaw);
  float dx = wx - c.x;
  float dz = wz - c.z;
  *lx = dx * cs - dz * sn;
  *ly = wy - c.y;
  *lz = dx * sn + dz * cs;
}

void localToWorldN(const Collider& c, float nx, float ny, float nz, float* wx,
                   float* wy, float* wz) {
  float cs = cosf(c.yaw);
  float sn = sinf(c.yaw);
  *wx = nx * cs + nz * sn;
  *wy = ny;
  *wz = -nx * sn + nz * cs;
}

int overlapY(float ay0, float ay1, float by0, float by1) {
  return ay0 <= by1 && by0 <= ay1;
}

int testSphere(const Body& b, float sax, float say, float saz, float sbx,
               float sby, float sbz, const Collider& c, float* nx, float* ny,
               float* nz, float* depth, float* px, float* py, float* pz) {
  float qx, qy, qz;
  closestOnSeg(sax, say, saz, sbx, sby, sbz, c.x, c.y, c.z, &qx, &qy, &qz);
  float dx = qx - c.x, dy = qy - c.y, dz = qz - c.z;
  float d2 = dx * dx + dy * dy + dz * dz;
  float rad = b.radius + c.hx;
  if (d2 >= rad * rad) return 0;
  float d = sqrtf(d2);
  if (d < 1.0e-5F) {
    // Spine through the sphere centre: separate by the full radius sum.
    dx = b.x - c.x;
    dy = b.y - c.y;
    dz = b.z - c.z;
    d2 = dx * dx + dy * dy + dz * dz;
    d = sqrtf(d2);
    if (d < 1.0e-5F) {
      dx = 1.0F;
      dy = 0.0F;
      dz = 0.0F;
      d = 1.0F;
    }
    float inv = 1.0F / d;
    *nx = dx * inv;
    *ny = dy * inv;
    *nz = dz * inv;
    *depth = rad;
    *px = c.x;
    *py = c.y;
    *pz = c.z;
    return 1;
  }
  float inv = 1.0F / d;
  *nx = dx * inv;
  *ny = dy * inv;
  *nz = dz * inv;
  *depth = rad - d;
  *px = c.x + (*nx) * c.hx;
  *py = c.y + (*ny) * c.hx;
  *pz = c.z + (*nz) * c.hx;
  return 1;
}

int testCapsule(const Body& b, float sax, float say, float saz, float sbx,
                float sby, float sbz, const Collider& c, float* nx, float* ny,
                float* nz, float* depth, float* px, float* py, float* pz) {
  float cy0 = c.y - c.hy;
  float cy1 = c.y + c.hy;
  float pax, pay, paz, pbx, pby, pbz;
  closestSegSeg(sax, say, saz, sbx, sby, sbz, c.x, cy0, c.z, c.x, cy1, c.z,
                &pax, &pay, &paz, &pbx, &pby, &pbz);
  float dx = pax - pbx, dy = pay - pby, dz = paz - pbz;
  float d2 = dx * dx + dy * dy + dz * dz;
  float rad = b.radius + c.hx;
  if (d2 >= rad * rad) return 0;
  float d = sqrtf(d2);
  if (d < 1.0e-5F) {
    dx = b.x - c.x;
    dz = b.z - c.z;
    dy = 0.0F;
    d2 = dx * dx + dz * dz;
    d = sqrtf(d2);
    if (d < 1.0e-5F) {
      dx = 1.0F;
      d = 1.0F;
    }
    float inv = 1.0F / d;
    *nx = dx * inv;
    *ny = 0.0F;
    *nz = dz * inv;
    *depth = rad;
    *px = pbx;
    *py = pby;
    *pz = pbz;
    return 1;
  }
  float inv = 1.0F / d;
  *nx = dx * inv;
  *ny = dy * inv;
  *nz = dz * inv;
  *depth = rad - d;
  *px = pbx;
  *py = pby;
  *pz = pbz;
  return 1;
}

int testBox(const Body& b, float sax, float say, float saz, float sbx,
            float sby, float sbz, const Collider& c, float* nx, float* ny,
            float* nz, float* depth, float* px, float* py, float* pz) {
  float lax, lay, laz, lbx, lby, lbz;
  worldToLocal(c, sax, say, saz, &lax, &lay, &laz);
  worldToLocal(c, sbx, sby, sbz, &lbx, &lby, &lbz);

  // Inflate the box by the capsule radius, then collide the spine.
  float hx = c.hx + b.radius;
  float hy = c.hy + b.radius;
  float hz = c.hz + b.radius;

  float bestD = 1.0e9F;
  float bnx = 0.0F, bny = 1.0F, bnz = 0.0F;
  float bpx = 0.0F, bpy = 0.0F, bpz = 0.0F;
  int hit = 0;

  for (int s = 0; s <= 4; s++) {
    float t = 0.25F * static_cast<float>(s);
    float lx = lax + (lbx - lax) * t;
    float ly = lay + (lby - lay) * t;
    float lz = laz + (lbz - laz) * t;
    float cx = clampf(lx, -c.hx, c.hx);
    float cy = clampf(ly, -c.hy, c.hy);
    float cz = clampf(lz, -c.hz, c.hz);
    float dx = lx - cx, dy = ly - cy, dz = lz - cz;
    float d2 = dx * dx + dy * dy + dz * dz;
    int inside = (fabsf(lx) <= c.hx && fabsf(ly) <= c.hy && fabsf(lz) <= c.hz);
    if (!inside && d2 >= b.radius * b.radius) continue;

    float nnx, nny, nnz, dep;
    if (inside || d2 < 1.0e-10F) {
      float px = hx - fabsf(lx);
      float py = hy - fabsf(ly);
      float pz = hz - fabsf(lz);
      if (px <= py && px <= pz) {
        nnx = (lx >= 0.0F) ? 1.0F : -1.0F;
        nny = 0.0F;
        nnz = 0.0F;
        dep = px;
      } else if (py <= pz) {
        nnx = 0.0F;
        nny = (ly >= 0.0F) ? 1.0F : -1.0F;
        nnz = 0.0F;
        dep = py;
      } else {
        nnx = 0.0F;
        nny = 0.0F;
        nnz = (lz >= 0.0F) ? 1.0F : -1.0F;
        dep = pz;
      }
    } else {
      float d = sqrtf(d2);
      float inv = 1.0F / d;
      nnx = dx * inv;
      nny = dy * inv;
      nnz = dz * inv;
      dep = b.radius - d;
    }
    if (dep > 0.0F && dep < bestD) {
      bestD = dep;
      bnx = nnx;
      bny = nny;
      bnz = nnz;
      bpx = cx;
      bpy = cy;
      bpz = cz;
      hit = 1;
    }
  }
  if (!hit) return 0;
  localToWorldN(c, bnx, bny, bnz, nx, ny, nz);
  *depth = bestD;
  float cs = cosf(c.yaw);
  float sn = sinf(c.yaw);
  *px = c.x + bpx * cs + bpz * sn;
  *py = c.y + bpy;
  *pz = c.z - bpx * sn + bpz * cs;
  return 1;
}

int testOne(const Body& b, float sax, float say, float saz, float sbx,
            float sby, float sbz, int id, Contact* out) {
  const Collider& c = gItems[id];
  float b0 = b.y - b.halfH - b.radius;
  float b1 = b.y + b.halfH + b.radius;
  float c0, c1;
  if (c.kind == Sphere) {
    c0 = c.y - c.hx;
    c1 = c.y + c.hx;
  } else if (c.kind == Capsule) {
    c0 = c.y - c.hy - c.hx;
    c1 = c.y + c.hy + c.hx;
  } else {
    c0 = c.y - c.hy;
    c1 = c.y + c.hy;
  }
  if (!overlapY(b0, b1, c0, c1)) return 0;

  float nx, ny, nz, depth, px, py, pz;
  int hit = 0;
  if (c.kind == Sphere) {
    hit = testSphere(b, sax, say, saz, sbx, sby, sbz, c, &nx, &ny, &nz, &depth,
                     &px, &py, &pz);
  } else if (c.kind == Capsule) {
    hit = testCapsule(b, sax, say, saz, sbx, sby, sbz, c, &nx, &ny, &nz, &depth,
                      &px, &py, &pz);
  } else {
    hit = testBox(b, sax, say, saz, sbx, sby, sbz, c, &nx, &ny, &nz, &depth, &px,
                  &py, &pz);
  }
  if (!hit || depth <= 0.0F) return 0;
  out->id = id;
  out->tag = c.tag;
  out->nx = nx;
  out->ny = ny;
  out->nz = nz;
  out->depth = depth;
  float vn = b.vx * nx + b.vy * ny + b.vz * nz;
  out->speed = vn < 0.0F ? -vn : 0.0F;
  (void)px;
  (void)py;
  (void)pz;
  return 1;
}

void gather(const Body& b, float sax, float say, float saz, float sbx,
            float sby, float sbz) {
  gHitN = 0;
  if (!gBuilt) rebuild();
  gStampGen++;
  if (gStampGen == 0) {
    for (int i = 0; i < kMaxColliders; i++) gStamp[i] = 0;
    gStampGen = 1;
  }
  float reach = b.halfLen + b.radius + 0.4F;
  float minx = b.x - reach, maxx = b.x + reach;
  float minz = b.z - reach, maxz = b.z + reach;
  int x0 = cellOf(minx), x1 = cellOf(maxx);
  int z0 = cellOf(minz), z1 = cellOf(maxz);
  for (int iz = z0; iz <= z1; iz++) {
    for (int ix = x0; ix <= x1; ix++) {
      int link = gHead[bucketOf(ix, iz)];
      while (link >= 0) {
        int id = gLinks[link].id;
        link = gLinks[link].next;
        if (id < 0 || id >= gCount) continue;
        if (gStamp[id] == gStampGen) continue;
        gStamp[id] = gStampGen;
        Contact hit;
        if (!testOne(b, sax, say, saz, sbx, sby, sbz, id, &hit)) continue;
        if (gHitN < kMaxContacts) {
          gHits[gHitN++] = hit;
        } else {
          int worst = 0;
          for (int k = 1; k < kMaxContacts; k++) {
            if (gHits[k].depth < gHits[worst].depth) worst = k;
          }
          if (hit.depth > gHits[worst].depth) gHits[worst] = hit;
        }
      }
    }
  }
}

void applyHit(Body* b, const Contact& h) {
  const Collider& c = gItems[h.id];
  float nx = h.nx, ny = h.ny, nz = h.nz;
  // Keep the chassis from being launched by a glancing floor contact.
  if (ny > 0.72F) {
    nx = 0.0F;
    ny = 0.0F;
    nz = 0.0F;
    float xz = sqrtf(h.nx * h.nx + h.nz * h.nz);
    if (xz > 1.0e-4F) {
      nx = h.nx / xz;
      nz = h.nz / xz;
    } else {
      nx = 1.0F;
    }
  } else if (ny < -0.35F) {
    ny = 0.0F;
    float xz = sqrtf(nx * nx + nz * nz);
    if (xz > 1.0e-4F) {
      nx /= xz;
      nz /= xz;
    }
  }

  b->x += nx * (h.depth + kSkin);
  b->y += ny * (h.depth + kSkin);
  b->z += nz * (h.depth + kSkin);

  float vn = b->vx * nx + b->vy * ny + b->vz * nz;
  float closing = vn < 0.0F ? -vn : 0.0F;
  float bounce = c.bounce;
  if (bounce < 0.0F) bounce = 0.0F;
  if (bounce > 0.55F) bounce = 0.55F;
  float rest = (closing > kMinBounceSpeed) ? bounce : 0.0F;
  float j = (1.0F + rest) * closing;
  if (vn < 0.0F) {
    b->vx += nx * j;
    b->vy += ny * j;
    b->vz += nz * j;
  }

  // Tangential scrape: lose a share of sliding speed.
  float vnOut = b->vx * nx + b->vy * ny + b->vz * nz;
  float vtx = b->vx - nx * vnOut;
  float vty = b->vy - ny * vnOut;
  float vtz = b->vz - nz * vnOut;
  float keep = 0.78F;
  if (c.tag == TagRock) keep = 0.70F;
  if (c.tag == TagCrate) keep = 0.84F;
  b->vx = nx * vnOut + vtx * keep;
  b->vy = ny * vnOut + vty * keep;
  b->vz = nz * vnOut + vtz * keep;

  // Extra speed loss on a hard hit so the buggy does not keep full pace.
  float hx = b->vx, hz = b->vz;
  float spd = sqrtf(hx * hx + hz * hz);
  if (closing > 3.0F && spd > 0.2F) {
    float drop = 0.10F + 0.015F * closing;
    if (drop > 0.38F) drop = 0.38F;
    b->vx *= (1.0F - drop);
    b->vz *= (1.0F - drop);
  }

  // Off-centre hit or scrape spins the chassis.
  float fx = sinf(b->yaw), fz = cosf(b->yaw);
  float sax = b->x - fx * b->halfLen;
  float saz = b->z - fz * b->halfLen;
  float sbx = b->x + fx * b->halfLen;
  float sbz = b->z + fz * b->halfLen;
  float qx, qy, qz;
  closestOnSeg(sax, b->y, saz, sbx, b->y, sbz, c.x, c.y, c.z, &qx, &qy, &qz);
  (void)qy;
  float rx = qx - b->x;
  float rz = qz - b->z;
  float torque = rx * nz - rz * nx;
  float spinJ = j;
  float scrape = h.depth * 10.0F + spd * 0.12F;
  if (spinJ < scrape) spinJ = scrape;
  b->yawRate += torque * spinJ / kInertia;
  if (b->yawRate > 4.5F) b->yawRate = 4.5F;
  if (b->yawRate < -4.5F) b->yawRate = -4.5F;
}

int pushCollider(unsigned char kind, float x, float y, float z, float yaw,
                 float hx, float hy, float hz, unsigned char tag, float bounce) {
  if (gCount >= kMaxColliders) return -1;
  Collider& c = gItems[gCount];
  c.kind = kind;
  c.tag = tag;
  c.bounce = bounce;
  c.x = x;
  c.y = y;
  c.z = z;
  c.yaw = yaw;
  c.hx = hx;
  c.hy = hy;
  c.hz = hz;
  boundsOf(&c);
  gBuilt = 0;
  return gCount++;
}

}  // namespace

void reset() {
  gCount = 0;
  gLinkN = 0;
  gHitN = 0;
  gBuilt = 0;
  for (int i = 0; i < kBuckets; i++) gHead[i] = -1;
}

int addSphere(float x, float y, float z, float radius, unsigned char tag,
              float bounce) {
  if (radius < 0.05F) radius = 0.05F;
  return pushCollider(Sphere, x, y, z, 0.0F, radius, radius, radius, tag,
                      bounce);
}

int addCapsule(float x, float y, float z, float radius, float halfH,
               unsigned char tag, float bounce) {
  if (radius < 0.05F) radius = 0.05F;
  if (halfH < 0.05F) halfH = 0.05F;
  return pushCollider(Capsule, x, y, z, 0.0F, radius, halfH, radius, tag,
                      bounce);
}

int addBox(float x, float y, float z, float yaw, float hx, float hy, float hz,
           unsigned char tag, float bounce) {
  if (hx < 0.05F) hx = 0.05F;
  if (hy < 0.05F) hy = 0.05F;
  if (hz < 0.05F) hz = 0.05F;
  return pushCollider(Box, x, y, z, yaw, hx, hy, hz, tag, bounce);
}

void rebuild() {
  gLinkN = 0;
  for (int i = 0; i < kBuckets; i++) gHead[i] = -1;
  for (int i = 0; i < gCount; i++) {
    boundsOf(&gItems[i]);
    insertLinks(i);
  }
  gBuilt = 1;
}

int resolve(Body* body, float dt) {
  if (!body) return 0;
  auto finitef = [](float v) { return v == v && v < 1.0e20F && v > -1.0e20F; };
  if (!finitef(body->x) || !finitef(body->y) || !finitef(body->z) ||
      !finitef(body->vx) || !finitef(body->vy) || !finitef(body->vz) ||
      !finitef(body->yaw) || !finitef(body->yawRate)) {
    body->vx = 0.0F;
    body->vy = 0.0F;
    body->vz = 0.0F;
    body->yawRate = 0.0F;
    gHitN = 0;
    return 0;
  }
  if (body->halfLen < 0.2F) body->halfLen = 0.2F;
  if (body->radius < 0.2F) body->radius = 0.2F;
  if (body->halfH < 0.1F) body->halfH = 0.1F;
  if (!finitef(dt) || dt < 0.0F) dt = 0.0F;
  if (dt > 0.10F) dt = 0.10F;

  int total = 0;
  for (int iter = 0; iter < 3; iter++) {
    float fx = sinf(body->yaw);
    float fz = cosf(body->yaw);
    float sax = body->x - fx * body->halfLen;
    float saz = body->z - fz * body->halfLen;
    float sbx = body->x + fx * body->halfLen;
    float sbz = body->z + fz * body->halfLen;
    gather(*body, sax, body->y, saz, sbx, body->y, sbz);
    if (gHitN == 0) break;
    total += gHitN;
    for (int i = 0; i < gHitN; i++) applyHit(body, gHits[i]);
    body->yaw += body->yawRate * dt * 0.35F;
  }
  return total;
}

int lastContacts() { return gHitN; }
int count() { return gCount; }

const Contact* lastContact(int i) {
  if (i < 0 || i >= gHitN) return 0;
  return &gHits[i];
}

}  // namespace BuggyHit
}  // namespace Racer
