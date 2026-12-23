#include "racer_solidkit.hpp"

#include <math.h>

#include "racer_terrain.hpp"
#include "racer_particles.hpp"
#include "gfx/racer_sky.hpp"

namespace Racer {
namespace Solid {

using Tyra::Color;

namespace {
bool gLow = false;
}

void setLowDetail(bool low) { gLow = low; }
bool lowDetail() { return gLow; }

V3 unit(const V3& v) {
  float l = sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
  if (l < 1e-6F) return V3(0.0F, 1.0F, 0.0F);
  float i = 1.0F / l;
  return V3(v.x * i, v.y * i, v.z * i);
}

void Frame::set(const V3& O, const V3& F, const V3& U, const V3& R, float K) {
  o = O;
  f = F;
  u = U;
  r = R;
  k = K;
  fk = f * K;
  uk = u * K;
  rk = r * K;
}
void Frame::set(const Tyra::Vec4& O, const Tyra::Vec4& F, const Tyra::Vec4& U, const Tyra::Vec4& R, float K) {
  set(v3(O), v3(F), v3(U), v3(R), K);
}

void Frame::setRaw(const V3& O, const V3& F, const V3& U, const V3& R) {
  o = O;
  fk = F;
  uk = U;
  rk = R;
  f = unit(F);
  u = unit(U);
  r = unit(R);
  k = sqrtf(dot(F, F));
}

void circ(int n, int i, float* c, float* s) {
  static float tab[6][16][2];
  static bool init = false;
  static const int ns[6] = {4, 6, 8, 10, 12, 16};
  if (!init) {
    for (int t = 0; t < 6; t++) {
      for (int k = 0; k < ns[t]; k++) {
        float a = 6.2831853F * static_cast<float>(k) / static_cast<float>(ns[t]);
        tab[t][k][0] = cosf(a);
        tab[t][k][1] = sinf(a);
      }
    }
    init = true;
  }
  int t = n <= 4 ? 0 : (n <= 6 ? 1 : (n <= 8 ? 2 : (n <= 10 ? 3 : (n <= 12 ? 4 : 5))));
  int m = ns[t];
  i %= m;
  if (i < 0) i += m;
  *c = tab[t][i][0];
  *s = tab[t][i][1];
}

void cbox(const Frame& F, float f0, float f1, float u0, float u1, float r0, float r1, float bv, const Color& c,
          bool paint) {
  const float lo[3] = {f0 < f1 ? f0 : f1, u0 < u1 ? u0 : u1, r0 < r1 ? r0 : r1};
  const float hi[3] = {f0 < f1 ? f1 : f0, u0 < u1 ? u1 : u0, r0 < r1 ? r1 : r0};
  float mn = hi[0] - lo[0];
  for (int k = 1; k < 3; k++) mn = (hi[k] - lo[k]) < mn ? (hi[k] - lo[k]) : mn;
  if (bv > 0.3F * mn) bv = 0.3F * mn;
  if (gLow) bv = 0.0F;
  const V3 ax[3] = {F.f, F.u, F.r};
  auto pt = [&](const float* a) { return F.p(a[0], a[1], a[2]); };
  for (int k = 0; k < 3; k++) {
    int l = (k + 1) % 3, m = (k + 2) % 3;
    for (int s = 0; s < 2; s++) {
      float a[4][3];
      const float cl[4] = {lo[l] + bv, hi[l] - bv, hi[l] - bv, lo[l] + bv};
      const float cm[4] = {lo[m] + bv, lo[m] + bv, hi[m] - bv, hi[m] - bv};
      V3 p[4];
      for (int i = 0; i < 4; i++) {
        a[i][k] = s ? hi[k] : lo[k];
        a[i][l] = cl[i];
        a[i][m] = cm[i];
        p[i] = pt(a[i]);
      }
      if (paint && k != 1) {
        int h = k == 0 ? 2 : 0;
        float uv[8];
        for (int i = 0; i < 4; i++) {
          uv[i * 2] = (a[i][h] - lo[h]) * 0.6F;
          uv[i * 2 + 1] = (hi[1] - a[i][1]) / (hi[1] - lo[1]) * 0.72F;
        }
        quadUV(Paint, p[0], p[1], p[2], p[3], uv, Color(128.0F, 128.0F, 128.0F));
      } else {
        quad(Body, p[0], p[1], p[2], p[3], c);
      }
    }
  }
  if (bv <= 0.0F) return;
  for (int k = 0; k < 3; k++) {
    for (int l = k + 1; l < 3; l++) {
      int m = 3 - k - l;
      for (int sk = 0; sk < 2; sk++) {
        for (int sl = 0; sl < 2; sl++) {
          V3 p[4], n[4];
          V3 nk = ax[k] * (sk ? 1.0F : -1.0F), nl = ax[l] * (sl ? 1.0F : -1.0F);
          for (int i = 0; i < 4; i++) {
            float a[3];
            bool end = i == 1 || i == 2;
            a[m] = end ? hi[m] - bv : lo[m] + bv;
            if (i < 2) {
              a[k] = sk ? hi[k] : lo[k];
              a[l] = sl ? hi[l] - bv : lo[l] + bv;
              n[i] = nk;
            } else {
              a[l] = sl ? hi[l] : lo[l];
              a[k] = sk ? hi[k] - bv : lo[k] + bv;
              n[i] = nl;
            }
            p[i] = pt(a);
          }
          quadN(Body, p, n, c);
        }
      }
    }
  }
  for (int sx = 0; sx < 2; sx++) {
    for (int sy = 0; sy < 2; sy++) {
      for (int sz = 0; sz < 2; sz++) {
        const int sg[3] = {sx, sy, sz};
        V3 p[3], n[3];
        for (int f = 0; f < 3; f++) {
          float a[3];
          for (int k = 0; k < 3; k++) {
            if (k == f) a[k] = sg[k] ? hi[k] : lo[k];
            else a[k] = sg[k] ? hi[k] - bv : lo[k] + bv;
          }
          p[f] = pt(a);
          n[f] = ax[f] * (sg[f] ? 1.0F : -1.0F);
        }
        triN(Body, p, n, c);
      }
    }
  }
}

void prism(const V3& a, const V3& b, float radM, float k, int n, const V3& axIn, const Color& c, bool capA,
           bool capB) {
  if (gLow && n > 4) n = n > 8 ? 6 : 4;
  V3 d = b - a;
  float dl = sqrtf(dot(d, d));
  if (dl < 1e-4F) return;
  V3 dh = d * (1.0F / dl);
  V3 ax = axIn - dh * dot(axIn, dh);
  if (dot(ax, ax) < 1e-6F) ax = fabsf(dh.y) < 0.9F ? cross(dh, V3(0.0F, 1.0F, 0.0F)) : cross(dh, V3(1.0F, 0.0F, 0.0F));
  ax = unit(ax);
  V3 w = cross(dh, ax);
  float rr = radM * k;
  V3 pa[16], pb[16], nr[16];
  for (int i = 0; i < n; i++) {
    float cc, ss;
    circ(n, i, &cc, &ss);
    nr[i] = ax * cc + w * ss;
    pa[i] = a + nr[i] * rr;
    pb[i] = b + nr[i] * rr;
  }
  V3 na = dh * -1.0F;
  for (int i = 0; i < n; i++) {
    int j = (i + 1) % n;
    V3 q[4] = {pa[i], pb[i], pb[j], pa[j]};
    V3 qn[4] = {nr[i], nr[i], nr[j], nr[j]};
    quadN(Body, q, qn, c);
    if (capA) {
      V3 t[3] = {a, pa[i], pa[j]};
      V3 tn[3] = {na, na, na};
      triN(Body, t, tn, c);
    }
    if (capB) {
      V3 t[3] = {b, pb[i], pb[j]};
      V3 tn[3] = {dh, dh, dh};
      triN(Body, t, tn, c);
    }
  }
}

void wheel(const V3& c, const V3& axleIn, float R, float hw, float spin, const Color& tire, const Color& hub, bool lugs) {
  const int n = gLow ? 6 : 10;
  V3 ax = unit(axleIn);
  V3 tmp = fabsf(ax.y) > 0.85F ? V3(0.0F, 0.0F, 1.0F) : V3(0.0F, 1.0F, 0.0F);
  V3 u = unit(cross(tmp, ax));
  V3 v = cross(ax, u);
  float cs = cosf(spin), sn = sinf(spin);
  float sh = 0.16F * R;  // shoulder
  if (sh > 0.8F * hw) sh = 0.8F * hw;
  float rh = 0.55F * R;  // hub/rim radius
  V3 nr[16], tI[16], tO[16], sO[16], sI[16], rO[16];
  V3 ci = c - ax * hw, co = c + ax * hw;
  for (int i = 0; i < n; i++) {
    float c0, s0;
    circ(n, i, &c0, &s0);
    float cc = c0 * cs - s0 * sn, ss = s0 * cs + c0 * sn;
    nr[i] = u * cc + v * ss;
    tI[i] = c + nr[i] * R - ax * (hw - sh);
    tO[i] = c + nr[i] * R + ax * (hw - sh);
    sO[i] = co + nr[i] * (R - sh);
    sI[i] = ci + nr[i] * (R - sh);
    rO[i] = co + nr[i] * rh - ax * (0.15F * hw);
  }
  V3 nO = ax, nI = ax * -1.0F;
  for (int i = 0; i < n; i++) {
    int j = (i + 1) % n;
    {
      V3 q[4] = {tI[i], tO[i], tO[j], tI[j]};
      V3 qn[4] = {nr[i], nr[i], nr[j], nr[j]};
      quadN(Body, q, qn, tire);
    }
    if (lugs && !gLow && (i & 1) == 0) {
      // burn/realism: staggered off-road lugs, one per segment, alternating
      // inner / outer half of the tread (top face and the two end faces).
      bool outer = (i & 2) != 0;
      float h0 = outer ? -0.10F * hw : -(hw - sh);
      float h1 = outer ? hw - sh : 0.10F * hw;
      float lr = R * 1.06F;
      V3 a0 = nr[i] * 0.9F + nr[j] * 0.1F, a1 = nr[i] * 0.1F + nr[j] * 0.9F;
      V3 l00 = c + a0 * R + ax * h0, l01 = c + a0 * R + ax * h1, l10 = c + a1 * R + ax * h0, l11 = c + a1 * R + ax * h1;
      V3 u00 = c + a0 * lr + ax * h0, u01 = c + a0 * lr + ax * h1, u10 = c + a1 * lr + ax * h0, u11 = c + a1 * lr + ax * h1;
      V3 nm = unit(a0 + a1);
      V3 q[4] = {u00, u01, u11, u10};
      V3 qn[4] = {nm, nm, nm, nm};
      quadN(Body, q, qn, tire);
      quad(Body, l00, l01, u01, u00, tire);
      quad(Body, l10, l11, u11, u10, tire);
    }
    if (!gLow) {
      V3 q[4] = {tO[i], sO[i], sO[j], tO[j]};
      V3 qn[4] = {nr[i], nO, nO, nr[j]};
      quadN(Body, q, qn, tire);
      V3 q2[4] = {tI[i], sI[i], sI[j], tI[j]};
      V3 qn2[4] = {nr[i], nI, nI, nr[j]};
      quadN(Body, q2, qn2, tire);
    }
    {
      V3 q[4] = {gLow ? tO[i] : sO[i], rO[i], rO[j], gLow ? tO[j] : sO[j]};
      V3 qn[4] = {nO, nO, nO, nO};
      quadN(Body, q, qn, tire);
    }
    {
      V3 t[3] = {co - ax * (0.1F * hw), rO[i], rO[j]};
      V3 tn[3] = {nO, nO, nO};
      Color hc = (i & 1) ? hub : Color(hub.r * 0.6F, hub.g * 0.6F, hub.b * 0.6F);
      triN(Body, t, tn, hc);
    }
    {
      V3 t[3] = {ci, gLow ? tI[i] : sI[i], gLow ? tI[j] : sI[j]};
      V3 tn[3] = {nI, nI, nI};
      triN(Body, t, tn, tire);
    }
  }
}

void extrude(const Frame& F, const float* pf, const float* pu, int n, float r0, float r1, float bv, const Color& c,
             bool hard) {
  if (n > 16) n = 16;
  if (gLow) bv = 0.0F;
  float area = 0.0F, cf = 0.0F, cu = 0.0F;
  for (int k = 0; k < n; k++) {
    int j = (k + 1) % n;
    area += pf[k] * pu[j] - pf[j] * pu[k];
    cf += pf[k];
    cu += pu[k];
  }
  cf /= static_cast<float>(n);
  cu /= static_cast<float>(n);
  float sg = area > 0.0F ? 1.0F : -1.0F;
  float ef[16][2], vf[16][2];
  for (int k = 0; k < n; k++) {  // edge normals
    int j = (k + 1) % n;
    float dx = pf[j] - pf[k], dy = pu[j] - pu[k];
    float nx = sg * dy, ny = -sg * dx;
    float l = sqrtf(nx * nx + ny * ny);
    if (l < 1e-6F) l = 1.0F;
    ef[k][0] = nx / l;
    ef[k][1] = ny / l;
  }
  float ir[16], iu[16];
  V3 wn[16];
  for (int k = 0; k < n; k++) {
    int p = (k + n - 1) % n;
    float nx = ef[p][0] + ef[k][0], ny = ef[p][1] + ef[k][1];
    float l = sqrtf(nx * nx + ny * ny);
    if (l < 1e-6F) {
      nx = ef[k][0];
      ny = ef[k][1];
      l = 1.0F;
    }
    vf[k][0] = nx / l;
    vf[k][1] = ny / l;
    ir[k] = pf[k] - vf[k][0] * bv;
    iu[k] = pu[k] - vf[k][1] * bv;
    wn[k] = F.f * vf[k][0] + F.u * vf[k][1];
  }
  float lw0 = r0 + bv, lw1 = r1 - bv;
  // wall
  for (int k = 0; k < n; k++) {
    int j = (k + 1) % n;
    V3 p[4] = {F.p(pf[k], pu[k], lw0), F.p(pf[j], pu[j], lw0), F.p(pf[j], pu[j], lw1), F.p(pf[k], pu[k], lw1)};
    if (hard) {
      V3 en = F.f * ef[k][0] + F.u * ef[k][1];
      V3 nn[4] = {en, en, en, en};
      quadN(Body, p, nn, c);
    } else {
      V3 nn[4] = {wn[k], wn[j], wn[j], wn[k]};
      quadN(Body, p, nn, c);
    }
  }
  for (int sd = 0; sd < 2; sd++) {
    float lc = sd ? r1 : r0, lw = sd ? lw1 : lw0;
    V3 nc = F.r * (sd ? 1.0F : -1.0F);
    V3 ctr = F.p(cf, cu, lc);
    for (int k = 0; k < n; k++) {
      int j = (k + 1) % n;
      V3 t[3] = {ctr, F.p(ir[k], iu[k], lc), F.p(ir[j], iu[j], lc)};
      V3 tn[3] = {nc, nc, nc};
      triN(Body, t, tn, c);
      if (bv > 0.0F) {
        V3 p[4] = {F.p(pf[k], pu[k], lw), F.p(pf[j], pu[j], lw), F.p(ir[j], iu[j], lc), F.p(ir[k], iu[k], lc)};
        V3 wk = hard ? F.f * ef[k][0] + F.u * ef[k][1] : wn[k];
        V3 wj = hard ? wk : wn[j];
        V3 nn[4] = {wk, wj, nc, nc};
        quadN(Body, p, nn, c);
      }
    }
  }
}

void track(const Frame& F, float hc, float re, float h, float r0, float r1, float phase, const Color& side,
           const Color& hub) {
  const int H = gLow ? 4 : 7;  // points per end
  const int N = 2 * H;
  float lf[16], lu[16], nf[16], nu[16], cum[17];
  float ry = 0.5F * h;
  for (int k = 0; k < H; k++) {
    float a = -1.5707963F + 3.1415927F * static_cast<float>(k) / static_cast<float>(H - 1);
    float c = cosf(a), s = sinf(a);
    float nx = c / re, ny = s / ry;
    float l = sqrtf(nx * nx + ny * ny);
    lf[k] = hc + re * c;
    lu[k] = ry + ry * s;
    nf[k] = nx / l;
    nu[k] = ny / l;
    lf[N - 1 - k] = -lf[k];
    lu[N - 1 - k] = lu[k];
    nf[N - 1 - k] = -nf[k];
    nu[N - 1 - k] = nu[k];
  }
  cum[0] = 0.0F;
  for (int k = 0; k < N; k++) {
    int j = (k + 1) % N;
    float df = lf[j] - lf[k], du = lu[j] - lu[k];
    cum[k + 1] = cum[k] + sqrtf(df * df + du * du);
  }
  for (int w = 0; w < 2; w++) {
    float rr = w == 0 ? r0 + 0.02F : r1 - 0.02F;
    V3 ctr = F.p(0.0F, ry, rr);
    for (int k = 0; k < N; k++) {
      int j = (k + 1) % N;
      tri(Body, ctr, F.p(lf[k] * 0.92F, ry + (lu[k] - ry) * 0.9F, rr), F.p(lf[j] * 0.92F, ry + (lu[j] - ry) * 0.9F, rr),
          side);
    }
  }
  for (int k = 0; k < N; k++) {
    int j = (k + 1) % N;
    float u0 = (cum[k] + phase) / 0.88F, u1 = (cum[k + 1] + phase) / 0.88F;
    V3 p[4] = {F.p(lf[k], lu[k], r0), F.p(lf[j], lu[j], r0), F.p(lf[j], lu[j], r1), F.p(lf[k], lu[k], r1)};
    V3 nk = F.f * nf[k] + F.u * nu[k];
    V3 nj = F.f * nf[j] + F.u * nu[j];
    V3 n[4] = {nk, nj, nj, nk};
    float uv[8] = {u0, 0.0F, u1, 0.0F, u1, 1.0F, u0, 1.0F};
    quadUVN(Tread, p, n, uv, Color(128.0F, 128.0F, 128.0F));
  }
  if (gLow) return;
  // Hubs on the outer face of each loop end, spokes turning.
  float sgn = (r0 + r1) >= 0.0F ? 1.0F : -1.0F;
  float rin = sgn > 0.0F ? r1 : r0;
  float rout = rin + sgn * 0.06F;
  float wr = 0.75F * (re < ry ? re : ry);
  float spin = phase / (wr > 0.05F ? wr : 0.05F);
  float cs = cosf(spin), sn = sinf(spin);
  V3 no = F.r * sgn;
  for (int e = -1; e <= 1; e += 2) {
    float fc = static_cast<float>(e) * hc;
    V3 ctr = F.p(fc, ry, rout);
    V3 pi[8], po[8], nr[8];
    for (int i = 0; i < 8; i++) {
      float c8, s8;
      circ(8, i, &c8, &s8);
      float c = c8 * cs - s8 * sn, s = s8 * cs + c8 * sn;
      nr[i] = F.f * c + F.u * s;
      pi[i] = F.p(fc + wr * c, ry + wr * s, rin);
      po[i] = F.p(fc + wr * c, ry + wr * s, rout);
    }
    for (int i = 0; i < 8; i++) {
      int j = (i + 1) & 7;
      V3 q[4] = {pi[i], po[i], po[j], pi[j]};
      V3 qn[4] = {nr[i], nr[i], nr[j], nr[j]};
      quadN(Body, q, qn, side);
      V3 t[3] = {ctr, po[i], po[j]};
      V3 tn[3] = {no, no, no};
      triN(Body, t, tn, (i & 1) ? side : hub);
    }
  }
}

void openShell(const Frame& F, const float* pf, const float* pu, int n, float r0, float r1, const Color& c,
               const Color& lipC, bool plates) {
  if (n > 16) n = 16;
  if (n < 2) return;
  // Segment normals (left of the direction of travel in (f, u)), averaged.
  float en[16][2];
  for (int k = 0; k + 1 < n; k++) {
    float dx = pf[k + 1] - pf[k], dy = pu[k + 1] - pu[k];
    float l = sqrtf(dx * dx + dy * dy);
    if (l < 1e-6F) l = 1.0F;
    en[k][0] = -dy / l;
    en[k][1] = dx / l;
  }
  V3 vn[16];
  for (int k = 0; k < n; k++) {
    float nx, ny;
    if (k == 0) {
      nx = en[0][0];
      ny = en[0][1];
    } else if (k == n - 1) {
      nx = en[n - 2][0];
      ny = en[n - 2][1];
    } else {
      nx = en[k - 1][0] + en[k][0];
      ny = en[k - 1][1] + en[k][1];
    }
    vn[k] = unit(F.f * nx + F.u * ny);
  }
  for (int k = 0; k + 1 < n; k++) {
    V3 p[4] = {F.p(pf[k], pu[k], r0), F.p(pf[k + 1], pu[k + 1], r0), F.p(pf[k + 1], pu[k + 1], r1), F.p(pf[k], pu[k], r1)};
    V3 nn[4] = {vn[k], vn[k + 1], vn[k + 1], vn[k]};
    quadN(Body, p, nn, k == 0 ? lipC : c);
  }
  if (!plates) return;
  float cf = 0.0F, cu = 0.0F;
  for (int k = 0; k < n; k++) {
    cf += pf[k];
    cu += pu[k];
  }
  cf /= static_cast<float>(n);
  cu /= static_cast<float>(n);
  for (int sd = 0; sd < 2; sd++) {
    float rr = sd ? r1 : r0;
    V3 ctr = F.p(cf, cu, rr);
    for (int k = 0; k < n; k++) {
      int j = (k + 1) % n;
      tri(Body, ctr, F.p(pf[k], pu[k], rr), F.p(pf[j], pu[j], rr), c);
    }
  }
}

V3 eye() { return eyePos(); }

bool isFar(const Tyra::Vec4& o, float metres) {
  V3 e = eyePos();
  float dx = o.x - e.x, dy = o.y - e.y, dz = o.z - e.z;
  float d = metres * Terrain::kUnitsPerMetre;
  return dx * dx + dy * dy + dz * dz > d * d;
}

namespace {
// v4-perf: heightAt() is exactly generator() when none of the four chunks
// around the point is edited (same test as Terrain::heightAt), so the dug-cut
// term (generator - height) is 0 there and generator() need not run again.
inline bool shadowGenOnly(float x, float z) {
  if (!Terrain::anyEdits()) return true;
  float fx = x / Terrain::kCell - 0.5F;
  float fz = z / Terrain::kCell - 0.5F;
  int ix = static_cast<int>(floorf(fx));
  int iz = static_cast<int>(floorf(fz));
  return !Terrain::chunkEdited(ix, iz) && !Terrain::chunkEdited(ix + 1, iz) &&
         !Terrain::chunkEdited(ix, iz + 1) && !Terrain::chunkEdited(ix + 1, iz + 1);
}
inline float shadowLift(float gx, float gz) {
  float lift = 0.06F * sqrtf(1.0F + gx * gx + gz * gz);
  return lift > 0.16F ? 0.16F : lift;
}
}  // namespace

void shadow(const Frame& F, float hf, float hr) {
  // V4: contact shadow. Same footprint outline, but a 7x7 grid (5x5 far)
  // with a terrain-normal lift so it hugs slopes and dug cuts without
  // poking through, a darker core right under the tracks / tyres, and a
  // soft rim. Alpha is also raised where the ground under the machine was
  // dug below the generated surface (shadowed cut floors).
  //
  // v4-perf (same look): every terrain sample is a generator() call (7 sin/cos
  // + 3 exp) or four column reads, and the old grid took 6 per vertex plus a
  // generator() for the cut, ~300 a frame for a moving machine.
  //  - Vertices inside the footprint (the only ones with alpha) keep the exact
  //    +-0.25 slope samples. The outer ring is alpha 0, so its slope lift comes
  //    from its grid neighbours' heights (already sampled) instead.
  //  - The far (5x5) grid takes every slope from the grid.
  //  - generator() for the cut term only runs where heightAt() was not
  //    already the generator (edited chunks nearby).
  const int G = gLow ? 5 : 7;
#ifdef RACER_V4_SPRAY
  Particles::ground(F.p(0.0F, 0.0F, 0.0F), F.f, hf * F.k, hr * F.k);
#endif
  V3 p[7][7];
  Color c[7][7];
  float ab[7];
  for (int i = 0; i < G; i++) ab[i] = -1.0F + 2.0F * static_cast<float>(i) / (G - 1);
  // Pass 1: positions and ground heights.
  for (int i = 0; i < G; i++) {
    for (int j = 0; j < G; j++) {
      V3 q = F.p(ab[i] * hf, 0.0F, ab[j] * hr);
      // Sit the blob opposite the sun so the contact reads with the lighting.
      q.x -= Sky::kSunX * 0.16F;
      q.z -= Sky::kSunZ * 0.16F;
      q.y = Terrain::heightAt(q.x, q.z);
      p[i][j] = q;
    }
  }
  // Pass 2: lift, alpha.
  const float e = 0.25F;
  for (int i = 0; i < G; i++) {
    for (int j = 0; j < G; j++) {
      const float a = ab[i], b = ab[j];
      V3& q = p[i][j];
      const float rr = sqrtf(a * a + b * b);
      float gx, gz;
      if (rr < 1.0F && !gLow) {
        float hx = Terrain::heightAt(q.x + e, q.z) - Terrain::heightAt(q.x - e, q.z);
        float hz = Terrain::heightAt(q.x, q.z + e) - Terrain::heightAt(q.x, q.z - e);
        gx = hx / (2.0F * e);
        gz = hz / (2.0F * e);
      } else {
        // World-space gradient from the grid: heights along the frame's
        // forward (i) and right (j) grid lines, turned back into x / z.
        const int i0 = i > 0 ? i - 1 : i, i1 = i + 1 < G ? i + 1 : i;
        const int j0 = j > 0 ? j - 1 : j, j1 = j + 1 < G ? j + 1 : j;
        const V3& fa = p[i0][j];
        const V3& fb = p[i1][j];
        const V3& ra = p[i][j0];
        const V3& rb = p[i][j1];
        // Solve [du dh] for the two horizontal steps (fb-fa) and (rb-ra).
        const float ux = fb.x - fa.x, uz = fb.z - fa.z, uh = fb.y - fa.y;
        const float vx = rb.x - ra.x, vz = rb.z - ra.z, vh = rb.y - ra.y;
        const float det = ux * vz - uz * vx;
        if (det * det > 1.0e-12F) {
          const float inv = 1.0F / det;
          gx = (uh * vz - uz * vh) * inv;
          gz = (ux * vh - uh * vx) * inv;
        } else {
          gx = gz = 0.0F;
        }
      }
      const float lift = shadowLift(gx, gz);
      const float ground = q.y;
      q.y = ground + lift;
      float al = 0.0F;
      if (rr < 1.0F) {
        float t = 1.0F - rr;
        t = t * t * (3.0F - 2.0F * t);  // soft penumbra, crisp grounded core
        al = 92.0F * t;
        if (!shadowGenOnly(q.x, q.z)) {
          float cut = Terrain::generator(q.x, q.z) - ground;
          if (cut > 0.15F) al += 16.0F * (cut > 1.0F ? 1.0F : cut);
        }
      }
      if (G == 5 && i == 2 && j == 2 && al < 54.0F) al = 54.0F;
      c[i][j] = Color(12.0F, 18.0F, 38.0F, al);
    }
  }
  for (int i = 0; i + 1 < G; i++) {
    for (int j = 0; j + 1 < G; j++) {
      triRaw(Shadow, p[i][j], p[i + 1][j], p[i + 1][j + 1], c[i][j], c[i + 1][j], c[i + 1][j + 1]);
      triRaw(Shadow, p[i][j], p[i + 1][j + 1], p[i][j + 1], c[i][j], c[i + 1][j + 1], c[i][j + 1]);
    }
  }
}


void cabin(const Frame& F, float f0, float f1, float u0, float u1, float r0, float r1, const Color& c,
           const Color& glass, float gu0) {
  float rc = 0.16F * ((f1 - f0) < (r1 - r0) ? (f1 - f0) : (r1 - r0)) / 0.8F;
  if (rc > 0.2F) rc = 0.2F;
  const int Q = gLow ? 2 : 4;  // points per corner
  const int N = 4 * Q;
  float of[16], orr[16], nf[16], nr[16];
  const float cenF[4] = {f1 - rc, f1 - rc, f0 + rc, f0 + rc};
  const float cenR[4] = {r0 + rc, r1 - rc, r1 - rc, r0 + rc};
  const float a0[4] = {-1.5707963F, 0.0F, 1.5707963F, 3.1415927F};
  for (int q = 0; q < 4; q++) {
    for (int k = 0; k < Q; k++) {
      float a = a0[q] + 1.5707963F * static_cast<float>(k) / static_cast<float>(Q - 1);
      int i = q * Q + k;
      nf[i] = cosf(a);
      nr[i] = sinf(a);
      of[i] = cenF[q] + rc * nf[i];
      orr[i] = cenR[q] + rc * nr[i];
    }
  }
  float roofH = 0.08F * (u1 - u0), eaveIn = 0.06F;
  float uw = u1 - roofH;
  V3 lo[16], hi[16], ev[16], cn[16], rn[16];
  for (int i = 0; i < N; i++) {
    cn[i] = F.f * nf[i] + F.r * nr[i];
    lo[i] = F.p(of[i], u0, orr[i]);
    hi[i] = F.p(of[i], uw, orr[i]);
    ev[i] = F.p(of[i] - nf[i] * eaveIn, uw + 0.6F * roofH, orr[i] - nr[i] * eaveIn);
    rn[i] = unit(cn[i] * 0.55F + F.u * 0.83F);
  }
  V3 top = F.p(0.5F * (f0 + f1), u1, 0.5F * (r0 + r1));
  for (int i = 0; i < N; i++) {
    int j = (i + 1) % N;
    V3 p[4] = {lo[i], lo[j], hi[j], hi[i]};
    V3 n[4] = {cn[i], cn[j], cn[j], cn[i]};
    quadN(Body, p, n, c);
    V3 e[4] = {hi[i], hi[j], ev[j], ev[i]};
    V3 en[4] = {cn[i], cn[j], rn[j], rn[i]};
    quadN(Body, e, en, c);
    V3 t[3] = {top, ev[i], ev[j]};
    V3 tn[3] = {F.u, rn[i], rn[j]};
    triN(Body, t, tn, c);
  }
  // Glass on the four flat runs, a hair outside the walls.
  float g1 = uw - 0.06F;
  if (gu0 >= g1) return;
  const int runs[4][2] = {{Q - 1, Q}, {2 * Q - 1, 2 * Q}, {3 * Q - 1, 3 * Q}, {4 * Q - 1, 0}};
  for (int s = 0; s < 4; s++) {
    int ia = runs[s][0], ib = runs[s][1];
    float e = 0.012F;
    float ef = nf[ia] * e, er = nr[ia] * e;
    float t0 = 0.08F, t1 = 0.92F;
    float fa = of[ia] + (of[ib] - of[ia]) * t0, ra = orr[ia] + (orr[ib] - orr[ia]) * t0;
    float fb = of[ia] + (of[ib] - of[ia]) * t1, rb = orr[ia] + (orr[ib] - orr[ia]) * t1;
    quad(Body, F.p(fa + ef, gu0, ra + er), F.p(fb + ef, gu0, rb + er), F.p(fb + ef, g1, rb + er),
         F.p(fa + ef, g1, ra + er), glass);
  }
}

void beam(const V3& a, const V3& b, float radM, float k, const Color& c) { prism(a, b, radM, k, 6, V3(0.0F, 1.0F, 0.0F), c, true, true); }

void ram(const V3& base, const V3& end, float radM, float k, const Color& barrel, const Color& rod) {
  V3 mid = base + (end - base) * 0.55F;
  prism(base, mid, radM, k, 8, V3(0.0F, 1.0F, 0.0F), barrel, true, false);
  prism(mid, end, radM * 0.5F, k, 6, V3(0.0F, 1.0F, 0.0F), rod, false, true);
}

void ramP(const V3& base, const V3& end, float radM, float k, float barrelM, const Color& barrel, const Color& rod,
          const V3* pinAx) {
  ramL(base, end, radM, k, barrelM, barrel, rod);
  if (gLow) return;
  V3 d = end - base;
  float L = sqrtf(dot(d, d));
  if (L < 1e-4F) return;
  V3 dh = d * (1.0F / L);
  V3 ax;
  if (pinAx) {
    ax = *pinAx - dh * dot(*pinAx, dh);
  } else {
    ax = cross(dh, V3(0.0F, 1.0F, 0.0F));
    if (dot(ax, ax) < 1e-4F) ax = cross(dh, V3(1.0F, 0.0F, 0.0F));
  }
  ax = unit(ax);
  float hl = radM * 1.15F * k;
  prism(base - ax * hl, base + ax * hl, radM * 0.8F, k, 4, dh, barrel, true, true);
  prism(end - ax * (hl * 0.8F), end + ax * (hl * 0.8F), radM * 0.55F, k, 4, dh, barrel, true, true);
}

void fender(const V3& c, const V3& fwd, const V3& up, const V3& side, float radW, float lat0, float lat1, float a0,
            float a1, const Color& col) {
  const int N = gLow ? 3 : 5;
  Frame F;
  F.setRaw(c, fwd, up, side);
  float pf[5], pu[5];
  for (int i = 0; i < N; i++) {
    float a = a0 + (a1 - a0) * static_cast<float>(i) / static_cast<float>(N - 1);
    pf[i] = radW * cosf(a);
    pu[i] = radW * sinf(a);
  }
  openShell(F, pf, pu, N, lat0, lat1, col, col, false);
}

void sectionBeam(const Frame& F, const float* tf, const float* tu, const float* bf, const float* bu, int m, float r0,
                 float r1, const Color& c) {
  // burn/realism: a beam whose side outline is a top and a bottom polyline
  // (m points each, same stations), so bent / bowed members (concave
  // outlines) stay correct: sides are quads between the stations.
  if (m > 8) m = 8;
  if (m < 2) return;
  V3 nl = F.r * -1.0F, nr = F.r;
  for (int sd = 0; sd < 2; sd++) {
    float rr = sd ? r1 : r0;
    V3 n = sd ? nr : nl;
    for (int i = 0; i + 1 < m; i++) {
      V3 p[4] = {F.p(tf[i], tu[i], rr), F.p(tf[i + 1], tu[i + 1], rr), F.p(bf[i + 1], bu[i + 1], rr), F.p(bf[i], bu[i], rr)};
      V3 nn[4] = {n, n, n, n};
      quadN(Body, p, nn, c);
    }
  }
  for (int i = 0; i + 1 < m; i++) {
    quad(Body, F.p(tf[i], tu[i], r0), F.p(tf[i + 1], tu[i + 1], r0), F.p(tf[i + 1], tu[i + 1], r1), F.p(tf[i], tu[i], r1), c);
    quad(Body, F.p(bf[i], bu[i], r0), F.p(bf[i + 1], bu[i + 1], r0), F.p(bf[i + 1], bu[i + 1], r1), F.p(bf[i], bu[i], r1), c);
  }
  quad(Body, F.p(tf[0], tu[0], r0), F.p(bf[0], bu[0], r0), F.p(bf[0], bu[0], r1), F.p(tf[0], tu[0], r1), c);
  quad(Body, F.p(tf[m - 1], tu[m - 1], r0), F.p(bf[m - 1], bu[m - 1], r0), F.p(bf[m - 1], bu[m - 1], r1),
       F.p(tf[m - 1], tu[m - 1], r1), c);
}

void ramL(const V3& base, const V3& end, float radM, float k, float barrelM, const Color& barrel, const Color& rod) {
  V3 d = end - base;
  float L = sqrtf(dot(d, d));
  if (L < 1e-4F) return;
  V3 u = d * (1.0F / L);
  float bl = barrelM * k;
  // Only past the closed length (a pose the rig data did not plan for) does
  // the barrel shorten, so it never pokes out past the rod eye.
  if (bl > L - 0.06F * k) bl = L - 0.06F * k;
  if (bl < 0.35F * L) bl = 0.35F * L;
  V3 mid = base + u * bl;
  prism(base, mid, radM, k, 8, V3(0.0F, 1.0F, 0.0F), barrel, true, true);
  prism(base + u * (bl * 0.9F), end, radM * 0.5F, k, 6, V3(0.0F, 1.0F, 0.0F), rod, false, true);
}

}  // namespace Solid
}  // namespace Racer
