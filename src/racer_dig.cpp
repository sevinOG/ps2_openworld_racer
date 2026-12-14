#include "racer_dig.hpp"

namespace Racer {
namespace Dig {

float depthIn(float x, float y, float z, unsigned mask, bool packSnow) {
  const int ix = Terrain::cellOf(x), iz = Terrain::cellOf(z);
  const Terrain::Column* c = Terrain::anyEdits() ? Terrain::storedColumnAt(ix, iz) : nullptr;
  Terrain::Column gen;
  if (!c) {
    Terrain::columnAt(ix, iz, &gen);
    c = &gen;
  }
  if (c->n == 0) return 0.0F;
  if (packSnow && (mask & maskOf(Terrain::MatSnow))) {
    const Terrain::Span& t = c->s[c->n - 1];
    if (t.mat == Terrain::MatSnow && y < t.top && y > t.bot && t.dens + 8 <= kBucketPackDens &&
        Terrain::chunkEdited(ix, iz)) {
      Terrain::pack(ix, iz, kBucketPackDens, 8);
      // Stored column (the chunk is edited): read the packed top back.
      const Terrain::Column* s = Terrain::storedColumnAt(ix, iz);
      if (s) c = s;
    }
  }
  int i = -1;
  for (int k = 0; k < c->n; k++) {
    const Terrain::Span& s = c->s[k];
    if (y >= s.bot && y < s.top) {
      i = k;
      break;
    }
  }
  if (i < 0 || !(mask & maskOf(c->s[i].mat))) return 0.0F;
  float top = c->s[i].top;
  for (int k = i + 1; k < c->n; k++) {
    const Terrain::Span& s = c->s[k];
    if (s.bot > top + 0.002F || !(mask & maskOf(s.mat))) break;
    top = s.top;
  }
  return top - y;
}

}  // namespace Dig
}  // namespace Racer
