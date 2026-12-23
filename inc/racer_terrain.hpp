#pragma once
// Multi-span terrain (plan M0). The old analytic terrainHeight() is now only
// the generator: untouched ground is rebuilt from it on demand and costs no
// memory. A column is a short stack of solid spans (bottom, top, mass,
// density, material), so a gap between two spans is a tunnel and a span
// with air under it is a bridge. Mass is the stored quantity and thickness
// is derived from it (mass / density), so scooping, dumping and slumping
// move whole grams and conserve mass exactly.
//
// Units are world units (1.22 per metre). Working cells are 0.10 m
// (kCell = 0.122 units) and live in 32x32-column chunks (3.2 m) that are
// allocated from a fixed pool the first time something edits them, only
// inside the sim disc around the active machine.

namespace Racer {
namespace Terrain {

constexpr float kUnitsPerMetre = 1.22F;
constexpr float kCellM = 0.10F;
constexpr float kCell = kCellM * kUnitsPerMetre;  // 0.122 units
constexpr float kCellAreaM2 = kCellM * kCellM;      // 0.01 m^2
constexpr int kChunkShift = 5;
constexpr int kChunkCells = 1 << kChunkShift;       // 32
constexpr int kMaxSpans = 4;
constexpr int kChunkPool = 64;                      // ~4.5 MB of columns (M8: a 20 m pass)
// Columns generated per frame for the chunk being filled in the background.
constexpr int kServiceColumns = 160;
// Sim disc: edits (and chunk allocation) only happen this close to the
// active tool. 16 m in the plan.
constexpr float kSimDiscRadius = 16.0F * kUnitsPerMetre;

enum Material : unsigned char {
  MatRock = 0,
  MatSoil = 1,
  MatSnow = 2,
  MatRubble = 3,  // ripped rock (plan M8): loose, slumps like soil
  MatCount
};

struct MaterialProps {
  const char* name;
  unsigned short densityKgM3;  // as placed (fresh / loose)
  float reposeTan;             // tan(angle of repose)
};
// Snow first: low density, low repose, compactable (compaction lands with
// tire sinkage; density is stored per span so it can rise later).
extern const MaterialProps kMaterials[MatCount];

struct Span {
  float bot;              // world units
  float top;              // world units, derived: bot + thickness(mass)
  int massG;              // grams in this cell's span
  unsigned short dens;    // kg/m^3
  unsigned char mat;
  unsigned char flags;    // bit 0: disturbed (scooped / deposited), bit 1: packed
};

struct Column {
  unsigned char n;        // spans in use, bottom-up
  unsigned char pad[3];   // pad[0] bit 0: edited since generated
  Span s[kMaxSpans];
};

// The pre-M0 analytic surface. Only the terrain module and the init-time
// grid cache call this directly.
float generator(float x, float z);
// Same height as generator(x, z), reused across chunk rebuilds.
float generatorCached(float x, float z);
// Same height as generator(cellCentre(ix), cellCentre(iz)).
float generatedCell(int ix, int iz);
// World-anchored surface/biome queries (pure functions of x, z so all LODs match):
// trailBlend: 0..1 on the graded Grand Alpine Loop trail.
// lakeBlend:  0..1 on frozen glacier lakes.
// surfaceColor: base albedo (0..255) for untouched natural ground at (x, z, h).
float trailBlend(float x, float z);
float lakeBlend(float x, float z);
// True on the driveable frozen sheet of Mirror Lake or South Tarn.
bool isIceAt(float x, float z);
void surfaceColor(float x, float z, float h, float* r, float* g, float* b);

void init();
void setSimCenter(float x, float z);

inline int cellOf(float x) {
  float f = x / kCell;
  int i = static_cast<int>(f);
  if (static_cast<float>(i) > f) i--;
  return i;
}
inline float cellCentre(int i) {
  return (static_cast<float>(i) + 0.5F) * kCell;
}

// Thickness in world units of `massG` grams at `dens` kg/m^3 in one cell.
float thicknessOf(int massG, unsigned short dens);
// Grams in a slab `units` thick at `dens` in one cell.
int massOf(float units, unsigned short dens);

// Surface (top of the highest span). Exactly generator(x, z) wherever no
// edited chunk is involved, so untouched driving and walking do not change.
float heightAt(float x, float z);
// Top of the highest span that is not snow (the ground under the snow).
float solidTopAt(float x, float z);

// Column at a cell: the stored one if its chunk is edited, otherwise built
// from the generator.
void columnAt(int ix, int iz, Column* out);
float columnTop(const Column& c);
// Writable column; allocates (and fills) the chunk if needed. nullptr when
// outside the sim disc or the pool is full.
Column* editColumn(int ix, int iz);
bool chunkEdited(int ix, int iz);
bool anyEdits();
inline bool editedAt(float x, float z) {
  return anyEdits() && chunkEdited(cellOf(x), cellOf(z));
}

// Remove material of `mat` lying above `cutY` from the column (splitting a
// span when the cut is inside it). Takes at most `maxG` grams; returns the
// grams removed. Works on any span, so carving under an overhang leaves a
// gap (the start of a tunnel) rather than flattening the column.
// `volM3`, if given, gets the volume removed added to it (grams over each
// span's own density), so packed material keeps its compaction.
int carveAbove(int ix, int iz, float cutY, unsigned char mat, int maxG,
               float* volM3 = nullptr);
// Add `massG` of `mat` on top of the column (growing a top span of the same
// material, or stacking a new span). Returns grams placed. `dens` (kg/m^3)
// is the density it arrives at; 0 means loose (the material's as-placed
// density). Volumes add; a span denser than 1.3x loose counts as packed.
int deposit(int ix, int iz, unsigned char mat, int massG, unsigned short dens = 0);
// M14: deposit for material a machine sheds (blade spill, dumps): also no
// more than 0.30 m above the cell's lowest neighbour, so strips build
// mounds, not slabs with vertical sides. Returns grams placed.
// maxWallM (metres) may only be lower than the 0.30 m default.
int depositPile(int ix, int iz, unsigned char mat, int massG, unsigned short dens = 0, float maxWallM = 0.30F);
// Remove material of `mat` lying between y0 and y1 (an excavator bucket's
// band): the top of a span lowers, the bottom of a span rises (leaving a
// roof over a gap), or a span is split around the band. At most `maxG`
// grams; returns grams removed, `volM3` gets their volume.
int carveBand(int ix, int iz, float y0, float y1, unsigned char mat, int maxG,
              float* volM3 = nullptr);
// Test hook (M7 haul road): compact the top `depthUnits` of the highest soil
// span to `dens` (same mass, thinner, flagged compacted). Returns grams.
int compactSoilLayer(int ix, int iz, float depthUnits, unsigned short dens);
// Undercut: lower the top of the highest `mat` span that has another span
// resting on it down to `cutY`, leaving a gap under the span above (a roof).
// Returns grams removed (the caller places them).
int undercut(int ix, int iz, float cutY, unsigned char mat, int maxG);

// Angle-of-repose slumping inside the cell box, `iters` passes: disturbed
// snow (0.53) and disturbed, uncompacted soil (0.70), each to its own
// repose. Mass moves in whole grams. Returns grams moved; `box`
// (x0, z0, x1, z1), if given, gets the cells that gave material away.
int relax(int ix0, int iz0, int ix1, int iz1, int iters, int* box = nullptr);

// F1: the sim steps at a fixed field rate, possibly several steps in one
// presented frame. Machines run their slump pass only on the first step of
// a frame (two relax passes on a 2-field frame would blow the budget).
extern bool gSimRelax;
inline bool simRelaxAllowed() { return gSimRelax; }
// F1: order-independent hash of every live chunk's columns (test reports).
unsigned int stateHash();
#ifdef RACER_SIM_CHECK
// F2 self-check: fast-path results compared against the reference inline.
int simCheckCount(int* bad);
#endif

// Cave-ins (plan M4): roofs (spans above a gap) further than
// kMaxOverhangCells from a solid column that carries them fall onto the floor
// below, mass exact; relax() then slumps the debris. Returns cells collapsed.
// Each roof's reach comes from its own spans (material, density, packed and
// wet flags, thickness) treated as a beam; 0.40 m of loose snow reaches 7
// cells. Spans flagged 4 are wet.
constexpr int kMaxOverhangCells = 7;  // loose 0.40 m snow roof, for reports
struct CollapseStats {
  int roofCells;      // roofed cells found in the box
  int cells;          // roofed cells that fell
  int spans;          // spans that fell
  long long fellG;    // grams that fell (all materials)
  long long fellSnowG;
  int x0, z0, x1, z1;  // cells that fell
};
int collapse(int ix0, int iz0, int ix1, int iz1, CollapseStats* st = nullptr);
// Collapsed roofs fall for a moment before they land (mass never leaves the
// column). Call once a frame; returns roofs that landed this frame.
int updateFalling(float dt);
int fallingCount();
// Test hook: set the density and OR in flags (2 compacted, 4 wet) of a
// column's top span if it is soil.
int setSoilTop(int ix, int iz, unsigned short dens, unsigned char flags);
// M9: oil soaked into the top span (flag 16): a stain only, no mass. 1 if newly marked.
constexpr unsigned char kFlagOiled = 16;
int markOil(int ix, int iz);
// Clear the top span's "disturbed" flag: it stands as placed (test builds).
int settleTop(int ix, int iz);

// Ripper (plan M8): everything in the column above `tipY` is loosened.
// Rock above it turns to rubble (same grams, rubble density, so it swells
// and the spans above ride up); compacted soil goes back to loose; soil is
// left disturbed. Returns the grams of rock turned to rubble (0 when the
// column is full and the rock cannot be split).
int rip(int ix, int iz, float tipY);
// Test hook (M8 rock bench): raise the rock/soil boundary of a generated
// column (rock, soil, ...) to `y`, the soil above keeping its own top.
int setRockTop(int ix, int iz, float y);
// Thin ridges (plan M8): a column whose top stands at least kRidgeMinM
// above a lower cell on BOTH sides along x or z, within kRidgeScan cells,
// is part of a free-standing ridge of width w and height h. A ridge more
// slender than its material carries (h / w over 2.0 for loose soil, 5 for
// compacted, 1.2 loose snow, 3 packed; rock never) cracks: every span above
// the ridge foot is left disturbed (and unpacked), so relax() slumps it,
// mass exact. One-sided banks and wide ridges stand. Returns columns that
// failed; `box`, if given, gets them.
constexpr float kRidgeMinM = 0.25F;
constexpr int kRidgeScan = 8;
int ridgeFail(int ix0, int iz0, int ix1, int iz1, int* box = nullptr);

// Carve snow above `aboveY` from one cell and put it on another (back-drag,
// bulldozing). Exact: if the destination cannot take it, it goes back.
// Returns grams moved.
int moveSnow(int sx, int sz, int dx, int dz, float aboveY, int maxG);

// Shape of the material piled above the original surface (top minus the
// generator) in a box of +-r cells around (cx, cz): for the dump test.
struct PileStats {
  int cells;          // cells more than 0.05 units above the original
  float peak;         // units above the original surface
  float cx, cz;       // centroid, weighted by height above the original
  float volumeM3;     // volume above the original
  float maxSlope;     // steepest surface step (tan) on the pile
  float steepFrac;    // fraction of pile cells steeper than repose + 0.05
};
PileStats pileStats(float cx, float cz, int r);

// Dirty box (cells) covering every edit so far, for drawing.
bool dirtyBox(int* ix0, int* iz0, int* ix1, int* iz1);

// Bookkeeping for the conservation check: snow grams in every edited chunk
// now, and what those chunks held when they were first allocated.
long long snowMassNowG();
long long snowMassBaseG();
int chunksInUse();
int refusedEdits();
int lostG();  // grams that could be placed nowhere (should stay 0)

// Compact the top snow span of a cell to `dens` (tires): same mass,
// thinner. Returns the sinkage in milli-units (0 if already that dense).
// Packs the top snow span to dens if that is at least minStep denser
// (minStep > 1 lets compaction saturate instead of creeping).
int pack(int ix, int iz, unsigned short dens, unsigned short minStep = 1);
// machine-feel: pack once, the top dropping at most maxDropM (a column
// already packed is left alone). Returns the drop in millimetres.
int packCapped(int ix, int iz, unsigned short dens, unsigned short minStep, float maxDropM);

// Chunk streaming. service() runs once a frame: it fills the pending chunk
// a slice at a time and brings evicted chunks within `restoreR` of the
// focus back. prefetch() starts filling a not-yet-stored chunk touching the
// circle (inside the sim disc) so the machine never waits on one. When the
// pool is full the stored chunk farthest from the sim centre is evicted:
// its edited columns are packed into an arena, and its snow still counts
// in the mass check.
void service(float x, float z, float restoreR);
void prefetch(float x, float z, float r);
int evictAll();  // test hook: evict every stored chunk now
int evictedChunks();
int arenaBytes();
int evictions();
int restores();
int syncFills();  // edits that had to fill a chunk on the spot

// M12 edit-delta save. The blob is the existing evict pack (edited
// columns plus snow books) for every evicted record and every live
// chunk, so a load does not depend on what was in the pool. Nearby
// chunks come back through service() / ensureChunk as usual.
// saveEdits returns the byte count, or 0 if cap is too small or the
// pack would overflow the arena / record table. loadEdits wipes
// Terrain and installs the records; returns false on a bad blob.
int saveEditsBound();
int saveEdits(void* buf, int cap);
bool loadEdits(const void* buf, int bytes);

// Renderer hooks. Chunk coords are cell >> kChunkShift. chunkVersion is 0
// when the chunk is not stored and changes on every edit inside it.
unsigned int chunkVersion(int cx, int cz);
int storedChunks(int* cxs, int* czs, int max);
const Column* storedColumnAt(int ix, int iz);  // nullptr if not stored
// The 32x32 columns of a stored chunk (row-major, z rows), or nullptr.
const Column* chunkColumns(int cx, int cz);
// True once anything may have left air between spans in the chunk.
bool chunkHasGaps(int cx, int cz);
// Cells changed since the last call, as a local box (x0, z0, x1, z1) that
// may reach 3 cells into the neighbours (-3..34); clears it. False when
// nothing changed.
bool takeChunkDirty(int cx, int cz, int* box);
bool pendingChunk();

}  // namespace Terrain
}  // namespace Racer
