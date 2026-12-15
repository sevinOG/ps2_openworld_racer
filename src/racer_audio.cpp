// burn/A1 audio. See racer_audio.hpp.
//
// Why a software mixer: audsrv's ADPCM API can start a sample on a voice but
// cannot change its pitch, stop it or loop it from the EE, and engine loops
// need pitch and volume to follow RPM every frame. So the EE mixes short
// procedural samples (loops with linear-interpolated pitch, one-shots) into
// 22050 Hz 16-bit stereo PCM and streams it with audsrv_play_audio().
// audsrv_play_audio() waits on a semaphore when the IOP ring is full, so each
// frame only sends what audsrv_available() says fits: the game never blocks
// on audio. Cost: ~740 stereo frames mixed per 60 Hz frame, a few voices.
#include "racer_audio.hpp"

#include <audsrv.h>
#include <loadfile.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "racer_adt.hpp"
#include "racer_crane.hpp"
#include "racer_dozer.hpp"
#include "racer_excavator.hpp"
#include "racer_game.hpp"
#include "racer_grader.hpp"
#include "racer_loader.hpp"
#include "racer_skid.hpp"

// Copies of the IRX modules embedded in libtyra (IrxLoader). Loading them
// here, instead of engine->audio.ensureStarted(), avoids starting Tyra's
// audio thread (a 0.5 ms sleep loop that boot stopped for frame timing).
extern unsigned char libsd_irx[];
extern unsigned int size_libsd_irx;
extern unsigned char audsrv_irx[];
extern unsigned int size_audsrv_irx;

namespace Racer {
namespace Audio {

namespace {

constexpr int kRate = 22050;
constexpr float kPi = 3.14159265F;
constexpr int kChunkMax = 2048;          // stereo frames per mix call
constexpr int kTargetAheadFrames = 2600; // ~118 ms queued ahead
constexpr int kMaxAheadFrames = 3600;

bool gReady = false;
bool gTried = false;

// ---------------------------------------------------------------- samples
enum SampleId {
  SDieselBig, SDieselMid, SDieselSmall, SPetrol, SHydro, STrack, SRoll,
  SScrape, SWind, SStep, SDump, SClunk, SBlip, SCount
};
struct Sample {
  const short* data;
  int len;
  bool loop;
};
Sample gSmp[SCount];

constexpr int kLoopLen = 4096;
constexpr int kTrackLen = 4096;
constexpr int kStepLen = 3000;
constexpr int kDumpLen = 9000;
constexpr int kClunkLen = 3600;
constexpr int kBlipLen = 1300;
short bDieselBig[kLoopLen], bDieselMid[kLoopLen], bDieselSmall[kLoopLen], bPetrol[kLoopLen];
short bHydro[kLoopLen], bTrack[kTrackLen], bRoll[kLoopLen], bScrape[kLoopLen], bWind[kLoopLen];
short bStep[kStepLen], bDump[kDumpLen], bClunk[kClunkLen], bBlip[kBlipLen];

unsigned int gRng = 0x2545F491u;
inline float noise() {  // -1..1
  gRng = gRng * 1664525u + 1013904223u;
  return static_cast<float>(gRng >> 8) * (1.0F / 8388608.0F) - 1.0F;
}
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float absf(float v) { return v < 0.0F ? -v : v; }

// Snap a frequency to a whole number of cycles per loop.
float snap(float hz, int len) {
  float cycles = floorf(hz * static_cast<float>(len) / kRate + 0.5F);
  if (cycles < 1.0F) cycles = 1.0F;
  return cycles * static_cast<float>(kRate) / static_cast<float>(len);
}

// Diesel-like loop: firing pulses at fireHz with a knock, a low rumble
// partial, a turbo whine and some mechanical noise. Stored rate kRate.
void synthEngine(short* out, int len, float fireHz, float bright, float turboHz, float noiseAmt) {
  fireHz = snap(fireHz, len);
  const float f0 = snap(fireHz * 0.5F, len);
  turboHz = snap(turboHz, len);
  static float tmp[kLoopLen];
  float lp = 0.0F, lp2 = 0.0F;
  float peak = 1e-6F;
  for (int i = 0; i < len; i++) {
    const float t = static_cast<float>(i) / kRate;
    const float ph = fireHz * t;
    const float frac = ph - floorf(ph);
    // Pulse: sharp attack, exponential decay within each firing.
    float pulse = expf(-frac * 5.0F) * (0.6F + 0.4F * sinf(2.0F * kPi * frac * 3.0F));
    float knock = expf(-frac * 18.0F) * sinf(2.0F * kPi * frac * 9.0F);
    float rumble = 0.35F * sinf(2.0F * kPi * f0 * t) + 0.18F * sinf(2.0F * kPi * 2.0F * f0 * t + 0.7F);
    float turbo = bright * 0.10F * sinf(2.0F * kPi * turboHz * t) * (0.7F + 0.3F * sinf(2.0F * kPi * fireHz * t));
    // Low-passed mechanical noise.
    lp += 0.25F * (noise() - lp);
    lp2 += 0.08F * (lp - lp2);
    float v = pulse * 0.9F + knock * 0.35F * bright + rumble + turbo + lp2 * noiseAmt * 3.0F;
    tmp[i] = v;
    if (absf(v) > peak) peak = absf(v);
  }
  const float g = 24000.0F / peak;
  for (int i = 0; i < len; i++) out[i] = static_cast<short>(tmp[i] * g);
}

void synthHydro(short* out, int len) {
  const float f = snap(1150.0F, len);
  const float beat = snap(7.0F, len);
  float peak = 1e-6F;
  static float tmp[kLoopLen];
  float lp = 0.0F;
  for (int i = 0; i < len; i++) {
    const float t = static_cast<float>(i) / kRate;
    float v = sinf(2.0F * kPi * f * t) + 0.45F * sinf(2.0F * kPi * 2.0F * f * t + 0.3F) +
              0.2F * sinf(2.0F * kPi * 3.0F * f * t) + 0.25F * sinf(2.0F * kPi * f * 0.5F * t);
    v *= 0.85F + 0.15F * sinf(2.0F * kPi * beat * t);
    lp += 0.5F * (noise() - lp);
    v += 0.08F * (noise() - lp);  // hiss
    tmp[i] = v;
    if (absf(v) > peak) peak = absf(v);
  }
  for (int i = 0; i < len; i++) out[i] = static_cast<short>(tmp[i] * 22000.0F / peak);
}

// Track clank loop: metallic link impacts at even spacing plus a low rattle.
void synthTrack(short* out, int len) {
  static float tmp[kTrackLen];
  const int clanks = 8;
  const int spacing = len / clanks;
  for (int i = 0; i < len; i++) tmp[i] = 0.0F;
  float lp = 0.0F;
  for (int c = 0; c < clanks; c++) {
    const int start = c * spacing;
    const float amp = 0.75F + 0.25F * noise();
    const float ring = 1500.0F + 500.0F * noise();
    for (int k = 0; k < spacing; k++) {
      const float t = static_cast<float>(k) / kRate;
      float v = expf(-t * 90.0F) * (sinf(2.0F * kPi * ring * t) + 0.6F * sinf(2.0F * kPi * ring * 1.47F * t));
      v += expf(-t * 50.0F) * 0.8F * noise();
      v += expf(-t * 30.0F) * 0.5F * sinf(2.0F * kPi * 180.0F * t);
      tmp[start + k] += amp * v;
    }
  }
  float peak = 1e-6F;
  for (int i = 0; i < len; i++) {
    lp += 0.1F * (noise() - lp);
    tmp[i] += 0.25F * lp;
    if (absf(tmp[i]) > peak) peak = absf(tmp[i]);
  }
  for (int i = 0; i < len; i++) out[i] = static_cast<short>(tmp[i] * 24000.0F / peak);
}

// Tyre / snow roll: band-limited noise with slow crunch.
void synthRoll(short* out, int len) {
  static float tmp[kLoopLen];
  float lp = 0.0F, hp = 0.0F;
  float peak = 1e-6F;
  for (int i = 0; i < len; i++) {
    const float n = noise();
    lp += 0.35F * (n - lp);
    hp += 0.05F * (lp - hp);
    tmp[i] = lp - hp;
    if (absf(tmp[i]) > peak) peak = absf(tmp[i]);
  }
  // Crossfade the loop seam.
  const int xf = 256;
  for (int i = 0; i < xf; i++) {
    const float a = static_cast<float>(i) / xf;
    tmp[len - xf + i] = tmp[len - xf + i] * (1.0F - a) + tmp[i] * a;
  }
  for (int i = 0; i < len; i++) out[i] = static_cast<short>(tmp[i] * 22000.0F / peak);
}

// Scrape: gritty band noise with grain impulses.
void synthScrape(short* out, int len) {
  static float tmp[kLoopLen];
  float lp = 0.0F, hp = 0.0F, grain = 0.0F;
  float peak = 1e-6F;
  for (int i = 0; i < len; i++) {
    const float n = noise();
    lp += 0.6F * (n - lp);
    hp += 0.15F * (lp - hp);
    grain *= 0.995F;
    if (noise() > 0.985F) grain = 0.6F + 0.4F * absf(noise());
    tmp[i] = (lp - hp) * (0.6F + grain) + grain * 0.3F * sinf(2.0F * kPi * 2300.0F * i / kRate);
    if (absf(tmp[i]) > peak) peak = absf(tmp[i]);
  }
  const int xf = 256;
  for (int i = 0; i < xf; i++) {
    const float a = static_cast<float>(i) / xf;
    tmp[len - xf + i] = tmp[len - xf + i] * (1.0F - a) + tmp[i] * a;
  }
  for (int i = 0; i < len; i++) out[i] = static_cast<short>(tmp[i] * 22000.0F / peak);
}

void synthWind(short* out, int len) {
  static float tmp[kLoopLen];
  float a = 0.0F, b = 0.0F, c = 0.0F;
  float peak = 1e-6F;
  const float gust = snap(0.35F, len);
  for (int i = 0; i < len; i++) {
    const float n = noise();
    a += 0.03F * (n - a);
    b += 0.06F * (a - b);
    c += 0.2F * (b - c);
    const float t = static_cast<float>(i) / kRate;
    tmp[i] = c * (0.75F + 0.25F * sinf(2.0F * kPi * gust * t));
    if (absf(tmp[i]) > peak) peak = absf(tmp[i]);
  }
  const int xf = 512;
  for (int i = 0; i < xf; i++) {
    const float k = static_cast<float>(i) / xf;
    tmp[len - xf + i] = tmp[len - xf + i] * (1.0F - k) + tmp[i] * k;
  }
  for (int i = 0; i < len; i++) out[i] = static_cast<short>(tmp[i] * 22000.0F / peak);
}

// Footstep in snow: soft crunch, two quick compressions.
void synthStep(short* out, int len) {
  float lp = 0.0F, hp = 0.0F;
  float peak = 1e-6F;
  static float tmp[kStepLen];
  for (int i = 0; i < len; i++) {
    const float t = static_cast<float>(i) / kRate;
    float env = expf(-t * 28.0F);
    if (t > 0.035F) env += 0.6F * expf(-(t - 0.035F) * 40.0F);
    const float n = noise();
    lp += 0.45F * (n - lp);
    hp += 0.12F * (lp - hp);
    tmp[i] = env * ((lp - hp) * 1.2F + 0.25F * expf(-t * 60.0F) * sinf(2.0F * kPi * 140.0F * t));
    if (absf(tmp[i]) > peak) peak = absf(tmp[i]);
  }
  for (int i = 0; i < len; i++) out[i] = static_cast<short>(tmp[i] * 22000.0F / peak);
}

// Dump: low thud plus a falling cascade of material.
void synthDump(short* out, int len) {
  float lp = 0.0F, hp = 0.0F;
  float peak = 1e-6F;
  static float tmp[kDumpLen];
  for (int i = 0; i < len; i++) {
    const float t = static_cast<float>(i) / kRate;
    float thud = expf(-t * 14.0F) * sinf(2.0F * kPi * (70.0F - 30.0F * t) * t);
    float cascade = 0.0F;
    if (t > 0.05F) {
      const float u = t - 0.05F;
      cascade = (1.0F - expf(-u * 20.0F)) * expf(-u * 4.5F);
    }
    const float n = noise();
    lp += 0.3F * (n - lp);
    hp += 0.04F * (lp - hp);
    float grain = noise() > 0.97F ? 1.5F : 1.0F;
    tmp[i] = 1.1F * thud + cascade * grain * (lp - hp) * 2.0F;
    if (absf(tmp[i]) > peak) peak = absf(tmp[i]);
  }
  for (int i = 0; i < len; i++) out[i] = static_cast<short>(tmp[i] * 24000.0F / peak);
}

// Door / seat clunk.
void synthClunk(short* out, int len) {
  float lp = 0.0F;
  float peak = 1e-6F;
  static float tmp[kClunkLen];
  for (int i = 0; i < len; i++) {
    const float t = static_cast<float>(i) / kRate;
    lp += 0.3F * (noise() - lp);
    float v = expf(-t * 35.0F) * (sinf(2.0F * kPi * 110.0F * t) + 0.5F * lp * 2.0F);
    if (t > 0.06F) v += 0.5F * expf(-(t - 0.06F) * 60.0F) * sinf(2.0F * kPi * 190.0F * (t - 0.06F));
    tmp[i] = v;
    if (absf(v) > peak) peak = absf(v);
  }
  for (int i = 0; i < len; i++) out[i] = static_cast<short>(tmp[i] * 22000.0F / peak);
}

void synthBlip(short* out, int len) {
  for (int i = 0; i < len; i++) {
    const float t = static_cast<float>(i) / kRate;
    const float env = (t < 0.003F ? t / 0.003F : expf(-(t - 0.003F) * 60.0F));
    out[i] = static_cast<short>(env * 18000.0F * sinf(2.0F * kPi * 1320.0F * t));
  }
}

void buildSamples() {
  // Base firing rates: big slow diesel (dozer, excavator), mid (loader,
  // grader, crane, ADT), small (skid), petrol ute.
  synthEngine(bDieselBig, kLoopLen, 30.0F, 0.7F, 1250.0F, 0.10F);
  synthEngine(bDieselMid, kLoopLen, 40.0F, 0.9F, 1600.0F, 0.10F);
  synthEngine(bDieselSmall, kLoopLen, 52.0F, 1.1F, 1900.0F, 0.12F);
  synthEngine(bPetrol, kLoopLen, 36.0F, 1.4F, 0.0F, 0.05F);
  synthHydro(bHydro, kLoopLen);
  synthTrack(bTrack, kTrackLen);
  synthRoll(bRoll, kLoopLen);
  synthScrape(bScrape, kLoopLen);
  synthWind(bWind, kLoopLen);
  synthStep(bStep, kStepLen);
  synthDump(bDump, kDumpLen);
  synthClunk(bClunk, kClunkLen);
  synthBlip(bBlip, kBlipLen);
  gSmp[SDieselBig] = {bDieselBig, kLoopLen, true};
  gSmp[SDieselMid] = {bDieselMid, kLoopLen, true};
  gSmp[SDieselSmall] = {bDieselSmall, kLoopLen, true};
  gSmp[SPetrol] = {bPetrol, kLoopLen, true};
  gSmp[SHydro] = {bHydro, kLoopLen, true};
  gSmp[STrack] = {bTrack, kTrackLen, true};
  gSmp[SRoll] = {bRoll, kLoopLen, true};
  gSmp[SScrape] = {bScrape, kLoopLen, true};
  gSmp[SWind] = {bWind, kLoopLen, true};
  gSmp[SStep] = {bStep, kStepLen, false};
  gSmp[SDump] = {bDump, kDumpLen, false};
  gSmp[SClunk] = {bClunk, kClunkLen, false};
  gSmp[SBlip] = {bBlip, kBlipLen, false};
}

// ---------------------------------------------------------------- voices
struct Voice {
  int smp = -1;
  float pos = 0.0F;
  float rate = 1.0F;     // playback step
  float vol = 0.0F;      // current
  float target = 0.0F;   // per-frame target
  float gain = 1.0F;     // fixed voice gain
  bool on = false;
};
enum LoopVoice { VEngine, VHydro, VTrack, VRoll, VScrape, VWind, VLoopCount };
enum OneVoice { OStep, ODump, OClunk, OBlip, OCount };
Voice gLoop[VLoopCount];
Voice gOne[OCount];

void setLoop(int v, int smp, float gain) {
  gLoop[v].smp = smp;
  gLoop[v].gain = gain;
  gLoop[v].pos = 0.0F;
  gLoop[v].vol = 0.0F;
  gLoop[v].target = 0.0F;
  gLoop[v].on = true;
}

void trigger(int o, int smp, float vol, float rate) {
  Voice& v = gOne[o];
  v.smp = smp;
  v.pos = 0.0F;
  v.rate = rate;
  v.vol = vol;
  v.on = true;
}

inline float sampleAt(const Voice& v) {
  const Sample& s = gSmp[v.smp];
  int i = static_cast<int>(v.pos);
  if (i >= s.len) return 0.0F;
  int j = i + 1;
  if (j >= s.len) j = s.loop ? 0 : i;
  const float f = v.pos - static_cast<float>(i);
  return (static_cast<float>(s.data[i]) * (1.0F - f) + static_cast<float>(s.data[j]) * f) * (1.0F / 32768.0F);
}

short gMix[kChunkMax * 2] __attribute__((aligned(64)));

void mixChunk(int frames) {
  // Volume smoothing across the chunk.
  const float kSmooth = 1.0F - expf(-1.0F / (0.06F * kRate));
  float step[VLoopCount];
  for (int v = 0; v < VLoopCount; v++) step[v] = (gLoop[v].target - gLoop[v].vol) / static_cast<float>(frames > 0 ? frames : 1);
  (void)kSmooth;
  for (int n = 0; n < frames; n++) {
    float acc = 0.0F;
    for (int v = 0; v < VLoopCount; v++) {
      Voice& o = gLoop[v];
      o.vol += step[v];
      if (!o.on || o.smp < 0) continue;
      if (o.vol > 0.0005F) acc += sampleAt(o) * o.vol * o.gain;
      o.pos += o.rate;
      const int len = gSmp[o.smp].len;
      while (o.pos >= static_cast<float>(len)) o.pos -= static_cast<float>(len);
    }
    for (int v = 0; v < OCount; v++) {
      Voice& o = gOne[v];
      if (!o.on || o.smp < 0) continue;
      acc += sampleAt(o) * o.vol;
      o.pos += o.rate;
      if (o.pos >= static_cast<float>(gSmp[o.smp].len)) o.on = false;
    }
    acc *= static_cast<float>(kMasterVolume) * 0.01F;
    // Soft clip.
    if (acc > 1.0F || acc < -1.0F) acc = acc > 0.0F ? 1.0F : -1.0F;
    else acc = 1.5F * acc - 0.5F * acc * acc * acc;
    const short s = static_cast<short>(acc * 32000.0F);
    gMix[2 * n] = s;
    gMix[2 * n + 1] = s;
  }
}

// ---------------------------------------------------------------- state
struct Prev {
  bool valid = false;
  int seat = -1;
  float impl[6] = {};
  float walkPhase = 0.0F;
  float px = 0.0F, pz = 0.0F;
  int stepSide = 0;
} gPrev;
float gRpm = 0.0F;       // smoothed 0..1
float gScrape = 0.0F;    // smoothed scrape level
float gHyd = 0.0F;
int gFrames = 0;
int gUnderruns = 0;
int gLastQueued = 0;
float gSentFrames = 0.0F;
bool gKicked = false;

}  // namespace

void init() {
  if (gTried) return;
  gTried = true;
  int ret = 0;
  int id = SifExecModuleBuffer(libsd_irx, size_libsd_irx, 0, nullptr, &ret);
  if (id < 0) {
    printf("AUDIO libsd load failed (%d); running silent\n", id);
    return;
  }
  id = SifExecModuleBuffer(audsrv_irx, size_audsrv_irx, 0, nullptr, &ret);
  if (id < 0) {
    printf("AUDIO audsrv load failed (%d); running silent\n", id);
    return;
  }
  ret = audsrv_init();
  if (ret != 0) {
    printf("AUDIO audsrv_init failed (%d); running silent\n", ret);
    return;
  }
  audsrv_fmt_t fmt;
  fmt.freq = kRate;
  fmt.bits = 16;
  fmt.channels = 2;
  ret = audsrv_set_format(&fmt);
  if (ret != 0) {
    printf("AUDIO set_format failed (%d); running silent\n", ret);
    return;
  }
  audsrv_set_volume(MAX_VOLUME);
  buildSamples();
  setLoop(VEngine, SDieselMid, 0.55F);
  setLoop(VHydro, SHydro, 0.16F);
  setLoop(VTrack, STrack, 0.30F);
  setLoop(VRoll, SRoll, 0.22F);
  setLoop(VScrape, SScrape, 0.45F);
  setLoop(VWind, SWind, 0.16F);
  gReady = true;
  printf("AUDIO ready: audsrv stream %d Hz 16-bit stereo, master %d, ring %d bytes free\n", kRate,
         kMasterVolume, audsrv_available());
}

bool ready() { return gReady; }

void update(const RacerGame& g, float dt) {
  if (!gReady) return;
  if (dt <= 0.0F) dt = 1.0F / 60.0F;
  const int seat = g.inCar ? 1 : g.inLoader ? 2 : g.inExcav ? 3 : g.inDozer ? 4
                 : g.inSkid ? 5 : g.inGrader ? 6 : g.inCrane ? 7 : g.inAdt ? 8 : 0;
  const bool seated = seat != 0;
  const float kD = 1.0F / 60.0F;  // deltas are per presented frame; normalise loosely

  // ---- engine
  int engSmp = SDieselMid;
  float speed = 0.0F;       // ground speed, m/s
  float throttle = 0.0F;    // 0..1
  float load = 0.0F;        // 0..1 extra load (digging / pushing)
  float hyd = 0.0F;         // 0..1 implement motion
  float trackSpeed = 0.0F;  // tracked machines
  bool tracked = false;
  float cutG = 0.0F;
  float dumpG = 0.0F;
  float impl[6] = {0, 0, 0, 0, 0, 0};
  bool stalled = false;
  switch (seat) {
    case 1:
      engSmp = SPetrol;
      speed = absf(g.carSpeed);
      throttle = clampf(speed / 18.0F, 0.0F, 1.0F);
      break;
    case 2:
      engSmp = SDieselMid;
      speed = absf(g.loader.speed);
      throttle = clampf(speed / 6.0F, 0.0F, 1.0F);
      load = clampf(static_cast<float>(g.loader.cutThisFrameG) / 3000.0F, 0.0F, 1.0F);
      cutG = static_cast<float>(g.loader.cutThisFrameG);
      dumpG = static_cast<float>(g.loader.dumpedThisFrameG);
      impl[0] = g.loader.lift; impl[1] = g.loader.tilt;
      break;
    case 3:
      engSmp = SDieselBig;
      speed = 0.5F * (absf(g.excav.trackV[0]) + absf(g.excav.trackV[1]));
      throttle = clampf(speed / 3.0F, 0.0F, 1.0F);
      tracked = true;
      trackSpeed = speed + 0.5F * absf(g.excav.trackV[0] - g.excav.trackV[1]);
      cutG = static_cast<float>(g.excav.cutThisFrameG);
      dumpG = static_cast<float>(g.excav.dumpedThisFrameG);
      load = clampf(cutG / 3000.0F, 0.0F, 1.0F);
      impl[0] = g.excav.q1; impl[1] = g.excav.q2; impl[2] = g.excav.q3; impl[3] = g.excav.swing;
      break;
    case 4:
      engSmp = SDieselBig;
      speed = absf(g.dozer.groundV);
      throttle = clampf(speed / 3.0F, 0.0F, 1.0F);
      tracked = true;
      trackSpeed = 0.5F * (absf(g.dozer.trackV[0]) + absf(g.dozer.trackV[1]));
      cutG = static_cast<float>(g.dozer.cutThisFrameG + g.dozer.ripThisFrameG);
      dumpG = static_cast<float>(g.dozer.dropThisFrameG);
      load = clampf(g.dozer.loadM3 / 3.0F + cutG / 4000.0F, 0.0F, 1.0F);
      stalled = g.dozer.stalled;
      impl[0] = g.dozer.bladeH; impl[1] = g.dozer.tiltM; impl[2] = g.dozer.ripD;
      break;
    case 5:
      engSmp = SDieselSmall;
      speed = absf(g.skid.groundV);
      throttle = clampf(speed / 3.5F, 0.0F, 1.0F);
      tracked = true;
      trackSpeed = 0.5F * (absf(g.skid.trackV[0]) + absf(g.skid.trackV[1]));
      cutG = static_cast<float>(g.skid.cutThisFrameG);
      dumpG = static_cast<float>(g.skid.dumpThisFrameG + g.skid.dropThisFrameG);
      load = clampf(cutG / 2000.0F, 0.0F, 1.0F);
      stalled = g.skid.stalled;
      impl[0] = g.skid.armH; impl[1] = g.skid.curl; impl[2] = g.skid.angle;
      break;
    case 6:
      engSmp = SDieselMid;
      speed = absf(g.grader.v);
      throttle = clampf(speed / 6.0F, 0.0F, 1.0F);
      cutG = static_cast<float>(g.grader.cutThisFrameG + g.grader.wingCutThisFrameG);
      dumpG = static_cast<float>(g.grader.dropThisFrameG);
      load = clampf(cutG / 3000.0F, 0.0F, 1.0F);
      impl[0] = g.grader.bladeH; impl[1] = g.grader.tilt; impl[2] = g.grader.circle; impl[3] = g.grader.wingH;
      break;
    case 7:
      engSmp = SDieselMid;
      speed = absf(g.crane.v);
      throttle = clampf(speed / 6.0F, 0.0F, 1.0F);
      impl[0] = g.crane.slew; impl[1] = g.crane.elev; impl[2] = g.crane.ext; impl[3] = g.crane.rope;
      impl[4] = g.crane.beam; impl[5] = g.crane.jack;
      break;
    case 8:
      engSmp = SDieselMid;
      speed = absf(g.adt.speed);
      throttle = clampf(speed / 8.0F, 0.0F, 1.0F);
      dumpG = static_cast<float>(g.adt.dumpedThisFrameG);
      impl[0] = g.adt.hoist;
      break;
    default:
      break;
  }

  const bool sameSeat = gPrev.valid && gPrev.seat == seat;
  if (seated && sameSeat) {
    float d = 0.0F;
    for (int i = 0; i < 6; i++) d += absf(impl[i] - gPrev.impl[i]);
    // Normalise: joint angles in rad, heights in m; ~0.01 per frame is motion.
    hyd = clampf(d / (dt / kD) / 0.03F, 0.0F, 1.0F);
  }
  gHyd += (hyd - gHyd) * 0.15F;

  // RPM: idle 0, rises with speed, implement use and digging load.
  float rpmT = 0.0F;
  if (seated) {
    rpmT = 0.18F + 0.62F * throttle + 0.15F * gHyd + 0.2F * load;
    if (seat == 1) rpmT = 0.12F + 0.85F * throttle;
    if (stalled) rpmT *= 0.6F;
    rpmT = clampf(rpmT, 0.0F, 1.15F);
  }
  gRpm += (rpmT - gRpm) * (rpmT > gRpm ? 0.08F : 0.04F);

  Voice& eng = gLoop[VEngine];
  if (eng.smp != engSmp) {
    eng.smp = engSmp;
  }
  if (seated || gRpm > 0.02F) {
    eng.target = seated ? 0.35F + 0.45F * gRpm + 0.1F * load : 0.0F;
    float pitch = 0.75F + 0.85F * gRpm;
    if (seat == 1) pitch = 0.7F + 1.3F * gRpm;
    eng.rate = pitch;
  } else {
    eng.target = 0.0F;
  }

  // Hydraulics.
  gLoop[VHydro].target = seated && seat != 1 ? gHyd * (0.6F + 0.4F * gRpm) : 0.0F;
  gLoop[VHydro].rate = 0.85F + 0.35F * gRpm + 0.15F * gHyd;

  // Tracks / tyres.
  gLoop[VTrack].target = tracked ? clampf(trackSpeed / 2.5F, 0.0F, 1.0F) : 0.0F;
  gLoop[VTrack].rate = 0.35F + 0.45F * clampf(trackSpeed / 3.0F, 0.0F, 1.5F);
  float rollSpeed = seated && !tracked ? speed : 0.0F;
  if (!seated) {
    const float dx = g.playerPos.x - gPrev.px, dz = g.playerPos.z - gPrev.pz;
    const float d = sqrtf(dx * dx + dz * dz);
    if (gPrev.valid && d < 1.5F) rollSpeed = 0.0F;  // walking has footsteps instead
  }
  gLoop[VRoll].target = clampf(rollSpeed / 8.0F, 0.0F, 1.0F);
  gLoop[VRoll].rate = 0.8F + 0.5F * clampf(rollSpeed / 10.0F, 0.0F, 1.0F);

  // Scrape / digging.
  float scrapeT = 0.0F;
  if (seated && cutG > 0.0F) scrapeT = clampf(0.35F + cutG / 2500.0F, 0.0F, 1.0F) * clampf(0.4F + speed / 2.0F, 0.4F, 1.0F);
  if (seated && (seat == 4 || seat == 5 || seat == 2 || seat == 6) && speed > 0.3F) {
    // Pushing a load along without cutting still scrapes a little.
    float pushed = seat == 4 ? g.dozer.loadM3 : seat == 5 ? g.skid.loadM3 : seat == 6 ? g.grader.loadM3 : g.loader.loadM3;
    if (pushed > 0.05F) scrapeT = scrapeT > 0.25F ? scrapeT : 0.25F;
  }
  gScrape += (scrapeT - gScrape) * 0.2F;
  gLoop[VScrape].target = gScrape;
  gLoop[VScrape].rate = 0.8F + 0.4F * clampf(speed / 3.0F, 0.0F, 1.0F);

  // Dump.
  if (seated && sameSeat && dumpG > 1500.0F) {
    if (!gOne[ODump].on) trigger(ODump, SDump, clampf(0.45F + dumpG / 20000.0F, 0.45F, 0.9F), 0.9F + 0.2F * noise());
  }

  // Footsteps: one per half walk cycle of the robot's own walk phase.
  if (!seated && gPrev.valid && !g.atBench) {
    const float ph = g.robotWalkPhase;
    const float a = floorf(gPrev.walkPhase / kPi), b = floorf(ph / kPi);
    const float dx = g.playerPos.x - gPrev.px, dz = g.playerPos.z - gPrev.pz;
    const float d = sqrtf(dx * dx + dz * dz);
    if (b != a && d > 0.002F && d < 1.5F && g.robotSpeed > 0.3F) {
      gPrev.stepSide ^= 1;
      trigger(OStep, SStep, 0.55F, (gPrev.stepSide ? 1.06F : 0.95F) + 0.05F * noise());
    }
  }

  // Seat change clunk.
  if (gPrev.valid && gPrev.seat != seat) trigger(OClunk, SClunk, 0.6F, 1.0F);

  // Wind: always, a little quieter in a cab.
  gLoop[VWind].target = seated ? 0.45F : 1.0F;

  // ---- stream
  const int queuedBytes = audsrv_queued();
  const int queuedFrames = queuedBytes / 4;
  gLastQueued = queuedFrames;
  if (gKicked && queuedFrames < 64) gUnderruns++;
  int want = static_cast<int>(dt * kRate + 0.5F);
  // Keep the queue near the target: small corrections avoid drift.
  if (gKicked) {
    if (queuedFrames < kTargetAheadFrames - 400) want += 128;
    else if (queuedFrames > kTargetAheadFrames + 400) want -= 128;
  } else {
    want = kTargetAheadFrames;
  }
  if (queuedFrames + want > kMaxAheadFrames) want = kMaxAheadFrames - queuedFrames;
  const int availFrames = audsrv_available() / 4;
  if (want > availFrames) want = availFrames;
  while (want > 0) {
    const int n = want > kChunkMax ? kChunkMax : want;
    mixChunk(n);
    const int sent = audsrv_play_audio(reinterpret_cast<const char*>(gMix), n * 4);
    if (sent <= 0) break;
    gKicked = true;
    gSentFrames += static_cast<float>(sent / 4);
    want -= n;
  }

  gPrev.valid = true;
  gPrev.seat = seat;
  for (int i = 0; i < 6; i++) gPrev.impl[i] = impl[i];
  gPrev.walkPhase = g.robotWalkPhase;
  gPrev.px = g.playerPos.x;
  gPrev.pz = g.playerPos.z;

  gFrames++;
  if (gFrames % 120 == 0) {
    printf("AUDIO f=%d seat=%d rpm=%.2f hyd=%.2f scrape=%.2f spd=%.2f queued=%d underruns=%d eng=%.2f trk=%.2f\n",
           gFrames, seat, gRpm, gHyd, gScrape, speed, queuedFrames, gUnderruns, eng.vol, gLoop[VTrack].vol);
  }
}

}  // namespace Audio
}  // namespace Racer
