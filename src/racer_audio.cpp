// burn/A1 audio. See racer_audio.hpp.
//
// Why a software mixer: audsrv's ADPCM API can start a sample on a voice but
// cannot change its pitch, stop it or loop it from the EE, and engine loops
// need pitch and volume to follow RPM every frame. So the EE mixes short
// procedural samples (loops with linear-interpolated pitch, one-shots) into
// 22050 Hz 16-bit stereo PCM and streams it with audsrv_play_audio().
// audsrv_play_audio() waits on a semaphore when the IOP ring is full, so each
// frame only sends what audsrv_available() says fits: the game never blocks
// on audio. Cost: ~370 stereo frames mixed per 60 Hz frame, a few voices;
// a1-perf: voice-outer mixing with 16.16 fixed-point phase and silent loops
// skipped took the mix from ~0.84 to ~0.29 ms a frame (dozer away bench).
#include "racer_audio.hpp"

#if !RACER_AUDIO

namespace Racer {
namespace Audio {
void init() {}
bool ready() { return false; }
void update(const RacerGame&, float) {}
void silence() {}
}  // namespace Audio
}  // namespace Racer

#else

#include "racer_buggy_audio_samples.hpp"
#include "racer_buggy_collision.hpp"

#include <audsrv.h>
#include <loadfile.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "racer_adt.hpp"
#include "racer_crane.hpp"
#include "racer_dozer.hpp"
#include "racer_excavator.hpp"
#include "racer_buggy_hud.hpp"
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
  SScrape, SWind, SStep, SDump, SClunk, SBlip, SBeep, SStart, SStop, SCount
};
enum SampleIdBuggy { SEngLow = SCount, SEngMid, SEngHigh, SSlip, SLand, SBump, SBuggyCount };
struct Sample {
  const short* data;
  int len;
  bool loop;
};
Sample gSmp[SBuggyCount];

constexpr int kLoopLen = 4096;
constexpr int kWindLen = 57344;  // 2.6 s ambience loop (phase is 16.16 in 32 bits: len must stay < 65536)
constexpr int kWindXf = 4096;
constexpr int kTrackLen = 4096;
constexpr int kStepLen = 3000;
constexpr int kDumpLen = 9000;
constexpr int kClunkLen = 3600;
constexpr int kBlipLen = 1300;
constexpr int kBeepLen = 9922;   // 0.45 s, half on / half off
constexpr int kStartLen = 33075; // 1.5 s
constexpr int kStopLen = 24255;  // 1.1 s
short bDieselBig[kLoopLen], bDieselMid[kLoopLen], bDieselSmall[kLoopLen], bPetrol[kLoopLen];
short bHydro[kLoopLen], bTrack[kTrackLen], bRoll[kLoopLen], bScrape[kLoopLen];
short bWind[kWindLen];
short bStep[kStepLen], bDump[kDumpLen], bClunk[kClunkLen], bBlip[kBlipLen];
short bBeep[kBeepLen], bStart[kStartLen], bStop[kStopLen];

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
    float rumble = 0.35F * sinf(2.0F * kPi * f0 * t) + 0.18F * sinf(2.0F * kPi * 2.0F * f0 * t + 0.7F) +
                   0.10F * sinf(2.0F * kPi * 3.0F * f0 * t + 1.3F) + 0.06F * sinf(2.0F * kPi * 6.0F * f0 * t);
    // Combustion knock: a short burst of a few hundred Hz to ~1 kHz after each firing.
    const float kn = expf(-frac * 12.0F);
    knock += kn * (0.5F * sinf(2.0F * kPi * frac * 17.0F) + 0.3F * sinf(2.0F * kPi * frac * 29.0F + 0.5F));
    // Valve train / injector tick on each firing.
    const float tick = expf(-frac * 60.0F) * sinf(2.0F * kPi * frac * 71.0F) * 0.25F;
    float turbo = bright * 0.16F * (sinf(2.0F * kPi * turboHz * t) + 0.35F * sinf(2.0F * kPi * 2.0F * turboHz * t)) *
                  (0.7F + 0.3F * sinf(2.0F * kPi * fireHz * t));
    // Low-passed mechanical noise.
    lp += 0.25F * (noise() - lp);
    lp2 += 0.08F * (lp - lp2);
    float v = pulse * 0.9F + knock * 0.35F * bright + rumble + turbo + tick * bright + lp2 * noiseAmt * 3.0F;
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

// Wind / ambience: low-passed noise with slow gusts. The old loop was only
// 4096 samples (0.186 s) and its crossfade blended the tail toward tmp[i]
// so the last sample ended near tmp[xf-1] and jumped back to tmp[0]: a click
// ~5.4 times a second ("rhythmic tapping"). Now a 2.6 s loop, with the seam
// made by blending the samples that continue past the loop end into the
// start, so the wrap is continuous, and three gust cycles with whole
// numbers of cycles per loop (coprime counts) so the envelope does not
// repeat inside the loop.
void synthWind(short* out, int len) {
  static float tmp[kWindLen + kWindXf];
  float a = 0.0F, b = 0.0F, c = 0.0F;
  float peak = 1e-6F;
  const float fl = static_cast<float>(len);
  const float g1 = 3.0F * kRate / fl;   // 3 cycles / loop (~2 s)
  const float g2 = 7.0F * kRate / fl;   // 7 cycles / loop
  const float g3 = 11.0F * kRate / fl;  // 11 cycles / loop
  for (int i = 0; i < len + kWindXf; i++) {
    const float n = noise();
    a += 0.03F * (n - a);
    b += 0.06F * (a - b);
    c += 0.2F * (b - c);
    const float t = static_cast<float>(i) / kRate;
    const float gust = 0.70F + 0.14F * sinf(2.0F * kPi * g1 * t + 0.7F) +
                       0.10F * sinf(2.0F * kPi * g2 * t + 2.1F) +
                       0.06F * sinf(2.0F * kPi * g3 * t + 4.0F);
    tmp[i] = c * gust;
  }
  // Seam: out[len-1] is tmp[len-1]; the next sample played is out[0], which
  // starts as tmp[len] (its natural continuation) and fades into tmp[0].
  for (int i = 0; i < kWindXf; i++) {
    const float k = static_cast<float>(i) / kWindXf;
    tmp[i] = tmp[len + i] * (1.0F - k) + tmp[i] * k;
  }
  for (int i = 0; i < len; i++)
    if (absf(tmp[i]) > peak) peak = absf(tmp[i]);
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


// Reverse beeper: 1 kHz tone, 0.225 s on, 0.225 s off.
void synthBeep(short* out, int len) {
  const int half = len / 2;
  for (int i = 0; i < len; i++) {
    const float t = static_cast<float>(i) / kRate;
    float v = 0.0F;
    if (i < half) {
      const float ph = 1000.0F * t;
      v = sinf(2.0F * kPi * ph) + 0.33F * sinf(2.0F * kPi * 3.0F * ph) + 0.2F * sinf(2.0F * kPi * 5.0F * ph);
      const float inOn = static_cast<float>(i) / kRate, toEnd = static_cast<float>(half - i) / kRate;
      v *= clampf(inOn / 0.004F, 0.0F, 1.0F) * clampf(toEnd / 0.004F, 0.0F, 1.0F);
    }
    out[i] = static_cast<short>(v * 9000.0F);
  }
}

// Engine start: starter motor whir (rising whine + cranking), catches,
// settles to idle. Engine stop: firings slow down and die, then a shudder.
void synthStart(short* out, int len) {
  static float tmp[kStartLen];
  float ph = 0.0F, firePh = 0.0F, lp = 0.0F;
  float peak = 1e-6F;
  for (int i = 0; i < len; i++) {
    const float t = static_cast<float>(i) / kRate;
    float v = 0.0F;
    if (t < 0.75F) {
      firePh += 9.0F / kRate;
      const float fr = firePh - floorf(firePh);
      ph += (650.0F + 500.0F * t) / kRate;
      lp += 0.4F * (noise() - lp);
      const float env = clampf(t / 0.05F, 0.0F, 1.0F);
      v = env * (0.55F * sinf(2.0F * kPi * ph) + 0.25F * sinf(2.0F * kPi * 2.0F * ph) +
                 0.35F * expf(-fr * 6.0F) * lp * 3.0F + 0.15F * lp);
    } else {
      const float u = t - 0.75F;
      const float fireHz = 34.0F + 22.0F * expf(-u * 6.0F);
      firePh += fireHz / kRate;
      const float fr = firePh - floorf(firePh);
      lp += 0.2F * (noise() - lp);
      const float env = clampf(u / 0.03F, 0.0F, 1.0F);
      v = env * (expf(-fr * 5.0F) * 0.9F + 0.3F * sinf(2.0F * kPi * fireHz * 0.5F * t) +
                 expf(-fr * 14.0F) * 0.3F * sinf(2.0F * kPi * fr * 11.0F) + lp * 0.4F);
      if (u < 0.08F) v += (1.0F - u / 0.08F) * 0.5F * noise();
    }
    tmp[i] = v;
    if (absf(v) > peak) peak = absf(v);
  }
  const int fade = 2000;
  for (int i = 0; i < fade; i++) tmp[len - fade + i] *= 1.0F - static_cast<float>(i) / fade;
  for (int i = 0; i < len; i++) out[i] = static_cast<short>(tmp[i] * 22000.0F / peak);
}

void synthStop(short* out, int len) {
  static float tmp[kStopLen];
  float firePh = 0.0F, lp = 0.0F;
  float peak = 1e-6F;
  for (int i = 0; i < len; i++) {
    const float t = static_cast<float>(i) / kRate;
    const float fireHz = 30.0F * (1.0F - 0.75F * clampf(t / 0.8F, 0.0F, 1.0F));
    firePh += fireHz / kRate;
    const float fr = firePh - floorf(firePh);
    lp += 0.2F * (noise() - lp);
    float env = t < 0.8F ? 1.0F - 0.5F * t / 0.8F : 0.5F * expf(-(t - 0.8F) * 14.0F);
    float v = env * (expf(-fr * 5.0F) * 0.9F + 0.3F * sinf(2.0F * kPi * fireHz * 0.5F * t) + lp * 0.4F);
    if (t > 0.85F) v += 0.25F * expf(-(t - 0.85F) * 25.0F) * sinf(2.0F * kPi * 90.0F * (t - 0.85F));
    tmp[i] = v;
    if (absf(v) > peak) peak = absf(v);
  }
  for (int i = 0; i < len; i++) out[i] = static_cast<short>(tmp[i] * 22000.0F / peak);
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
  synthWind(bWind, kWindLen);
  synthStep(bStep, kStepLen);
  synthDump(bDump, kDumpLen);
  synthClunk(bClunk, kClunkLen);
  synthBlip(bBlip, kBlipLen);
  synthBeep(bBeep, kBeepLen);
  synthStart(bStart, kStartLen);
  synthStop(bStop, kStopLen);
  gSmp[SDieselBig] = {bDieselBig, kLoopLen, true};
  gSmp[SDieselMid] = {bDieselMid, kLoopLen, true};
  gSmp[SDieselSmall] = {bDieselSmall, kLoopLen, true};
  gSmp[SPetrol] = {bPetrol, kLoopLen, true};
  gSmp[SHydro] = {bHydro, kLoopLen, true};
  gSmp[STrack] = {bTrack, kTrackLen, true};
  gSmp[SRoll] = {bRoll, kLoopLen, true};
  gSmp[SScrape] = {bScrape, kLoopLen, true};
  gSmp[SWind] = {bWind, kWindLen, true};
  gSmp[SStep] = {bStep, kStepLen, false};
  gSmp[SDump] = {bDump, kDumpLen, false};
  gSmp[SClunk] = {bClunk, kClunkLen, false};
  gSmp[SBlip] = {bBlip, kBlipLen, false};
  gSmp[SBeep] = {bBeep, kBeepLen, true};
  gSmp[SStart] = {bStart, kStartLen, false};
  gSmp[SStop] = {bStop, kStopLen, false};
  gSmp[SEngLow] = {BuggyAudio::kEngLow, BuggyAudio::kEngLowLen, true};
  gSmp[SEngMid] = {BuggyAudio::kEngMid, BuggyAudio::kEngMidLen, true};
  gSmp[SEngHigh] = {BuggyAudio::kEngHigh, BuggyAudio::kEngHighLen, true};
  gSmp[SSlip] = {BuggyAudio::kSlip, BuggyAudio::kSlipLen, true};
  gSmp[SLand] = {BuggyAudio::kLand, BuggyAudio::kLandLen, false};
  gSmp[SBump] = {BuggyAudio::kBump, BuggyAudio::kBumpLen, false};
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
enum LoopVoice { VEngine, VHydro, VTrack, VRoll, VScrape, VWind, VBeep, VEngLow, VEngMid, VEngHigh, VSlip, VLoopCount };
enum OneVoice { OStep, ODump, OEngine, OClunk, OBlip, OLand, OBump, OCount };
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

short gMix[kChunkMax * 2] __attribute__((aligned(64)));
float gAcc[kChunkMax] __attribute__((aligned(64)));

// Adds one voice into gAcc over the chunk. 16.16 fixed-point phase, voice
// outer / sample inner, so a silent voice costs nothing per sample (burn/A1
// perf: the per-sample voice loop with float phase cost ~1 ms a frame).
// gain0 -> gain1 is the linear volume ramp across the chunk. Returns false
// when a one-shot ran off its end.
bool addVoice(Voice& o, int frames, float gain0, float gain1, bool render) {
  const Sample& s = gSmp[o.smp];
  const unsigned int lenFx = static_cast<unsigned int>(s.len) << 16;
  unsigned int p = static_cast<unsigned int>(o.pos * 65536.0F);
  const unsigned int r = static_cast<unsigned int>(o.rate * 65536.0F + 0.5F);
  if (!render) {
    // Silent: only keep the phase moving, as the old mixer did.
    if (s.loop) {
      const unsigned long long q = static_cast<unsigned long long>(p) + static_cast<unsigned long long>(r) * frames;
      o.pos = static_cast<float>(static_cast<unsigned int>(q % lenFx)) * (1.0F / 65536.0F);
      return true;
    }
    const unsigned long long q = static_cast<unsigned long long>(p) + static_cast<unsigned long long>(r) * frames;
    if (q >= lenFx) return false;
    o.pos = static_cast<float>(static_cast<unsigned int>(q)) * (1.0F / 65536.0F);
    return true;
  }
  const short* d = s.data;
  const int last = s.len - 1;
  const float k = 1.0F / (32768.0F * 32768.0F);
  float g = gain0 * k;
  const float gs = (gain1 - gain0) * k / static_cast<float>(frames > 0 ? frames : 1);
  for (int n = 0; n < frames; n++) {
    g += gs;
    const int i = static_cast<int>(p >> 16);
    const int f = static_cast<int>((p & 0xFFFFu) >> 1);  // 15-bit frac: no int overflow
    const int j = i < last ? i + 1 : (s.loop ? 0 : i);
    const int a = d[i];
    gAcc[n] += static_cast<float>(a * 32768 + (d[j] - a) * f) * g;
    p += r;
    if (p >= lenFx) {
      if (!s.loop) {
        return false;
      }
      p -= lenFx;
      if (p >= lenFx) p %= lenFx;
    }
  }
  o.pos = static_cast<float>(p) * (1.0F / 65536.0F);
  return true;
}

void mixChunk(int frames) {
  for (int n = 0; n < frames; n++) gAcc[n] = 0.0F;
  const float master = static_cast<float>(kMasterVolume) * 0.01F;
  for (int v = 0; v < VLoopCount; v++) {
    Voice& o = gLoop[v];
    const float v0 = o.vol, v1 = o.target;
    o.vol = v1;  // the old mixer ramped vol to target across every chunk
    if (!o.on || o.smp < 0) continue;
    const bool audible = v0 > 0.0005F || v1 > 0.0005F;
    addVoice(o, frames, v0 * o.gain * master, v1 * o.gain * master, audible);
  }
  for (int v = 0; v < OCount; v++) {
    Voice& o = gOne[v];
    if (!o.on || o.smp < 0) continue;
    if (!addVoice(o, frames, o.vol * master, o.vol * master, true)) o.on = false;
  }
  for (int n = 0; n < frames; n++) {
    float acc = gAcc[n];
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
int gSteps = 0, gDumpFrames = 0, gDumpSounds = 0;
float gStartT = 0.0F;
float gStride = 0.5F;
int gPrevGnd = 4;
float gPrevVy = 0.0F;
float gBumpCool = 0.0F;
float gLandCool = 0.0F;

}  // namespace

void init() {
  if (gTried) return;
  gTried = true;
  int ret = 0;
#ifdef RACER_AUDIO_FAIL
  // Test only: pretend the audio modules failed to load.
  printf("AUDIO test: forcing init failure\n");
  printf("AUDIO audsrv load failed (-1); running silent\n");
  return;
#endif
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
  setLoop(VBeep, SBeep, 0.35F);
  setLoop(VEngLow, SEngLow, 0.42F);
  setLoop(VEngMid, SEngMid, 0.40F);
  setLoop(VEngHigh, SEngHigh, 0.36F);
  setLoop(VSlip, SSlip, 0.38F);
  gReady = true;
  printf("AUDIO ready: audsrv stream %d Hz 16-bit stereo, master %d, ring %d bytes free\n", kRate,
         kMasterVolume, audsrv_available());
}

bool ready() { return gReady; }

void silence() {
  gPrevGnd = 4;
  gPrevVy = 0.0F;
  gLandCool = 0.18F;
  gBumpCool = 0.16F;
  gLoop[VSlip].vol = 0.0F;
  gLoop[VSlip].target = 0.0F;
  gOne[OLand].on = false;
  gOne[OLand].vol = 0.0F;
  gOne[OBump].on = false;
  gOne[OBump].vol = 0.0F;
}

void update(const RacerGame& g, float dt) {
  if (!gReady) {
    static bool said = false;
    if (!said) {
      said = true;
      printf("AUDIO off: update skipped, game continues\n");
    }
    return;
  }
  if (dt <= 0.0F) dt = 1.0F / 60.0F;
  const int seat = g.inCar ? 1 : g.inLoader ? 2 : g.inExcav ? 3 : g.inDozer ? 4
                 : g.inSkid ? 5 : g.inGrader ? 6 : g.inCrane ? 7 : g.inAdt ? 8 : 0;
  const bool seated = seat != 0;
  const float kD = 1.0F / 60.0F;  // deltas are per presented frame; normalise loosely

  // ---- engine
  int engSmp = SDieselMid;
  float speed = 0.0F;       // ground speed, m/s
  float signedSpeed = 0.0F; // negative = reversing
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
      signedSpeed = g.loader.speed;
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
      signedSpeed = g.dozer.groundV;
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
      signedSpeed = g.adt.speed;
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
    if (seat == 1) rpmT = BuggyHud::get().rpm;
    if (stalled) rpmT *= 0.6F;
    rpmT = clampf(rpmT, 0.0F, 1.15F);
  }
  gRpm += (rpmT - gRpm) * (rpmT > gRpm ? 0.08F : 0.04F);

  Voice& eng = gLoop[VEngine];
  if (eng.smp != engSmp) {
    eng.smp = engSmp;
  }
  if (seat == 1) {
    // Layered buggy loops replace the single petrol voice.
    eng.target = 0.0F;
  } else if (seated || gRpm > 0.02F) {
    eng.target = seated ? 0.35F + 0.45F * gRpm + 0.1F * load : 0.0F;
    if (gStartT > 0.0F) eng.target *= 0.25F;
    eng.rate = 0.75F + 0.85F * gRpm;
  } else {
    eng.target = 0.0F;
  }

  // Buggy engine: three loops crossfaded by rpm, pitched by wheel speed,
  // louder on throttle.
  float wheelRpm = 0.0F;
  float slip = 0.0F;
  int snowWheels = 0;
  if (seat == 1) {
    for (int i = 0; i < 4; i++) {
      wheelRpm += absf(g.buggy.wheels[i].omega);
      float sr = absf(g.buggy.wheels[i].slipRatio);
      float sa = absf(g.buggy.wheels[i].slipAngle);
      float s = sr > sa * 1.6F ? sr : sa * 1.6F;
      if (s > slip) slip = s;
      if (g.buggy.wheels[i].surface == Buggy::SurfaceSnow ||
          g.buggy.wheels[i].surface == Buggy::SurfaceIce)
        snowWheels++;
    }
    wheelRpm *= 0.25F;
  }
  float thr = 0.0F;
  if (seat == 1 && g.engine) {
    thr = g.engine->pad.getPressed().R2 ? 1.0F : 0.0F;
  }
  float rpm01 = clampf(g.buggy.engineRpm > 1.0F ? (g.buggy.engineRpm - 1000.0F) / 6200.0F : gRpm, 0.0F, 1.0F);
  float wheel01 = clampf(wheelRpm / 55.0F, 0.0F, 1.2F);
  float pitch = 0.72F + 0.55F * rpm01 + 0.45F * wheel01;
  float vol = (seat == 1) ? (0.22F + 0.28F * rpm01 + 0.32F * thr) : 0.0F;
  if (gStartT > 0.0F) vol *= 0.25F;
  float lo = clampf(1.0F - rpm01 * 1.6F, 0.0F, 1.0F);
  float hi = clampf((rpm01 - 0.45F) * 1.8F, 0.0F, 1.0F);
  float mid = clampf(1.0F - absf(rpm01 - 0.48F) * 2.1F, 0.0F, 1.0F);
  gLoop[VEngLow].target = vol * lo;
  gLoop[VEngMid].target = vol * mid;
  gLoop[VEngHigh].target = vol * hi;
  gLoop[VEngLow].rate = pitch * 0.92F;
  gLoop[VEngMid].rate = pitch;
  gLoop[VEngHigh].rate = pitch * 1.08F;

  float slipVol = 0.0F;
  if (seat == 1 && g.buggy.groundedCount > 0) {
    float snow = snowWheels > 0 ? 1.0F : 0.45F;
    slipVol = clampf((slip - 0.12F) / 0.70F, 0.0F, 1.0F) * snow;
    slipVol *= clampf(absf(g.buggy.forwardSpeed) / 6.0F, 0.0F, 1.0F);
  }
  gLoop[VSlip].target = slipVol;
  gLoop[VSlip].rate = 0.85F + 0.4F * clampf(slip, 0.0F, 1.0F);

  gLandCool -= dt;
  gBumpCool -= dt;
  if (seat == 1 && gPrev.valid) {
    if (gPrevGnd == 0 && g.buggy.groundedCount > 0 && gLandCool <= 0.0F) {
      float impact = gPrevVy < 0.0F ? -gPrevVy : 0.0F;
      if (impact > 1.4F) {
        float v = clampf(0.28F + impact * 0.07F, 0.28F, 0.95F);
        trigger(OLand, SLand, v, 0.92F + 0.08F * clampf(impact / 10.0F, 0.0F, 1.0F));
        gLandCool = 0.18F;
      }
    }
    int hits = BuggyHit::lastContacts();
    float hitSpd = 0.0F;
    for (int i = 0; i < hits; i++) {
      const BuggyHit::Contact* c = BuggyHit::lastContact(i);
      if (c && c->speed > hitSpd) hitSpd = c->speed;
    }
    if (hitSpd > 1.2F && gBumpCool <= 0.0F) {
      float v = clampf(0.25F + hitSpd * 0.06F, 0.25F, 0.9F);
      trigger(OBump, SBump, v, 0.9F + 0.15F * clampf(hitSpd / 12.0F, 0.0F, 1.0F));
      gBumpCool = 0.16F;
    }
  }
  gPrevGnd = g.buggy.groundedCount;
  gPrevVy = g.buggy.vy;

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

  // Dump: accumulate dumped mass over a short window so a slow pour counts.
  static float dumpAcc = 0.0F, dumpWin = 0.0F, dumpCool = 0.0F;
  if (!sameSeat) { dumpAcc = 0.0F; dumpWin = 0.0F; }
  dumpCool -= dt;
  if (seated && sameSeat && dumpG > 0.0F) {
    dumpAcc += dumpG;
    dumpWin = 0.25F;
    gDumpFrames++;
  }
  dumpWin -= dt;
  if (dumpWin <= 0.0F) dumpAcc = 0.0F;
  if (dumpAcc > 400.0F && dumpCool <= 0.0F) {
    trigger(ODump, SDump, clampf(0.45F + dumpAcc / 20000.0F, 0.45F, 0.9F), 0.9F + 0.2F * noise());
    printf("AUDIO dump sound: %.0f g in window, seat %d\n", dumpAcc, seat);
    gDumpSounds++;
    dumpAcc = 0.0F;
    dumpCool = 0.6F;
  }

  // Footsteps: one per stride of distance walked. (The robot's walk phase
  // only advances when the robot is drawn, which first person skips.)
  if (!seated && gPrev.valid && !g.atBench) {
    const float dx = g.playerPos.x - gPrev.px, dz = g.playerPos.z - gPrev.pz;
    const float d = sqrtf(dx * dx + dz * dz);
    if (d > 0.002F && d < 1.5F) {
      gStride += d;
      if (gStride >= 1.04F) {
        gStride = 0.0F;
        gPrev.stepSide ^= 1;
        // Volume was 0.55: footsteps -11.3 dB (playtest: too loud).
        trigger(OStep, SStep, 0.15F, (gPrev.stepSide ? 1.06F : 0.95F) + 0.05F * noise());
        gSteps++;
        if (gSteps <= 3 || gSteps % 10 == 0) printf("AUDIO footstep %d\n", gSteps);
      }
    } else if (d <= 0.002F) {
      gStride = 0.5F;  // next move starts a step soon
    }
  }

  // Seat change: clunk, plus engine start (got in a machine) or stop (got out).
  if (gPrev.valid && gPrev.seat != seat) {
    trigger(OClunk, SClunk, 0.6F, 1.0F);
    if (gPrev.seat == 0 && seated) {
      trigger(OEngine, SStart, 0.7F, 1.0F);
      gStartT = 1.3F;
      printf("AUDIO engine start, seat %d\n", seat);
    } else if (gPrev.seat != 0 && !seated) {
      trigger(OEngine, SStop, 0.65F, 1.0F);
      printf("AUDIO engine stop, from seat %d\n", gPrev.seat);
    }
  }
  gStartT -= dt;
  if (gStartT < 0.0F) gStartT = 0.0F;

  // Reverse beeper: dozer, loader, dump truck, while moving backwards.
  const bool revMachine = seat == 2 || seat == 4 || seat == 8;
  gLoop[VBeep].target = (revMachine && signedSpeed < -0.15F) ? 1.0F : 0.0F;
  gLoop[VBeep].rate = 1.0F;

  // Wind: always, a little quieter in a cab.
  gLoop[VWind].target = seated ? 0.45F : 1.0F;

  // ---- stream
  // Integration perf pass: stream every other frame while the queue is
  // healthy (each audsrv call is a synchronous SIF round trip, and each
  // mixChunk() call has per-voice setup). The skipped frame's time is owed
  // and mixed on the next call, so the sample count and the mix are the same.
  static float sOwed = 0.0F;
  static bool sOdd = false;
  sOwed += dt;
  sOdd = !sOdd;
  const bool streamNow = !gKicked || !sOdd || gLastQueued < kTargetAheadFrames - 800;
  if (streamNow) {
  const float owed = sOwed;
  sOwed = 0.0F;
  const int queuedBytes = audsrv_queued();
  const int queuedFrames = queuedBytes / 4;
  gLastQueued = queuedFrames;
  if (gKicked && queuedFrames < 64) gUnderruns++;
  int want = static_cast<int>(owed * kRate + 0.5F);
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
           gFrames, seat, gRpm, gHyd, gScrape, speed, gLastQueued, gUnderruns, eng.vol, gLoop[VTrack].vol);
  }
}

}  // namespace Audio
}  // namespace Racer

#endif  // RACER_AUDIO
