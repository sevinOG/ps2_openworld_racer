#pragma once
// World lines are transformed and clipped on VU1 (racer_lines_vu1.vclpp),
// one matrix per part. Screen segments are already in pixels and go out in
// the same flush, after the z-tested world, on PATH3.
//
// RACER_LINES_CPU keeps this sender but clips on the EE. RACER_EE_LINES
// does not use this file: the game keeps Tyra's pushLine / flushLines, the
// 13-unit help card, and the third-person near clip.
//
// PCSX2 does not model the EE write-back cache. SyncDCache runs on every
// REF target before the chain is sent; that is for the machine, not the
// emulator.

#include <tyra>

namespace Racer {
namespace Lines {

// Called once the frame's view-projection and the line depth state exist,
// before the first push.
void begin(const Tyra::M4x4& viewProj, float zNear, float zFar, bool depth,
           unsigned bias, float screenW, float screenH,
           Tyra::Renderer3DUtility* stats);

// World space, or the open part's local space. Hoses and the machines use
// this; they are not a separate immediate batch.
void push(const Tyra::Vec4& a, const Tyra::Vec4& b, const Tyra::Color& c);

// Pixels, origin top-left, y down. Emitted after the z-tested world lines.
void pushScreen(float x0, float y0, float x1, float y1, const Tyra::Color& c);
// A filled screen rectangle (GS sprite), drawn before every pushScreen line
// of the same batch, so it can back a panel of text.
void pushScreenRect(float x0, float y0, float x1, float y1, const Tyra::Color& c);

// Later push() calls are in this part's local space until endPart().
// Each segment is transformed by that matrix, then by the view-projection.
void beginPart(const Tyra::M4x4& localToWorld);
void endPart();

// Build the chain and wait for the GIF once. A full buffer also sends,
// which is the only wait before the frame ends.
void flush();

// M16: the line microprogram was overwritten (Solid::drawAll); re-upload.
void invalidateProgram();

}  // namespace Lines
}  // namespace Racer
