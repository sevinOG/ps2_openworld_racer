#pragma once
// One GIF chain for the frame's lines. World segments are clipped on the
// EE with Tyra's planes and packed into REFs; screen segments are already
// in pixels and are appended after them with the z test off.
//
// RACER_EE_LINES does not use this file. The game keeps Tyra's pushLine /
// flushLines, the 13-unit help card, and the third-person near clip.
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

// Later push() calls are in this part's local space until endPart().
// Each segment is transformed by that matrix, then by the view-projection.
void beginPart(const Tyra::M4x4& localToWorld);
void endPart();

// Build the chain and wait for the GIF once. A full buffer also sends,
// which is the only wait before the frame ends.
void flush();

}  // namespace Lines
}  // namespace Racer
