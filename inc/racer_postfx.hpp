#pragma once
// Cheap screen polish: sun flare, snow glare, vignette, cool grade.
// On by default; build with -DRACER_POSTFX=0 to leave it out.
// Drawn after the line batch, straight to the GS. No render-target reads.

#ifndef RACER_POSTFX
#define RACER_POSTFX 1
#endif

#include <tyra>

namespace Racer {
namespace PostFx {

void init();
// Call after Lines::flush() / flushLines(), before endFrame().
void draw(Tyra::RendererCore* renderer, const Tyra::Vec4& eye, const Tyra::Vec4& look);

}  // namespace PostFx
}  // namespace Racer
