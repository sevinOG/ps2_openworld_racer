// burn/A1 audio: procedural engine-side mixer streamed to audsrv (SPU2 PCM).
// Sounds are synthesised at init (no asset files, nothing loaded from disc).
#pragma once

namespace Racer {

class RacerGame;

namespace Audio {

// Master volume, 0..100 (there is no options menu yet).
constexpr int kMasterVolume = 80;

// Loads libsd + audsrv from the copies embedded in libtyra and starts the
// stream. Any failure leaves audio off; the game keeps running silent.
void init();
bool ready();

// Once per presented frame, after the simulation: reads machine/robot state
// (read only), mixes this frame's audio and queues it without blocking.
void update(const RacerGame& g, float dt);

}  // namespace Audio
}  // namespace Racer
