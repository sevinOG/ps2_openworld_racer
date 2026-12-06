#pragma once
// Memory card save and load of the terrain edit blob (plan M12). The PS2SDK
// libmc calls are asynchronous; step() issues or polls at most one call a
// frame, in slices of kSlice bytes, so a save never stalls a frame.
//
//   MemCard::init();                       // once: loads MCMAN/MCSERV
//   MemCard::beginWrite("/RACER/edits.bin", data, bytes);
//   while (MemCard::step() == MemCard::Busy) {}   // once per frame in game
//
// init() fails (returns false) if the IOP modules do not load or no card is
// formatted in slot 1; the callers keep working without saves.
namespace Racer {
namespace MemCard {

enum Status { Idle, Busy, Done, Failed };

constexpr int kSlice = 8192;  // bytes read or written per libmc call
// Buffers passed to beginRead / beginWrite must be 64-byte aligned (the IOP
// DMAs straight into and out of them), and must have room for the byte count
// rounded UP to 64: the PS2SDK mcserv corrupts the end-of-read fix-up for a
// final partial 64-byte tail (libmc then stores through a garbage pointer), so
// both directions always move whole 64-byte blocks, and a transfer is never
// smaller than 128 bytes or ends in a slice of 64 or less. The pad bytes after the
// data are written to the file; the caller keeps the true length in its own
// header (the REDT blob does).

bool init();
bool available();     // a formatted card is in slot 1
bool unformatted();   // a card is there but never formatted
bool formatCard();    // blocking, test setup only; true when usable after
bool beginWrite(const char* path, const void* data, int bytes);
bool beginRead(const char* path, void* dst, int cap);
Status step();
Status status();
int bytesDone();
int stepsTaken();   // libmc calls issued by this transfer (for reporting)
int lastError();    // negative libmc result of the step that failed
bool removeFile(const char* path);  // blocking; test cleanup only

}  // namespace MemCard
}  // namespace Racer
