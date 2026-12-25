#pragma once
// One in-memory NOR flash for the host tests. Strict by default: every program and erase stays
// inside the chip, a program only clears bits (1 -> 0) and an erase is a whole aligned 4096-byte
// sector set to 0xFF. The options below add stricter checks or faults; a test that needs anything
// else (timing, threads, corrupted reads) derives from FakeFlash.
#include "storage/FlashDevice.h"
#include <cassert>
#include <cstdint>
#include <cstring>
#include <functional>
#include <vector>

namespace test_flash {
struct PowerCut {}; // Thrown when the byte budget runs out: power lost in the middle of a write.

class FakeFlash : public storage::FlashDevice {
public:
  using Layout = storage::FlashLayout;
  explicit FakeFlash(std::size_t size = Layout::Capacity, uint8_t fill = 0xFF) : bytes(size, fill) {}
  std::vector<uint8_t> bytes;

  // Stricter checks.
  uint32_t writableBegin = 0, writableEnd = UINT32_MAX; // Programs and erases stay in this range.
  bool wholePages = false;   // Programs are whole aligned 256-byte pages.
  bool erasedOnly = false;   // Programs write only erased (0xFF) bytes.
  std::function<bool(storage::FlashDevice &, uint32_t)> eraseAllowed; // Asserted for every erased sector.

  // Faults.
  bool fail = false;                                     // Every operation fails.
  bool failRead = false, failProgram = false, failErase = false;
  unsigned failAfterProgram = 0; // The program with this count writes, then reports failure.
  long budget = -1;              // Bytes programmed or erased before PowerCut; -1 = unlimited.

  // Counters of the calls that reached the memory.
  unsigned reads = 0, programs = 0, erases = 0, writes = 0; // writes = programs + erases.
  std::size_t byteWrites = 0;                               // Bytes programmed or erased.

  bool read(uint32_t a, void *p, std::size_t n) override {
    if (fail || failRead || a > bytes.size() || n > bytes.size() - a) return false;
    ++reads; std::memcpy(p, bytes.data() + a, n); return true;
  }
  bool program(uint32_t a, const void *p, std::size_t n) override {
    if (fail || failProgram) return false;
    assert(inside(a, n) && (!wholePages || (a % Layout::PageBytes == 0 && n == Layout::PageBytes)));
    ++programs; ++writes; const auto *in = static_cast<const uint8_t *>(p);
    for (std::size_t i = 0; i < n; ++i) {
      tick(); assert(erasedOnly ? bytes[a + i] == 0xFF : (bytes[a + i] & in[i]) == in[i]); bytes[a + i] &= in[i];
    }
    return programs != failAfterProgram;
  }
  bool eraseSector(uint32_t a) override {
    assert(a % Layout::SectorBytes == 0 && inside(a, Layout::SectorBytes) && (!eraseAllowed || eraseAllowed(*this, a)));
    if (fail || failErase) return false;
    ++erases; ++writes;
    for (uint32_t i = 0; i < Layout::SectorBytes; ++i) { tick(); bytes[a + i] = 0xFF; }
    return true;
  }

protected:
  bool inside(uint32_t a, std::size_t n) const {
    return a <= bytes.size() && n <= bytes.size() - a && a >= writableBegin && uint64_t(a) + n <= writableEnd;
  }
  void tick() { if (!budget) throw PowerCut{}; if (budget > 0) --budget; ++byteWrites; }
};
}
