#pragma once
// FakeFlash::eraseAllowed for the recorder tests: a flight sector may be erased only when a
// durable Recording reservation in the directory covers it.
#include "storage/FlightDirectory.h"

namespace test_flash {
inline bool reservedForRecording(storage::FlashDevice &flash, uint32_t address) {
  using storage::FlightDirectory;
  if (address < storage::FlashLayout::RingBegin) return true;
  FlightDirectory proof(flash); assert(proof.mount());
  for (std::size_t i = 0; i < proof.count(); ++i) {
    const auto &e = proof.entries()[i];
    if (e.status == storage::FlightStatus::Recording &&
        FlightDirectory::overlaps(FlightDirectory::blockOf(e.start), e.allocatedBytes / storage::FlashLayout::BlockBytes,
                                  FlightDirectory::blockOf(address), 1)) return true;
  }
  return false;
}
}
