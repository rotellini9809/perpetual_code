#pragma once
#include "storage/ConfigurationStore.h"
#include "FakeFlash.h"
#include <cstring>
namespace replay_test {
// The device journal (block 0) only.
struct MemoryFlash : test_flash::FakeFlash { MemoryFlash() : FakeFlash(storage::FlashLayout::DirectoryA) {} };
const recovery::ValidationLimits limits{1000, 2000, 1000, 3600000};
inline recovery::Configuration fixture() {
  using namespace recovery;
  Configuration c; c.ruleCount = 2;
  auto &a = c.rules[0]; a.id = 10; strcpy(a.name.data(), "Example apogee");
  a.conditionCount = 1; a.assignmentCount = 2; a.assignments[0].channel = 1;
  a.assignments[1].kind = OutputKind::Servo; a.assignments[1].channel = 1;
  c.pyros[0].pulseMs = 100; c.pyros[1].pulseMs = 100;
  auto &s = c.servos[0]; s.calibrated = true; s.initialUs = 1000; s.finalUs = 2000;
  auto &b = c.rules[1]; b.id = 20; strcpy(b.name.data(), "Example low descent");
  b.conditionCount = 2; b.assignmentCount = 1; b.delayMs = 100; b.assignments[0].channel = 2;
  b.conditions[0].kind = ConditionKind::Phase; b.conditions[0].phases = DescentMask;
  b.conditions[1].kind = ConditionKind::AltitudeComparison; b.conditions[1].value = 30;
  return c;
}
}
