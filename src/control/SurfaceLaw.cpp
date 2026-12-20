#include "control/SurfaceLaw.h"

namespace control {
// CUSTOM CONTROL AREA: implement the law here and extend LawState if needed.
// No blocking IO, delays, heap allocation or hardware calls. This is an API
// boundary, not a memory sandbox. There is deliberately no arbitrary flight law.
//
// HIL branch: fixed half opening on every control surface channel, to test the closed loop
// with Simulink. The controller still applies it only while the surface conditions hold and
// the estimate is valid. Not a flight law: do not merge into main.
constexpr float HilFixedOpening = 0.5f;
ControlOutput updateSurfaces(const ControlInput &, LawState &) {
  ControlOutput output; output.opening.fill(HilFixedOpening); return output;
}
}
