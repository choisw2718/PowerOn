#include "steering/BeamAngle.h"
#include <cassert>

int main() {
  using front_beam::beamTicks;
  assert(beamTicks(0, 12, 7) == 0);
  assert(beamTicks(4, 12, 7) == 46);
  assert(beamTicks(-4, 12, 7) == -46);
  assert(beamTicks(90, 12, 7) == 136);
  assert(beamTicks(-90, 12, 7) == -79);
  assert(beamTicks(30, 0, 0) == 0);
}
