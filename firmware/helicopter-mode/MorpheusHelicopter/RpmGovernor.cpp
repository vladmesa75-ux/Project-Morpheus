#include "Control.h"

namespace heli {
void Governor::start(float rpm) {
  *this = Governor();
  previousRpm = rpm;
}
void Governor::step(float rpm, float collective, float dt, const Tuning &t) {
  if (dt <= 0) return;
  target = t.targetRpm;  // Live RPM setpoint, no ramp.
  if (target <= 0) {
    pid = Pidf();
    thrust = 0;
    previousRpm = rpm;
    return;
  }
  float ff = target * (t.rpmF + t.rpmCollectiveF *
                      fabsf(collective - t.collectiveMid));
  thrust = pid.update(t.rpm, target - rpm, (rpm - previousRpm) / dt,
                      ff, dt, 0, t.rpmEscMax);
  previousRpm = rpm;
}
} // namespace heli
