#include "Control.h"

namespace heli {
void Governor::start(float rpm) {
  *this = Governor();
  previousRpm = rpm;
}
void Governor::step(float rpm, float collective, float dt, const Tuning &t) {
  if (dt <= 0) return;
  target = cfg::targetRpm;  // Direct setpoint, no RPM or ESC ramp.
  float ff = target * (t.rpmF + t.rpmCollectiveF *
                      fabsf(collective - cfg::collectiveCenterDeg));
  thrust = pid.update(t.rpm, target - rpm, (rpm - previousRpm) / dt,
                      ff, dt, 0, cfg::governorEscMax);
  previousRpm = rpm;
}
} // namespace heli
