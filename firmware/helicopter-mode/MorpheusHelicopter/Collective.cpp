#include "Control.h"
#include <stdlib.h>
namespace heli {
float stickValue(const Stick &s, const Inputs &rc) {
  float delta = int(rc.us[s.channel - 1]) - int(s.centerUs);
  if (s.highUs < s.lowUs)
    delta = -delta;
  float span = delta < 0 ? abs(int(s.lowUs) - int(s.centerUs)) : abs(int(s.highUs) - int(s.centerUs));
  float magnitude = limit((fabsf(delta) - s.deadbandUs) / (span - s.deadbandUs), 0, 1);
  return delta < 0 ? -magnitude : magnitude;
}
float collectiveAngle(CollectiveMode mode, const Inputs &rc, const Tuning &t) {
  if (mode == CollectiveMode::Fixed) return t.fixedCollective;
  float stick = stickValue(cfg::collective, rc) * t.collectiveDirection;
  float span = stick < 0 ? t.collectiveMid - t.collectiveLow
                         : t.collectiveHigh - t.collectiveMid;
  return t.collectiveMid + stick * span;
}
float manualThrottle(const Inputs &rc) {
  return 255 * limit((int(rc.us[cfg::collective.channel - 1]) - cfg::throttleOffUs) /
                         float(cfg::throttleFullUs - cfg::throttleOffUs),
                     0, 1);
}
} // namespace heli
