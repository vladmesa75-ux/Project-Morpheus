#include "Control.h"
namespace heli {
void mixCyclic(Outputs &o, Modes modes, const Inputs &rc, const Rotor &rotor,
               bool enabled, uint32_t now, const Tuning &t) {
  float rollStick = enabled && modes.rollCyclic ? stickValue(cfg::roll, rc) * t.rollDirection : 0;
  float pitchStick = enabled && modes.pitchCyclic ? stickValue(cfg::pitch, rc) * t.pitchDirection : 0;
  o.roll = rollStick * (rollStick < 0 ? t.rollNegative : t.rollPositive);
  o.pitch = pitchStick * (pitchStick < 0 ? t.pitchNegative : t.pitchPositive);
  float delay = seconds(now - rotor.lastUs) + t.delayMs * 0.001f;
  o.mixPhase = wrap360(rotor.phase + t.phase + 6 * rotor.rpm * delay);
  float radians = o.mixPhase * 0.01745329252f;
  setSurfaces(o, o.roll * cosf(radians) + o.pitch * sinf(radians), t);
}
} // namespace heli
