#include "Control.h"
#include <stdlib.h>

namespace heli {
Modes modesFor(Profile profile) {
  if (profile == Profile::RpmTuning)
    return {RotorMode::Governor, CollectiveMode::Stick, YawMode::Off, false, false};
  if (profile == Profile::YawTuning)
    return {RotorMode::Manual, CollectiveMode::Fixed,
            cfg::flight.yaw == YawMode::Off ? YawMode::Heading : cfg::flight.yaw, false, false};
  return cfg::flight;
}

void Gate::step(Modes modes, Health h, int switchUs, int stickUs, float rpm) {
  const bool off = cfg::switchHighRuns ? switchUs <= cfg::switchLowUs
                                       : switchUs >= cfg::switchHighUs;
  const bool on = cfg::switchHighRuns ? switchUs >= cfg::switchHighUs
                                      : switchUs <= cfg::switchLowUs;
  if (!h.rc) {
    running = false;
    offSeen = false;
    return;
  }
  if (off) {
    running = false;
    offSeen = true;
    switchOn = false;
    return;
  }

  const bool healthy = h.radio && h.encoder && h.timing &&
                       (modes.yaw == YawMode::Off || h.imu) &&
                       fabsf(rpm) <= cfg::overspeedRpm;
  if (!healthy) {
    running = false;
    offSeen = false;  // Require CH6 off after any loss.
  }
  if (!on || switchOn) return;
  switchOn = true;

  const int startUs = modes.rotor == RotorMode::Manual ?
                      cfg::throttleOffUs : cfg::collective.centerUs;
  const int tolerance = modes.rotor == RotorMode::Manual ?
                        cfg::throttleOffToleranceUs : cfg::governorStartToleranceUs;
  running = offSeen && h.settled && healthy && modes.rotor != RotorMode::Off &&
            abs(stickUs - startUs) <= tolerance;
  offSeen = false;
}
} // namespace heli
