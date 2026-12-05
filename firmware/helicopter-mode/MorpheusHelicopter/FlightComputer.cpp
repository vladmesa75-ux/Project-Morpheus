#include "MorpheusHelicopter.h"
#include "FlightData.h"
#include "Hardware.h"
#include <Arduino.h>

namespace heli {
namespace {
FlightData f;
uint32_t lastCycle = 0, lastSensor = 0, lastImuGood = 0, bootMs = 0;
uint32_t lastGovernor = 0, lastYaw = 0;
bool imuSeen = false, settled = false;
void sampleSensors(uint32_t now) {
  uint16_t raw;
  if (readEncoder(raw))
    f.rotor.sample(raw, now);
  if (sampleImu(f.attitude, now)) {
    lastImuGood = now;
    imuSeen = true;
  }
}
void stepControllers(uint32_t now) {
  f.out.collective = collectiveAngle(f.modes.collective, f.rc, f.tuning);
  if (f.modes.rotor == RotorMode::Governor) {
    if (elapsed(now, lastGovernor, cfg::governorIntervalUs)) {
      f.governor.step(f.rotor.rpm, f.out.collective, seconds(now - lastGovernor), f.tuning);
      lastGovernor = now;
    }
    setEscs(f.out, f.governor.thrust, f.tuning.rpmEscMax);
  } else {
    setEscs(f.out, manualThrottle(f.rc), f.tuning.manualEscMax);
  }
  if (elapsed(now, lastYaw, cfg::yawIntervalUs)) {
    f.yaw.step(f.modes.yaw, stickValue(cfg::yaw, f.rc), f.attitude.yaw, f.attitude.gz, f.rotor.rpm,
               seconds(now - lastYaw), f.tuning);
    lastYaw = now;
  }
  int axle = int(lroundf(f.yaw.power)) * cfg::axleSign;
  f.out.axle = abs(axle) < cfg::axleDeadband ? 0 : axle;
  if (f.rotor.rpm >= cfg::cyclicEngageRpm)
    f.cyclic = true;
  if (f.rotor.rpm < cfg::cyclicDropoutRpm)
    f.cyclic = false;
}
} // namespace
void begin(Profile profile) {
  f.profile = profile;
  f.modes = modesFor(profile);
  startTelemetry(profile);
  stopOutputs(f.out, false);
  beginHardware();
  uint16_t raw;
  // An unknown starting azimuth cannot be reconstructed from a geared sensor.
  if (readEncoder(raw))
    f.rotor.index(raw, micros());
  bootMs = millis();
  lastCycle = micros();
}
void service() {
  uint32_t now = micros();
  bool imuGap = imuSeen && elapsed(now, lastImuGood, cfg::imuStaleUs);
  if (imuGap)
    imuSeen = false;
  if (f.rotor.indexed && !f.rotor.healthy(now))
    f.rotor.lost = true;
  if (elapsed(now, lastSensor, cfg::sampleUs)) {
    lastSensor = now;
    sampleSensors(now);
  }
  f.rc = receiver();
  now = micros();
  f.loopUs = now - lastCycle;
  lastCycle = now;
  f.imuAgeUs = now - lastImuGood;
  f.imuFresh = imuSeen && f.imuAgeUs < cfg::imuStaleUs && !imuGap;
  f.encoderFresh = f.rotor.healthy(now) && f.rotor.speedReady;
  pollRadio(now);
  f.linkFresh = radioHealthy(now);
  uint32_t nowMs = millis();
  settled = settled || elapsed(nowMs, bootMs, cfg::mechanismSettleMs);
  Health health = {f.rc.fresh, f.linkFresh, f.encoderFresh, f.imuFresh,
                   f.loopUs < cfg::controlGapUs, settled};
  bool wasActive = f.gate.active();
  f.gate.step(f.modes, health, f.rc.us[cfg::rotorSwitchChannel - 1],
              f.rc.us[cfg::collective.channel - 1],
              fmaxf(fabsf(f.rotor.rpm), fabsf(f.rotor.windowRpm)));
  if (wasActive != f.gate.active()) {
    f.governor.start(f.rotor.rpm);
    f.yaw.start(f.attitude.yaw, f.attitude.gz);
    lastGovernor = lastYaw = now;
    f.cyclic = false;
  }
  bool fault = !f.gate.active();
  if (f.gate.active()) {
    stepControllers(now);
  } else {
    stopOutputs(f.out, fault);
    // Allow pitch/collective checks with CH6 off; the motors remain zero.
    if (settled && f.rc.fresh && f.rotor.healthy(now))
      f.out.collective = collectiveAngle(f.modes.collective, f.rc, f.tuning);
  }
  driveAxle(f.out.axle);
  if (radioReady(now)) {
    now = micros();
    if (settled && f.rc.fresh && f.rotor.healthy(now))
      mixCyclic(f.out, f.modes, f.rc, f.rotor,
                f.gate.active() ? f.cyclic : true, now, f.tuning);
    transmit(f.out, fault, now);
  }
  console(f);
  logTelemetry(f, nowMs);
}
} // namespace heli
