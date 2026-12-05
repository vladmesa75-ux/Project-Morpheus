#include "FlightData.h"
#include "Hardware.h"
#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

namespace heli {
namespace {
// Send only as much as the UART can accept, without blocking the flight loop.
struct Row : Print {
  char data[600];
  unsigned len = 0, sent = 0;
  size_t write(uint8_t b) override {
    if (len >= sizeof(data)) return 0;
    data[len++] = char(b);
    return 1;
  }
  bool empty() const { return len == 0; }
  void drain(UARTClass &port) {
    if (empty()) return;
    unsigned room = port.availableForWrite();
    unsigned n = (len - sent < room) ? len - sent : room;
    if (n) sent += port.write((const uint8_t *)data + sent, n);
    if (sent == len) len = sent = 0;
  }
};
struct Logger {
  Row row;
  uint32_t lastMs = 0;
};
Logger usb, openLog;
View usbView = View::Status;
bool csvHeader = false;
char line[48];
unsigned used = 0;

struct Fields {
  Row &row;
  bool csv, header, first;
  Fields(Row &r, bool isCsv, bool isHeader)
      : row(r), csv(isCsv), header(isHeader), first(true) {}
  void key(const char *name) {
    if (!first) row.print(csv ? ',' : '\t');
    first = false;
    row.print(name);
    if (!csv && !header) row.print(':');
  }
  void val(const char *name, float value, unsigned digits = 2) {
    key(name);
    if (!header) row.print(value, digits);
  }
  void integer(const char *name, int32_t value) {
    key(name);
    if (!header) row.print(value);
  }
};

void render(Row &r, const FlightData &f, uint32_t ms, View view, bool csv, bool header) {
  Fields x(r, csv, header);
  const bool all = csv || view == View::All;
  x.integer("ms", ms);
  if (all || view == View::Status) {
    x.integer("run", f.gate.active());
    x.integer("rc", f.rc.fresh);
    x.integer("radio", f.linkFresh);
    x.integer("encoder", f.encoderFresh);
    x.integer("imu", f.imuFresh);
    x.integer("ch3", f.rc.us[cfg::collective.channel - 1]);
    x.integer("ch6", f.rc.us[cfg::rotorSwitchChannel - 1]);
  }
  if (all || view == View::Status || view == View::Rpm) {
    x.val("rpm", f.rotor.rpm);
    x.val("rpm_set", cfg::targetRpm);
    x.integer("esc_l", f.out.leftEsc);
    x.integer("esc_r", f.out.rightEsc);
  }
  if (all || view == View::Rpm) {
    x.val("rpm_p", f.governor.pid.p);
    x.val("rpm_i", f.governor.pid.i);
    x.val("rpm_d", f.governor.pid.d);
    x.val("rpm_f", f.governor.pid.f);
  }
  if (all || view == View::Status || view == View::Yaw) {
    x.val("yaw", f.attitude.yaw);
    x.integer("axle", f.out.axle);
  }
  if (all || view == View::Yaw) {
    x.val("yaw_target", f.yaw.target);
    x.val("yaw_rate", f.attitude.gz);
    x.val("yaw_p", f.yaw.pid.p);
    x.val("yaw_i", f.yaw.pid.i);
    x.val("yaw_d", f.yaw.pid.d);
    x.val("yaw_f", f.yaw.pid.f);
  }
  if (all || view == View::Cyclic) {
    x.val("phase", f.rotor.phase);
    x.val("mix_phase", f.out.mixPhase);
    x.val("collective", f.out.collective);
    x.val("roll", f.out.roll);
    x.val("pitch", f.out.pitch);
    x.val("left_deg", f.out.left.angle);
    x.val("right_deg", f.out.right.angle);
    x.integer("left_byte", f.out.left.command);
    x.integer("right_byte", f.out.right.command);
  }
  r.println();
}
void emit(Logger &logger, UARTClass &port, const FlightData &f, uint32_t ms,
          uint32_t interval, View view, bool csv) {
  logger.row.drain(port);
  if (!logger.row.empty()) return;
  if (csv && !csvHeader) {
    render(logger.row, f, ms, View::All, true, true);
    csvHeader = true;
    return;
  }
  if (ms - logger.lastMs < interval) return;
  logger.lastMs = ms;
  render(logger.row, f, ms, view, csv, false);
}
void process(char *cmd, FlightData &f) {
  char *op = strtok(cmd, " \t");
  char *key = strtok(nullptr, " \t");
  char *value = strtok(nullptr, " \t");
  if (!op) return;
  if (!strcmp(op, "VIEW") && key) {
    const char *names[] = {"STATUS", "RPM", "YAW", "CYCLIC", "ALL"};
    for (unsigned i = 0; i < 5; ++i)
      if (!strcmp(key, names[i])) { usbView = View(i); Serial.println("OK"); return; }
  }
  bool rpm = f.profile == Profile::RpmTuning;
  Gains &g = rpm ? f.tuning.rpm :
             (f.modes.yaw == YawMode::Rate ? f.tuning.rate : f.tuning.heading);
  if (!strcmp(op, "GAINS")) {
    Serial.print("P:"); Serial.print(g.kp, 4);
    Serial.print(" I:"); Serial.print(g.ki, 4);
    Serial.print(" D:"); Serial.print(g.kd, 4);
    Serial.print(" FR:"); Serial.print(rpm ? f.tuning.rpmF : f.tuning.yawRpmF, 4);
    Serial.print(" FC:"); Serial.print(f.tuning.rpmCollectiveF, 4);
    Serial.print(" F0:"); Serial.print(f.tuning.yawBias, 4);
    Serial.print(" FV:"); Serial.println(f.tuning.yawRateF, 4);
    return;
  }
  if (!strcmp(op, "SET") && key && value && f.profile != Profile::Flight &&
      !f.gate.active()) {
    char *end = nullptr;
    float n = strtof(value, &end);
    if (end != value && !*end && isfinite(n) && fabsf(n) <= 10000) {
      float *dest = nullptr;
      if (!strcmp(key, "P") && n >= 0) dest = &g.kp;
      if (!strcmp(key, "I") && n >= 0) dest = &g.ki;
      if (!strcmp(key, "D") && n >= 0) dest = &g.kd;
      if (!strcmp(key, "FR")) dest = rpm ? &f.tuning.rpmF : &f.tuning.yawRpmF;
      if (!strcmp(key, "FC") && rpm) dest = &f.tuning.rpmCollectiveF;
      if (!strcmp(key, "F0") && !rpm) dest = &f.tuning.yawBias;
      if (!strcmp(key, "FV") && !rpm) dest = &f.tuning.yawRateF;
      if (dest) { *dest = n; Serial.println("OK"); return; }
    }
  }
  Serial.println("VIEW STATUS/RPM/YAW/CYCLIC/ALL | GAINS | SET P/I/D/FR/FC/F0/FV value (CH6 off)");
}
} // namespace

void startTelemetry(Profile profile) {
  if (cfg::usbEnabled) Serial.begin(cfg::usbBaud);
  if (cfg::openLogEnabled) Serial2.begin(cfg::openLogBaud);
  usbView = profile == Profile::RpmTuning ? View::Rpm :
            profile == Profile::YawTuning ? View::Yaw : cfg::usbView;
}
void console(FlightData &f) {
  if (!cfg::usbEnabled) return;
  for (unsigned i = 0; i < 16 && Serial.available(); ++i) {
    char c = char(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      line[used] = 0;
      process(line, f);
      used = 0;
    } else if (used < sizeof(line) - 1) {
      line[used++] = char(toupper((unsigned char)c));
    } else {
      used = 0;
    }
  }
}
void logTelemetry(const FlightData &f, uint32_t nowMs) {
  if (cfg::usbEnabled)
    emit(usb, Serial, f, nowMs, cfg::usbIntervalMs, usbView, false);
  if (cfg::openLogEnabled)
    emit(openLog, Serial2, f, nowMs, cfg::openLogIntervalMs, View::All, true);
}
} // namespace heli
