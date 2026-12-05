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
    x.val("rpm_set", f.tuning.targetRpm);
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

  Tuning &t = f.tuning;
  Gains &yaw = f.modes.yaw == YawMode::Rate ? t.rate : t.heading;
  Gains &selected = f.profile == Profile::YawTuning ? yaw : t.rpm;
  if (!strcmp(op, "GAINS")) {
    Serial.print("P:"); Serial.print(selected.kp, 4);
    Serial.print(" I:"); Serial.print(selected.ki, 4);
    Serial.print(" D:"); Serial.print(selected.kd, 4);
    Serial.print(" FR:"); Serial.print(f.profile == Profile::YawTuning ? t.yawRpmF : t.rpmF, 4);
    Serial.print(" FC:"); Serial.print(t.rpmCollectiveF, 4);
    Serial.print(" F0:"); Serial.print(t.yawBias, 4);
    Serial.print(" FV:"); Serial.println(t.yawRateF, 4);
    return;
  }
  if (!strcmp(op, "HELP") || !strcmp(op, "LIST")) {
    Serial.println("SET key number, GET key, GAINS, VIEW RPM/YAW/CYCLIC/STATUS");
    Serial.println("RPM ESC COL_LOW COL_MID COL_HIGH PITCH ROLL PITCH_DIR COL_DIR");
    Serial.println("L_TRIM R_TRIM PHASE DELAY YAW_RATE YAW_LEAD YAW_MAX");
    Serial.println("P I D FR FC F0 FV | RPM_P/I/D YAW_P/I/D RATE_P/I/D");
    return;
  }

  // Simple table of changeable control parameters. All SET commands work
  // with CH6 either ON or OFF. Only hardware wiring is fixed at compile time.
  struct Param { const char *name; float *number; float minValue, maxValue; };
  Param params[] = {
    {"RPM", &t.targetRpm, 0, 500}, {"ESC", &t.rpmEscMax, 0, 255},
    {"MANUAL_ESC", &t.manualEscMax, 0, 255},
    {"COL_LOW", &t.collectiveLow, -20, 20},
    {"COL_MID", &t.collectiveMid, -20, 20},
    {"COL_HIGH", &t.collectiveHigh, -20, 20},
    {"FIXED_COL", &t.fixedCollective, -20, 20},
    {"PITCH", &t.pitchPositive, 0, 20},
    {"PITCH_NEG", &t.pitchNegative, 0, 20},
    {"ROLL", &t.rollPositive, 0, 20},
    {"ROLL_NEG", &t.rollNegative, 0, 20},
    {"PITCH_DIR", &t.pitchDirection, -1, 1},
    {"ROLL_DIR", &t.rollDirection, -1, 1},
    {"COL_DIR", &t.collectiveDirection, -1, 1},
    {"L_TRIM", &t.leftTrim, -20, 20},
    {"R_TRIM", &t.rightTrim, -20, 20},
    {"PHASE", &t.phase, -360, 360},
    {"DELAY", &t.delayMs, -100, 100},
    {"YAW_RATE", &t.yawRateMax, 0, 360},
    {"YAW_LEAD", &t.yawLead, 0, 90},
    {"YAW_MAX", &t.yawPwmMax, 0, 255},
    // Short P/I/D names tune RPM in flight/RPM test; yaw in the yaw test.
    {"P", &selected.kp, 0, 10000}, {"I", &selected.ki, 0, 10000},
    {"D", &selected.kd, 0, 10000},
    {"FR", f.profile == Profile::YawTuning ? &t.yawRpmF : &t.rpmF, -100, 100},
    {"FC", &t.rpmCollectiveF, -100, 100},
    {"F0", &t.yawBias, -255, 255}, {"FV", &t.yawRateF, -100, 100},
    {"RPM_P", &t.rpm.kp, 0, 10000}, {"RPM_I", &t.rpm.ki, 0, 10000},
    {"RPM_D", &t.rpm.kd, 0, 10000},
    {"RPM_FR", &t.rpmF, -100, 100}, {"RPM_FC", &t.rpmCollectiveF, -100, 100},
    {"RPM_ILIM", &t.rpm.integralLimit, 0, 255},
    {"RPM_DFILTER", &t.rpm.derivativeFilterSeconds, 0, 10},
    {"YAW_P", &t.heading.kp, 0, 10000}, {"YAW_I", &t.heading.ki, 0, 10000},
    {"YAW_D", &t.heading.kd, 0, 10000},
    {"YAW_FR", &t.yawRpmF, -100, 100},
    {"YAW_F0", &t.yawBias, -255, 255}, {"YAW_FV", &t.yawRateF, -100, 100},
    {"YAW_ILIM", &t.heading.integralLimit, 0, 255},
    {"YAW_DFILTER", &t.heading.derivativeFilterSeconds, 0, 10},
    {"RATE_P", &t.rate.kp, 0, 10000}, {"RATE_I", &t.rate.ki, 0, 10000},
    {"RATE_D", &t.rate.kd, 0, 10000},
    {"RATE_ILIM", &t.rate.integralLimit, 0, 255},
    {"RATE_DFILTER", &t.rate.derivativeFilterSeconds, 0, 10}
  };

  if ((!strcmp(op, "GET") && key) || (!strcmp(op, "SET") && key && value)) {
    for (unsigned i = 0; i < sizeof(params) / sizeof(params[0]); ++i) {
      if (strcmp(key, params[i].name)) continue;
      if (!strcmp(op, "SET")) {
        char *end = nullptr;
        float n = strtof(value, &end);
        if (end == value || *end || !isfinite(n) ||
            n < params[i].minValue || n > params[i].maxValue) {
          Serial.println("Invalid value"); return;
        }
        if ((!strcmp(key, "PITCH_DIR") || !strcmp(key, "ROLL_DIR") ||
             !strcmp(key, "COL_DIR")) && n != -1 && n != 1) {
          Serial.println("Direction must be -1 or 1"); return;
        }
        *params[i].number = n;
        if (!strcmp(key, "PITCH")) t.pitchNegative = n;
        if (!strcmp(key, "ROLL")) t.rollNegative = n;
      }
      Serial.print(key); Serial.print(':');
      Serial.println(*params[i].number, 4);
      return;
    }
  }
  Serial.println("Unknown command. Type HELP.");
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
