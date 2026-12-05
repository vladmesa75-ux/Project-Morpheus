#pragma once

#include <stdint.h>

namespace heli {

enum class RotorMode { Off, Manual, Governor };
enum class CollectiveMode { Stick, Fixed };
enum class YawMode { Off, Rate, Heading };
enum class Profile { Flight, RpmTuning, YawTuning };
enum class View { Status, Rpm, Yaw, Cyclic, All };
struct Modes {
  RotorMode rotor;
  CollectiveMode collective;
  YawMode yaw;
  bool rollCyclic, pitchCyclic;
};
struct Gains {
  float kp, ki, kd, integralLimit, derivativeFilterSeconds;
};
struct Stick {
  uint8_t channel;
  uint16_t lowUs, centerUs, highUs, deadbandUs;
};
struct Travel {
  float neutral, negativeTravel, positiveTravel;
};
struct Surface {
  float minDeg, maxDeg, trimDeg, stoppedDeg, faultDeg;
  int signToNano;
};
struct Motor {
  float scale, offset;
};

namespace cfg {
// The main flight sketch and both tuning sketches compile this same file.
// Channel numbers below are the labels on the transmitter (1 through 6).
constexpr Modes flight = {RotorMode::Governor, CollectiveMode::Stick, YawMode::Heading, true, true};
// CH2 pitch direction reversed. Swap 1000/2000 to change direction.
constexpr Stick roll = {1, 1000, 1500, 2000, 8}, pitch = {2, 2000, 1500, 1000, 8};
constexpr Stick collective = {3, 2000, 1500, 1000, 8}, yaw = {4, 1000, 1500, 2000, 10};
constexpr uint8_t rotorSwitchChannel = 6;
constexpr bool switchHighRuns = true;
constexpr int switchLowUs = 1600, switchHighUs = 1750;
constexpr int throttleOffUs = 2000, throttleFullUs = 1000, throttleOffToleranceUs = 15;
constexpr int governorStartToleranceUs = 35;

// Physical pitch is -20..+20 degrees; neutral is +5 degrees DOWN.
// Positive = down for BOTH calibrated Nano flaperons (left D4, right D6).
constexpr float collectiveLowDeg = -20, collectiveCenterDeg = 5, collectiveHighDeg = 20;
constexpr float fixedCollectiveDeg = 5;
// Cyclic adds to collective, then each surface is clamped to -20..+20.
constexpr Travel rollCyclic = {0, 5, 5}, pitchCyclic = {0, 20, 20};
// Nano table is calibrated in helicopter orientation: positive = downwards.
// Physical left wing = D4 / byte 0; physical right = D6 / byte 1.
constexpr Surface leftSurface = {-20, 20, 0, 0, 0, +1}, rightSurface = {-20, 20, 0, 0, 0, +1};
constexpr float phaseOffsetDeg = 0, commandDelayMs = 0;
constexpr float cyclicEngageRpm = 40, cyclicDropoutRpm = 30;

// Rotor RPM PIDF. Commands and integral limits are in ESC byte units.
// F = target RPM * (ffPerRpm + ffPerRpmDegree * abs(collective - center)).
constexpr Gains rpmGains = {0, 0, 0, 40, 0.05f};
constexpr float rpmFfPerRpm = 0, rpmFfPerRpmDegree = 0;
constexpr float targetRpm = 50;
constexpr uint32_t governorIntervalUs = 10000;
constexpr float governorEscMax = 64, manualEscMax = 255;
constexpr Motor leftEsc = {1, 0}, rightEsc = {1, 0};
constexpr float overspeedRpm = 75;

// Heading mode uses heading error, filtered gyro damping and a bounded moving
// target. Rate mode uses separate gains because its error has different units.
constexpr Gains headingGains = {0, 0, 0, 40, 0.025f}, rateGains = {0, 0, 0, 40, 0.025f};
constexpr float yawMaxRateDps = 30, yawMaxLeadDeg = 3;
constexpr float yawFfBias = 0, yawFfPerRpm = 0, yawFfPerTargetDps = 0;
constexpr uint32_t yawIntervalUs = 5000;
constexpr int axleSign = 1, axleDeadband = 4;
constexpr float axleMaxPwm = 80;

// Right wingtip to aircraft right at boot; CCW viewed from above is positive.
// Change encoderSign if a hand turn toward the nose reads negative.
constexpr float encoderTurnsPerRotorTurn = 1.34375f, phaseZeroDeg = 0;
constexpr int encoderSign = 1;
constexpr uint32_t sampleUs = 5000, rpmWindowUs = 100000, encoderStaleUs = 35000;
constexpr float maxEncoderDps = 3500, encoderSlackDeg = 3;
constexpr float rpmAlpha = 0.25f, rpmZeroBand = 0.5f;
constexpr uint32_t imuStaleUs = 40000, controlGapUs = 50000;
constexpr bool calibrateGyro = true;
constexpr unsigned gyroSamples = 1000;
constexpr float yawGyroTrimDps = 0, yawDeadbandDps = 0.05f, attitudeTimeConstantS = 0.25f;
constexpr int yawGyroSign = 1;
// Adafruit MPU6050 range/bandwidth enum names; consumed by Hardware.cpp.
#define MORPHEUS_ACCEL_RANGE MPU6050_RANGE_8_G
#define MORPHEUS_GYRO_RANGE MPU6050_RANGE_500_DEG
#define MORPHEUS_IMU_FILTER MPU6050_BAND_94_HZ

constexpr uint8_t rcPins[6] = {48, 46, 44, 42, 40, 38};
constexpr int rcMinValidUs = 800, rcMaxValidUs = 2200;
constexpr uint32_t rcTimeoutUs = 100000, mechanismSettleMs = 3000;
constexpr uint8_t servoPins[6] = {39, 43, 45, 47, 49, 51};
constexpr int servoMinUs = 500, servoMaxUs = 2500;
// Same order as servoPins: tail locked, H-tail folded, wing released, spares.
constexpr int mechanismUs[6] = {1000, 1000, 900, 1500, 1500, 1500};
constexpr uint8_t axlePinA = 4, axlePinB = 5;
constexpr uint8_t imuAddress = 0x68, encoderAddress = 0x36;
constexpr uint32_t imuBusHz = 400000, encoderBusHz = 400000;
constexpr uint8_t radioCs = 10, radioReset = 9, radioDio = 2, radioSf = 7, radioCr = 5;
constexpr long radioHz = 433000000L, radioBandwidthHz = 500000L;
constexpr int radioDbm = 17;
constexpr uint32_t txSpacingUs = 10000, txTimeoutUs = 250000; // 100 Hz target; 0: as soon as free

constexpr bool usbEnabled = true, openLogEnabled = true;
constexpr unsigned long usbBaud = 115200, openLogBaud = 115200;
constexpr uint32_t usbIntervalMs = 100, openLogIntervalMs = 100;
constexpr View usbView = View::Status, openLogView = View::All;
// Logs are intentionally fixed and concise. Serial Plotter supports VIEW commands.
static_assert(encoderTurnsPerRotorTurn > 0 && targetRpm > 0 &&
              governorEscMax <= 255 && manualEscMax <= 255,
              "Check rotor and ESC settings");
} // namespace cfg
} // namespace heli
