# Helicopter firmware

Open **MorpheusHelicopter/MorpheusHelicopter.ino** in Arduino IDE on the Arduino Due.
Default values are in **MorpheusHelicopter/Config.h**. Most flight-control
settings can also be changed live through Serial Monitor without uploading again.
The CPP files separate hardware, rotor measurement, PIDF, mixing and the flight loop.

## Controls

| Input | Function |
| --- | --- |
| CH1 | Manual roll cyclic |
| CH2 | Manual pitch cyclic (reversed compared with previous build; full 20° travel) |
| CH3 | Collective (−20° to +20°, center +5° down); direct thrust in yaw test |
| CH4 | Yaw target rate, limited to a configurable lead ahead of actual heading |
| CH5 | Spare |
| CH6 | Motor run switch: OFF first, then ON to arm |

In flight mode the rotor uses one adjustable **targetRpm** with a PIDF and optional
feedforward. There is **no target RPM ramp** and **no ESC output ramp**.
The yaw PIDF drives the axle motor directly within its configured PWM limit.
Roll and pitch cyclic are manual; they have **no IMU self-leveling**.

The default gains and feedforwards in Config.h are zero commissioning values.
**Set and test the gains before running the rotor.** These sources have not been
verified by flight tests.

## Starting and stopping

- Power up with CH6 OFF. CH3 should be at 1500 us in governor mode, or
  2000 us (throttle OFF) in manual-thrust yaw tuning mode.
- Let the helicopter mechanisms settle (default 3 seconds). Check their actual
  positions, as there is no position feedback.
- Switch CH6 ON deliberately. The motors cannot arm just because the radio
  receiver powers up with CH6 high.
- CH6 OFF immediately commands zero axle drive and zero wing-motor commands.
  After the initial settling time, collective and cyclic still move the flaperons
  with CH6 OFF so you can check direction without spinning the motors.
  RC loss, missing LoRa transmission, encoder loss, a yaw-IMU loss, an
  excessive loop gap or rotor overspeed also stop the run. After an interruption,
  return CH6 OFF before trying again.
- The Nano independently returns both ESCs to 1000 us after 500 ms without a
  valid six-byte radio packet. It has no acknowledgement channel.

**The RPM and yaw controllers are not a substitute for physical restraint or
an independent propulsion cutoff during ground testing.** The first powered
test should be with the fuselage rigidly secured and the rotor area clear.

## Mechanical and radio configuration

- Due pin 39: tail locked 1000 us.
- Due pin 43: H-tail folded 1000 us.
- Due pin 45: wing unlocked 900 us.
- Other Due servos (47/49/51): 1500 us. Servo bounds: 500–2500 us.
- Nano D4: physical left wing, packet byte 0.
- Nano D6: physical right wing, packet byte 1.
- Nano D8 and D7: left and right ESC.
- Positive flaperon degrees mean downward deflection in helicopter orientation.
  The calibrated Nano tables are in
  [Calibration.h](../nano-receiver/NanoFlaperonReceiver/Calibration.h).
- The AS5600 encoder uses 1.34375 sensor turns per rotor turn. Start with the
  right wingtip to aircraft right. The geared encoder cannot find absolute
  rotor phase after an unknown startup orientation.
- The radio protocol remains six bytes, 433 MHz, SF7, 500 kHz bandwidth,
  CR 4/5, hardware CRC plus XOR checksum. Radio packet spacing is a target,
  not a guaranteed receive rate.

## Tests

| Sketch | Purpose |
| --- | --- |
| MorpheusHelicopter.ino | Full helicopter configuration |
| examples/RpmTuning/RpmTuning.ino | RPM PIDF and collective; yaw/cyclic disabled |
| examples/YawTuning/YawTuning.ino | Manual wing thrust and yaw PIDF; cyclic disabled |
| [Helicopter lift balance](../../experiments/helicopter-lift-balance/) | CH3 throttle, CH2 collective, serial flap difference and IMU plots |
| [Helicopter thrust balance](../../experiments/helicopter-thrust-balance/) | CH3 throttle, serial left/right ESC difference |

The example sketches reuse the main folder as an Arduino library. Install or
symlink that folder in the Arduino sketchbook libraries directory, or use the
`--library` option in Arduino CLI. The older manual RPM/yaw experiments are
retained as historical comparisons and are **not** the current flight firmware.

## Live tuning from Serial Monitor

Use **115200 baud**, line ending **Newline**. A `SET` command works both with
CH6 ON and with CH6 OFF. `GET` reads one setting. `HELP` lists the main names.
Changes take effect immediately but are **not saved after reboot**; copy good
settings into Config.h.

| Command example | Effect |
| --- | --- |
| `SET RPM 65` | Set rotor target to 65 RPM; `SET RPM 0` stops governor output |
| `SET ESC 40` | Set governed ESC limit on the 0–255 command scale |
| `SET P 0.1`, `SET I 0.02`, `SET D 0` | Tune RPM PIDF in flight/RPM test, or yaw PIDF in yaw test |
| `SET FR 0.4`, `SET FC 0` | RPM feedforward settings (yaw test uses FR for yaw feedforward) |
| `SET RPM_P 0.1`, `SET YAW_P 1.0` | Explicitly tune either controller in any sketch |
| `SET COL_LOW -20`, `SET COL_MID 5`, `SET COL_HIGH 20` | Set collective endpoints and center |
| `SET PITCH 20`, `SET ROLL 5` | Set symmetric cyclic travel (degrees) |
| `SET PITCH_DIR -1`, `SET COL_DIR -1` | Reverse pitch or collective without reuploading |
| `SET L_TRIM 1`, `SET R_TRIM 0` | Physical left/right flaperon trim in degrees |
| `SET PHASE 90`, `SET DELAY 15` | Cyclic phase (degrees) and actuator lag (ms) |
| `SET YAW_RATE 30`, `SET YAW_LEAD 3` | Yaw target limits |
| `GET RPM`, `GAINS`, `VIEW CYCLIC` | Read a value, show gains, select plotted signals |

`SET PITCH` sets both positive and negative travel together.
Use `SET PITCH_NEG` for asymmetric travel. Positive flaperon angle means
**down**, and the physical Nano calibration limits all final outputs to
**−20° to +20°**. At a +5° neutral pitch, adding 20° cyclic may saturate the
positive side at +20°; this is intentional independent surface clipping.

The **Nano firmware and six-byte radio protocol are unchanged**.
The Due still requires a deliberate CH6 off/on for motor arming and stops on
loss of essential control signals. There are no extra operator-facing fault
states or error-recovery sequences.

## Build and verification

Install Arduino SAM Boards for Due, plus **Servo**, **LoRa (Sandeep Mistry)** and
**Adafruit MPU6050** (including its dependencies). Use Arduino AVR Boards
for the separate Nano receiver.

```sh
heli=firmware/helicopter-mode/MorpheusHelicopter
arduino-cli compile --fqbn arduino:sam:arduino_due_x "$heli"
arduino-cli compile --fqbn arduino:sam:arduino_due_x --library "$heli" "$heli/examples/RpmTuning"
arduino-cli compile --fqbn arduino:sam:arduino_due_x --library "$heli" "$heli/examples/YawTuning"
bash firmware/helicopter-mode/tests/run.sh
```

The host tests check control calculations and simulated arming/shutdown.
A passing software build is **not** a substitute for checking motor direction,
servo travel, RPM sensor polarity and physical behaviour on the secured stand.
