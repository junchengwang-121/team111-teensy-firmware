# Team 111 — Teensy 4.1 Firmware

Embedded firmware for the automated J-prep grinder. Built with C++ using the Arduino framework and PlatformIO.

**Current default build:** USB JSON Lines communication. Motor and grinder outputs are disabled. Hardware interoperability and motion commissioning are pending.

## Build

Open this repository in VS Code with PlatformIO, then run:

    pio run -e teensy41

The experimental legacy motion target can be compiled with:

    pio run -e legacy_motion

# Firmware protocol and commissioning
The default build uses DISP JSON Lines. See the DISP section below for host integration.
The following motion configuration and text commands apply only to the legacy_motion target.
Teensy 4.1 / PlatformIO Arduino. Legacy build: pio run -e legacy_motion.
Open this firmware folder in VS Code.

## Configuration
src/config.h contains PROVISIONAL pin assignments, driver polarity, pulses per degree/mm,
limits, maximum speeds and accelerations. HARDWARE_VERIFIED defaults false:
USB works, ARM is rejected, and motor pins are not configured.
Do not enable it until electrical interfaces and mechanical calibration are verified.
Yaw pulses/degree = driver pulses per motor revolution * motor/output ratio / 360.
Z pulses/mm = driver pulses per motor revolution * motor/screw ratio / screw lead in mm.
The example scale values are placeholders, not measurements.

## USB protocol v0 (proposed, newline-delimited ASCII)
PING -> PONG; send every 250 ms while armed.
STATUS -> current state, homed/armed flags, YAW_CMD and Z_CMD.
HOME <yaw_deg> <z_mm> -> assign current physical position manually; only disarmed.
ARM -> enable outputs after HOME and hardware verification.
MOVE <absolute_yaw_deg> <absolute_z_mm> <speed_fraction_0_to_1>
Example: MOVE 10 5 0.2
OK MOVE acknowledges acceptance. DONE means commanded pulses finished, NOT encoder-confirmed arrival.
One move at a time: wait for DONE before sending the next. No trajectory queue yet.
STOP -> immediate pulse stop and disable; manual HOME required afterward.
ESTOP -> same, with latched software fault.
RESET -> clear fault while stopped; HOME and ARM are still required.
Unknown/invalid commands produce ERR. Lines over 159 characters are rejected.
Commands are case-sensitive; host must serialize requests (no request IDs in v0).
Status is offered at 5 Hz; USB replies may be dropped when the TX buffer is full.
A missing PING for 1500 ms or closed USB connection while armed causes a fault and disable.

## Motion
Timer-based pulses, shared normalized progress with acceleration and braking speed caps.
Each axis completes its quantized pulse target; timing is subject to discrete pulse rounding.
Position is pulse-count estimate only. Both encoders remain connected to their CL57T drivers.
No encoder input, automatic homing, limit switches, physical emergency stop, alarm inputs,
camera, or pneumatic valve control is implemented because wiring is not specified.
Software STOP/ESTOP stops immediately rather than performing controlled deceleration.
Disabling a vertical-axis drive may release holding torque; mechanical holding/brake behavior
must be resolved before powered machine testing.

## Verification status
Compiled for Teensy 4.1. No board upload, waveform measurements, motor test, or machine test.
Before machine operation verify step edge polarity, pulse widths, direction setup, enable polarity,
axis signs, scale, travel limits, coordinated motion, heartbeat timeout, and fault recovery.
A physical emergency-stop circuit must operate independently of USB and this firmware.

## DISP JSON Lines firmware
The default teensy41 target runs the DISP v0.1 communication-only firmware in src/disp.cpp.
The older text command build is available separately with pio run -e legacy_motion.
Open native USB Serial from one host application, send LF-terminated JSON, and learn the
actual boot identifier from HELLO before sending PING or GET_STATUS. The draft fixture
boot identifier is a placeholder. Example first request:

    {"v":1,"type":"request","session":"00112233445566778899aabbccddeeff","seq":1,"cmd":"HELLO","data":{"client":"DISP","client_version":"1.0.11","protocol_minor":0}}

The firmware reports status at about 100 ms intervals and latches LINK_TIMEOUT after
1500 ms without a valid new heartbeat. It implements the stop acknowledgements with
outputs inactive. ARM, JOG and grinder ON are rejected as uncommissioned. MOVE_TO
requires a future protocol revision. Encoder measurements remain null.

