# robot-arm-test-firmware

DM-MC-02 (STM32H723) unloaded nine-motor test. **START applies continuous positive
MIT torque to every motor after all nine enable acknowledgements.** Secure each housing,
clear the shafts and have a physical power cutoff available. Open-loop torque can accelerate
an unloaded motor to the overspeed trip quickly. It cannot regulate speed or hold a load.

## Wiring

All nine motors are on **CAN2 (P8)**, CAN FD at 1 Mbit/s nominal and 5 Mbit/s data. CAN1 and CAN3
are not opened.

- Every node shares ground; 120 Ω at both ends of the bus.
- Every motor must use the same FD data rate; a classic-only device must not share this bus.
- The probe's USB port is not used; the host opens the board's USB-C port.

## Motor setup

Before the firmware can control the arm, each motor must be configured with the DAMIAO tool:

| Setting | Value |
|---|---|
| CAN ID | 1-9, as in the table below |
| MST_ID (feedback ID) | **CAN ID + 0x10** (0x11-0x19, decimal 17-25) |
| PMAX | π rad |
| VMAX / TMAX | match the table below |
| CAN FD | enabled, 1 Mbit/s nominal / 5 Mbit/s data |

The firmware uses the catalogue's model defaults: PMAX = π and the VMAX/TMAX in the table below. If
a motor's registers differ, the positions, speeds and torques on that joint are scaled wrongly even
though the frames are valid.

## Joint table

All torque values are output N·m. VMAX and the trip threshold are in output rad/s.
TMAX is the register scale, independent of the software limit. No extra gear conversion is applied.

| Joint | CAN ID | MST_ID (hex) | Model | VMAX | TMAX | Preset | Limit | Speed trip |
|---|---|---|---|---|---|---|---|---|
| Upright, J0, J1 | 1–3 | 0x11–0x13 | DM6248P | 7 | 30 | 8 | 8 | 5.6 |
| J2, J3, J4 | 4–6 | 0x14–0x16 | DM4340 | 10 | 28 | 8 | 8 | 8 |
| J5 | 7 | 0x17 | DM4310P | 30 | 12.5 | 3.5 | 3.5 | 24 |
| J6, J7 | 8–9 | 0x18–0x19 | DM3507 | 48 | 3 | 0.8 | 0.8 | 38.4 |

Confirm each motor's actual registers and CAN FD support before START. The firmware does
not reprogram the motor. Verify J6 separately because the reference table lists 10:1
for J6 and 7:1 for J7, while the shared catalogue describes the 7:1 DM3507.

## USB control

Connect USB CDC ACM (0xC0DE:0xCAFE), open Arm analysis and press STATUS if necessary.
The GUI checks the torque firmware notice and recent feedback from all nine motors.
The v2 profile uses each software limit as the preset. The GUI shows the fixed presets alongside measured torque. The firmware ignores position
and gain commands and keeps Kp and Kd at zero. No PID speed loop is active.

- START requires fresh feedback. The board first sends zero torque and waits up to 1 s
  for all nine motors to acknowledge enabled after START. No automatic restart.
- STOP discards pending setpoints and repeats disable frames for 500 ms. Allow that
  interval before another START. USB disconnect and a missing PING for 3 s also stop the run.
- PING is sent every second while telemetry is fresh. CAPS, STATUS and HELP are read-only.
- A fault, unexpected disable, speed at or above 80% of catalogue VMAX in either direction
  or feedback age of 10 ms during torque operation stops the entire group. These software
  checks depend on working feedback and cannot guarantee a physical stopping distance.

The board attempts one standard `$S` and one `$P` line per 1 ms tick. The `$P` angle
target is NaN in torque mode. USB backpressure drops reports instead of blocking CAN.
Inspect sequence gaps, telemetry drops and loop overruns. The GUI counts received `$S`
lines and summed TX/RX counts per second of board time. Lost USB lines reduce these totals.

## Bus load

The loop computes a fresh MIT command for each of the nine joints every millisecond. It
submits five commands at the start of the tick and four at 400 µs. The CAN2 software queue holds
eight frames. A full queue pauses the batch until the next opportunity, with a final retry at
700 µs. The next tick replaces stale setpoints and resumes with the first unsent joint.

Startup substitutes at most one enable frame per millisecond. Stop discards pending
motion and startup frames in the scheduler and prioritizes disable frames.

Nine commands and nine replies per millisecond cost about 108% of nominal capacity under the
repository's conservative estimate of 60 µs per frame, before startup traffic. The 1 kHz
schedule requires a measured bus time below 1 ms for all nine exchanges. Check `tx_fail` in
`$S` and measure command and reply intervals for every ID with a CAN FD analyzer. Successful
enqueueing alone does not establish a 1 kHz rate at the motors.

## Build and flash

```sh
./build_flash.command      # macOS/Linux
.\build_flash.ps1          # Windows
```

or

```sh
cargo build --release
probe-rs download --chip STM32H723VGTx --verify \
  target/thumbv7em-none-eabihf/release/robot-arm-test-firmware
probe-rs reset --chip STM32H723VGTx
```

Checks:

```sh
cargo fmt --check
cargo clippy --release -- -D warnings
cargo build --release
```

For host tests on Windows, run `cargo test --lib --target x86_64-pc-windows-msvc`.
Hardware timing and motor behavior require a bench test.
