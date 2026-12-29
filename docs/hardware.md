# Hardware

## Arm
| | |
|---|---|
| Length | 290 mm, hanging down from an overhead plate |
| Disc diameter | 30 mm |
| Drive pulley radius | 22.5 mm (135° pulls about 53 mm of tendon) |
| Tendon 1 | Straight |
| Tendon 2 | Helical, clockwise, +240° |
| Tendon 3 | Helical, counter-clockwise, −240° |

No tendon opposes another. Only the arm's own stiffness and weight bring it back.

## Electronics
| Part | Job |
|---|---|
| ESP32-S3-WROOM-1 board | Receives commands over USB |
| PCA9685 at I2C address 0x40 | Generates the servo signals |
| MG996R servos | One per tendon |
| 12 V 10 A supply | Main power |
| XL4016 converter | 12 V to 6 V for the servos |
| XL4015 converter | 12 V to the logic supply |

- I2C: SDA on GPIO 1, SCL on GPIO 2, 400 kHz.
- PCA9685 channels (plugs) 1, 2 and 3 drive the servos by default. Channel 0 is unused.
- Servo signal: 50 Hz, count 102 at 0° (about 500 µs) and 512 at 180° (about 2500 µs).

## Serial protocol
115200 baud, one command per line.

| Command | Action | Reply |
|---|---|---|
| `A,a1,a2,a3,ms` | Move servos 1 to 3 to these angles over `ms` milliseconds | `OK` when the move time ends |
| `H,ms` | Move all three to 0° over `ms` milliseconds | `OK` |
| `M,p1,d1,p2,d2,p3,d3,ms` | Move the servos on plugs `p1` to `p3` (0 to 15, all different) to `d1` to `d3` degrees over `ms`. Only `control_window.py` uses it | `OK`, or `ERR` for a wrong plug |
| Anything else | Nothing | `ERR` |

`A` and `H` always use plugs 1, 2 and 3. A servo on any other plug has no signal until the first `M` command
names it, and then it can jump.

At boot the board prints `PCA9685 found` or `PCA9685 NOT FOUND ...`, then `READY`. Angles are rounded to
whole degrees and limited to 0 to 135°.

## Known limits
- **No feedback.** The angles are commands, not measurements.
- **Missing driver is not reported during a run.** `run_chunk.py` still gets `OK` if the PCA9685 is
  disconnected. Check for `PCA9685 found` at the start of each session.
- **Jump at power-up.** The firmware does not know where the servos are, so it sends them straight to 0°.
- **One move at a time.** A new command is not read until the current move ends.
- **Delay.** The arm starts moving about 100 to 200 ms after the command.
- **Slow recovery.** After a large bend the arm returns to within 4 mm in under 5 s, but 1.1 to 1.8 mm
  remained after 45 s. After severe bends, 6.0 to 9.6 mm remained when the next move started.
- **Tendon friction and slip.** Tension drifts with use, so the same command can give a different position.
