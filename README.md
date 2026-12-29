# Continuum robot rig (Arm B)

Firmware and PC tools for a three-tendon, servo-driven continuum arm. You send servo angles, film the
arm from the front and the side, and get the 3D tip position for each command.

```
chunk1.csv ──> run_chunk.py ──USB──> ESP32 ──> 3 servos ──> arm
                    │                                        │ phone video, front and side
                    └── chunk1_log.csv ──> tip_analysis.py <─┘
                                                │ points per view
                                          merge_views.py ──> dataset_3d.csv ──> fit_models.py
```

| Folder | What is in it |
|---|---|
| `firmware/esp32_servo_player/` | Arduino sketch for the ESP32-S3 |
| `host/` | The PC scripts. Each one explains its options with `--help` or in its first lines |
| `data/` | 73 measured tip positions from the original rig |
| `docs/hardware.md` | Wiring, serial protocol, dimensions, known limits |
| `docs/data_collection.md` | How to record and process a run, step by step |
| `cad/` | Shared CAD files (none yet) |
| `tests/` | Checks that run without the rig |
| `AGENTS.md` | Short brief for AI coding tools |

## Install

You need Python (tested with 3.13), Git and the Arduino IDE.

```
git clone https://github.com/Nasser-pixel/continuum-robot-rig.git
cd continuum-robot-rig
python -m venv .venv
.venv\Scripts\activate             # Windows
source .venv/bin/activate          # Linux or macOS
python -m pip install -r requirements.txt
```

Check the install without the rig by fitting the original data. The Gaussian process should score about
1.97 mm on the test set and 3.17 mm in cross-validation:

```
python host/fit_models.py data/dataset_3d.csv
```

## Load the firmware

1. In the Arduino IDE, install the **esp32** boards package by Espressif and the library
   **Adafruit PWM Servo Driver Library**.
2. Open `firmware/esp32_servo_player/esp32_servo_player.ino` and select your ESP32-S3 board and port.
3. **Keep clear of the arm.** At every power-up or reset the servos jump to 0° at full speed.
4. Upload, then open the Serial Monitor at 115200 baud and press reset. You should see `PCA9685 found`
   and `READY`.
5. Close the Serial Monitor before running `run_chunk.py`, because only one program can use the port.

**PlatformIO instead of the Arduino IDE:** install the PlatformIO IDE extension in VS Code and open this
folder. `platformio.ini` already selects the board and library. In a PlatformIO terminal, use `pio run` to
build, `pio run -t upload` to upload and `pio device monitor` for the Serial Monitor. The same safety
warning applies.

## Move the servos by hand

```
python -m pip install pyserial
python host/control_window.py
```

This opens a window with a slider for each servo, a speed limit, Home and Stop. Close the Serial Monitor
first. **Keep clear when you click Connect**, because connecting can reset the board. If the sliders stay
locked, click Home. Click Home again before you close the window, so the servos don't jump next time.
Stop holds the servos where they are, still powered. In an emergency, cut the 12 V.

**Plugs:** the menu beside each servo sets which PCA9685 plug it is on, and the window remembers it. The
numbers are the ones printed on the board, starting at 0. Plugs other than 1, 2 and 3 need the current
firmware. `run_chunk.py` ignores this setting and always uses plugs 1, 2, 3 in that order.

Then follow [docs/data_collection.md](docs/data_collection.md).

## Getting updates

Run `git pull`. Read [CHANGELOG.md](CHANGELOG.md) before collecting more data: if the firmware or the
hardware changed, old and new recordings may not be comparable. Note the version (`git describe --tags --always`)
with every recording session.
