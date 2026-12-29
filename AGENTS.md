# Brief for AI coding tools

This repository runs a physical robot: a three-tendon continuum arm moved by three hobby servos. Read
`README.md` for the layout, `docs/hardware.md` for the rig facts and `docs/data_collection.md` for the
workflow. Do not guess hardware values; ask the user if they are not written there.

## Safety
- Do not run `host/run_chunk.py`, connect with `host/control_window.py` or upload firmware unless
  the user says the rig is ready. All of these can move the arm, and a reset makes the servos jump to 0°.
- Keep servo commands within 0 to 135°. `ANGLE_LIMIT` is set in the firmware, `run_chunk.py`,
  `control_window.py`, `make_chunks.py` and `random_chunk.py`. Do not raise it without the rig owner's agreement.
- PCA9685 channels 1, 2 and 3 drive the arm. Drive another channel only when the user
  has chosen it in `control_window.py`.

## Facts that are easy to get wrong
- Home is **0°, 0°, 0°**, not 90°.
- Servo angles are commanded, not measured. There is no position feedback.
- `OK` means the commanded move has finished. It does not prove that the arm moved: the firmware also
  replies `OK` when the PCA9685 is missing.
- Commands are whole degrees. The firmware finishes one move before it reads the next.
- Positions are in mm from the arm's rest position: X = front view right, Y = side view right, Z = up.
- The same command does not always give the same position. The soft core recovers slowly, so the tip
  depends on earlier moves as well as on the current command.
- `data/dataset_3d.csv` has 73 points, all approached from home. It contains no continuous motion.

## Working on the code
- Run the tests with `python -m pip install pytest`, then `python -m pytest`. They need no hardware. The
  firmware tests need `g++` on Linux or macOS and are skipped on Windows.
- Firmware changes must also compile for `esp32:esp32:esp32s3`. GitHub Actions checks this.
- If you change the serial protocol, update the sketch, `run_chunk.py`, `control_window.py`,
  `docs/hardware.md` and the tests together.
- Record changes that affect measurements in `CHANGELOG.md`.
- Never overwrite raw videos or logs. `run_chunk.py` replaces an existing `<chunk>_log.csv`.
