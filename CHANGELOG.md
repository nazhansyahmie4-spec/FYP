# Changelog

## Unreleased (becomes v1.0.0 after a run on the real arm)

The original Arm B code, organised as a repository. The first commit holds the original files unchanged.

- Firmware: a move time of 0 or less is treated as 1 ms. A negative time used to hang the controller.
  Normal moves are unchanged.
- `run_chunk.py`: refuses angles that are not whole degrees from 0 to 135, because the firmware would
  change them and the log would be wrong. Stops at once if the firmware replies `ERR`.
- `control_window.py`: new. Moves the servos by hand with sliders and lets
  you choose the plug of each servo.
- Firmware: new `M` command that moves servos on any chosen plugs. `A` and `H` work as before.
- `make_chunks.py`: new. It replaces the original command files, which were not kept.
- `random_chunk.py`: new. Writes chunks of random points, small angles by default, for trying out the rig.
- `repeat_return.py`: new. Calculates repeatability per target and the return to rest from a two-camera run.
- Tests: new.
