# Collecting tip positions

The scripts assume that the front and side recordings of a chunk use the same command file. Run every
command below from one working folder outside the repository, and replace `RIG` with the path to it.

## 1. Make the command files
```
python RIG/host/make_chunks.py
```
This writes three files of 50 points, about 6 minutes each. Use `--help` to change the angles, the number
of points or the reference point. To write your own, use the columns `seq,label,a1,a2,a3`, where `label` is
`grid`, `test` or `ref`.

To try out the arm first, `python RIG/host/random_chunk.py` writes `random1.csv` with 10 random points
between 10 and 30°. Use `--points` and `--max` to change that. It has no reference points.

## 2. Set up the camera
- Fix the camera on a tripod, square to the arm. Front and side views must be 90° apart.
- The tip needs a red marker. Keep other red objects, such as wires, out of its travel area.
- Keep a textured object that never moves in view. It is used to remove camera movement.
- Record a short clip with a ruler held in the arm's plane.

```
python RIG/host/tip_analysis.py setup scale_front.mp4 --ruler-mm 150 --view front
```
Click both ends of the ruler, then draw a box around the still object and one around the tip's travel
area. This writes `setup_front.json`. Repeat with `--view side`. Do it again whenever the camera moves.

## 3. Record
Check for `PCA9685 found` in the Serial Monitor, then close it.

```
python RIG/host/run_chunk.py COM5 chunk1.csv
```
On Linux or macOS, use a port such as `/dev/ttyACM0`. Start filming, leave the arm still for 5 s, then
press Enter. For each point the arm moves for 1 s, holds for 3 s, goes home over 2 s and waits 1 s. Add a
number at the end to change that last wait, for example `chunk1.csv 5`. Ctrl+C stops and sends the arm home.

The times go to `chunk1_log.csv`. **A second run of the same file replaces this log**, so rename it before
you film the other view, for example to `chunk1_front_log.csv`.

## 4. Track the tip
Put each video in its own folder: `c1f` for chunk 1 front, `c1s` for chunk 1 side, and so on.

```
python RIG/host/tip_analysis.py track c1f/front1.mp4 chunk1_front_log.csv setup_front.json --anchor-refs
```
Check two pictures before you trust the numbers:
- `front1_lock.png`: the yellow circle must be on the tip.
- `front1_timeline.png`: the dark green bands must sit on flat parts of the curve.

If the tip is lost, `tip_analysis.py check` shows what the red detector sees at chosen times. The start of
motion is assumed to come 0.3 s after the command; change it with `--latency`.

## 5. Merge the views
```
python RIG/host/merge_views.py
```
This writes `dataset_3d.csv`. Points are dropped if either view was unusable or if the two heights differ
by more than 3 mm. The script also prints how much the repeated reference point varied. No model trained on
the data can be expected to predict much better than that.

## 6. Fit the models
```
python RIG/host/fit_models.py dataset_3d.csv
```
