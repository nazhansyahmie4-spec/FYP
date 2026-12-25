# Data

`dataset_3d.csv` holds 73 tip positions measured on the original rig, before any later tendon or mounting
changes. 59 are `grid` points and 14 are random `test` points.

| Column | Meaning |
|---|---|
| `chunk`, `seq` | Recording and position within it |
| `label` | `grid` or `test` |
| `a1`, `a2`, `a3` | Commanded servo angles (degrees) |
| `X`, `Y`, `Z` | Tip position (mm from rest) |
| `dz` | Front-view height minus side-view height (mm) |

Range: X −103.26 to 93.82, Y −126.20 to 19.98, Z 0.86 to 72.34 mm.

Things to know before using it:

- It covers 59 of the 125 combinations of its grid angles. Why the others are missing was not recorded;
  `merge_views.py` drops points that were not usable in both views.
- The repeated reference points are not in the file, so it cannot tell you how repeatable the arm is.
- The arm went home between points, so it says nothing about continuous motion.
- The original videos, logs and tracking files are not available.

Mean 3D error of the four models in `fit_models.py` on this file, in mm:

| Model | Test set | Cross-validation |
|---|---|---|
| Look-up (3 nearest) | 7.72 | 17.01 |
| Polynomial (degree 3) | 5.48 | 6.40 |
| Neural network (2×32) | 3.09 | 5.06 |
| Gaussian process | 1.97 | 3.17 |

The neural network changes by a few hundredths of a mm between library versions.
