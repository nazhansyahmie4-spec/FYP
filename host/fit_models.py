"""fit_models.py - predict the tip position (X, Y, Z) from the three servo angles.

Usage: python fit_models.py dataset_3d.csv
Needs: pip install scikit-learn   (numpy and matplotlib are already installed)

Compares four models and reports how well each one predicts points it has never seen:
 1. look-up table (average of the 3 nearest measured points)
 2. polynomial regression (degree 3, ridge)
 3. small neural network (2 hidden layers of 32)
 4. Gaussian process (smooth interpolation, good for small datasets)
Scores:
 - TEST SET: models trained on the grid points, scored on the held-out random 'test' points
 - 5-FOLD CROSS-VALIDATION on every point (more stable when the test set is small)
Writes model_results.csv, pred_vs_meas.png and workspace_3d.png.
"""
import argparse
import csv
import sys
import warnings

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

warnings.simplefilter("ignore")  # hide scikit-learn convergence chatter

try:
    from sklearn.gaussian_process import GaussianProcessRegressor
    from sklearn.gaussian_process.kernels import RBF, ConstantKernel as C, WhiteKernel
    from sklearn.linear_model import Ridge
    from sklearn.model_selection import KFold
    from sklearn.neighbors import KNeighborsRegressor
    from sklearn.neural_network import MLPRegressor
    from sklearn.pipeline import make_pipeline
    from sklearn.preprocessing import PolynomialFeatures, StandardScaler
except ImportError:
    sys.exit("scikit-learn is not installed. Run: python -m pip install scikit-learn")


def make_models():
    return {
        "Look-up (3 nearest points)":
            lambda: make_pipeline(StandardScaler(),
                                  KNeighborsRegressor(n_neighbors=3, weights="distance")),
        "Polynomial (degree 3, ridge)":
            lambda: make_pipeline(StandardScaler(), PolynomialFeatures(degree=3), Ridge(alpha=1.0)),
        "Small neural network (2x32)":
            lambda: make_pipeline(StandardScaler(),
                                  MLPRegressor(hidden_layer_sizes=(32, 32), solver="lbfgs",
                                               max_iter=2000, random_state=0)),
        "Gaussian process (RBF)":
            lambda: make_pipeline(StandardScaler(), GaussianProcessRegressor(
                C(1.0) * RBF([1.0, 1.0, 1.0], (0.05, 50.0)) + WhiteKernel(0.01, (1e-6, 1.0)),
                normalize_y=True, n_restarts_optimizer=3, random_state=0)),
    }


def metrics(true, pred, arm_len):
    err = np.linalg.norm(pred - true, axis=1)
    rmse = np.sqrt(((pred - true) ** 2).mean(axis=0))
    return dict(rmse_X=rmse[0], rmse_Y=rmse[1], rmse_Z=rmse[2],
                mean_3d=err.mean(), max_3d=err.max(), pct_arm=100 * err.mean() / arm_len)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("dataset")
    ap.add_argument("--arm-length", type=float, default=290.0)
    ap.add_argument("--keep-refs", action="store_true",
                    help="keep every repeated reference measurement as its own point")
    a = ap.parse_args()

    rows = list(csv.DictReader(open(a.dataset)))
    A = np.array([[float(r["a1"]), float(r["a2"]), float(r["a3"])] for r in rows])
    P = np.array([[float(r["X"]), float(r["Y"]), float(r["Z"])] for r in rows])
    lab = np.array([r["label"] for r in rows])

    refs = P[lab == "ref"]
    if len(refs) >= 2:
        sd = refs.std(axis=0)
        print(f"Noise floor from the repeated reference point: std X {sd[0]:.2f}, Y {sd[1]:.2f}, "
              f"Z {sd[2]:.2f} mm. A model can't be much better than this.")
        if not a.keep_refs:
            # the same command measured several times would leak between training and
            # validation folds and flatter the scores, so keep it as ONE averaged point
            idx = np.where(lab == "ref")[0]
            P[idx[0]] = P[idx].mean(axis=0)
            keep = np.ones(len(A), bool)
            keep[idx[1:]] = False
            A, P, lab = A[keep], P[keep], lab[keep]
            print(f"The {len(idx)} repeated reference measurements were averaged into one point "
                  f"(use --keep-refs to disable).")

    test = lab == "test"
    train = ~test
    print(f"{len(A)} points: {train.sum()} for training (grid + ref), {test.sum()} held-out test points.")
    if test.sum() < 8:
        print("(few test points - lean on the cross-validation numbers)")

    models = make_models()
    table = []
    oof_preds = {}
    for name, factory in models.items():
        row = dict(model=name)
        if test.sum() >= 3:
            m = factory().fit(A[train], P[train])
            for k, v in metrics(P[test], m.predict(A[test]), a.arm_length).items():
                row["test_" + k] = v
        pred = np.zeros_like(P)
        for tr, te in KFold(5, shuffle=True, random_state=0).split(A):
            pred[te] = factory().fit(A[tr], P[tr]).predict(A[te])
        oof_preds[name] = pred
        for k, v in metrics(P, pred, a.arm_length).items():
            row["cv_" + k] = v
        table.append(row)

    cols = list(table[0].keys())
    with open("model_results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in table:
            w.writerow({k: (round(v, 2) if isinstance(v, float) else v) for k, v in r.items()})

    print(f"\nMean 3D error in mm (and % of the {a.arm_length:.0f} mm arm length)")
    print(f"{'model':<30}{'test set':>18}{'cross-validation':>22}")
    for r in table:
        t = f"{r['test_mean_3d']:.2f} ({r['test_pct_arm']:.1f}%)" if "test_mean_3d" in r else "-"
        c = f"{r['cv_mean_3d']:.2f} ({r['cv_pct_arm']:.1f}%)"
        print(f"{r['model']:<30}{t:>18}{c:>22}")
    print("\nPer-axis RMSE, cross-validation (mm):")
    for r in table:
        print(f"{r['model']:<30} X {r['cv_rmse_X']:.2f} Y {r['cv_rmse_Y']:.2f} Z {r['cv_rmse_Z']:.2f} "
              f"max 3D error {r['cv_max_3d']:.1f}")

    # ------------------------------------------------------------ graphs
    fig, ax = plt.subplots(len(models), 3, figsize=(11, 3.2 * len(models)))
    for i, (name, pred) in enumerate(oof_preds.items()):
        for j, axis in enumerate("XYZ"):
            a_ = ax[i, j]
            a_.scatter(P[:, j], pred[:, j], s=10)
            lo, hi = P[:, j].min(), P[:, j].max()
            a_.plot([lo, hi], [lo, hi], "k--", lw=0.8)
            a_.set_xlabel(f"measured {axis} (mm)")
            a_.set_ylabel(f"predicted {axis} (mm)")
            a_.set_title(name if j == 0 else "", fontsize=9, loc="left")
            a_.grid(alpha=0.3)
    fig.suptitle("Predicted vs measured tip position (5-fold cross-validation)")
    fig.tight_layout()
    fig.savefig("pred_vs_meas.png", dpi=130)

    fig = plt.figure(figsize=(7, 6))
    ax3 = fig.add_subplot(111, projection="3d")
    sc = ax3.scatter(P[:, 0], P[:, 1], P[:, 2], c=P[:, 2], cmap="viridis", s=14)
    ax3.scatter([0], [0], [0], c="r", marker="x", s=60, label="rest")
    ax3.set_xlabel("X (mm)")
    ax3.set_ylabel("Y (mm)")
    ax3.set_zlabel("Z (mm, up)")
    ax3.set_title("Measured tip positions (reachable workspace)")
    fig.colorbar(sc, shrink=0.6, label="Z (mm)")
    fig.tight_layout()
    fig.savefig("workspace_3d.png", dpi=130)
    print("\nWrote model_results.csv, pred_vs_meas.png, workspace_3d.png")


if __name__ == "__main__":
    main()
