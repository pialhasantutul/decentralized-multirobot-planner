"""
M20: train the MLP on the M19 dataset, quantize it to int8, export it.

Steps
 1. Load ai/dataset/round0.npz (+ any DAgger rounds for this feature set).
    Validation = the last 10 % of every file (those are separate arenas, so
    validation states are not near-copies of training states).
 2. Train the float MLP (numpy, Adam, mean squared error on v/0.2 and omega/2).
 3. Quantize to int8 (planners/mlp.py: Int8MLP) and measure the extra error.
 4. Save  ai/models/mlp_policy.npz           float weights (used by --planner mlp)
          ai/models/mlp_policy_calib.npy     2,000 inputs for int8 calibration
          ai/models/mlp_policy_int8.h        C header for the ESP32 (M21)
          ai/models/training_curve.png
 5. --dagger K: K more rounds of DAgger. Each round the MLP drives (with the expert
    taking over with probability beta = 0.5^k), the expert labels every state,
    the new data is added and the MLP is trained again from scratch.

Run (from sim/):
    python make_dataset.py                      (once: round 0)
    python train_mlp.py                         (behaviour cloning only)
    python train_mlp.py --dagger 3              (the model we use; ~15 min on 4 cores)
    python train_mlp.py --features ext30 --hidden 64,64 --out ..\\ai\\models\\mlp_ext30.npz
"""
import argparse
import time
from pathlib import Path

import numpy as np

import planners.mlp as mlp_mod
from make_dataset import DATA_DIR, collect, describe, save_round
from planners.features import FEATURE_SETS
from planners.mlp import MLP, REPO_ROOT, Int8MLP, train

MODEL_DIR = REPO_ROOT / "ai" / "models"


def split(paths, n_in, val_frac=0.1):
    Xtr, Ytr, Xva, Yva = [], [], [], []
    for p in paths:
        d = np.load(p)
        X, Y = d["X"][:, :n_in], d["Y"]
        cut = int(len(X) * (1 - val_frac))
        Xtr.append(X[:cut]); Ytr.append(Y[:cut]); Xva.append(X[cut:]); Yva.append(Y[cut:])
    return np.concatenate(Xtr), np.concatenate(Ytr), np.concatenate(Xva), np.concatenate(Yva)


def fit_and_export(paths, feature_set, hidden, out, epochs, seed=0, log=print):
    log = log or (lambda *a: None)
    names = FEATURE_SETS[feature_set]
    Xtr, Ytr, Xva, Yva = split(paths, len(names))
    log(f"Training on {len(Xtr):,} samples, validating on {len(Xva):,} ({len(paths)} file(s))")
    net = MLP([len(names), *hidden, 2], seed=seed, feature_set=feature_set)
    hist = train(net, Xtr, Ytr, Xva, Yva, epochs=epochs, batch=512, seed=seed, log=log,
                 lr_drop_every=max(1, epochs // 3))
    rng = np.random.default_rng(seed)
    calib = Xtr[rng.choice(len(Xtr), min(2000, len(Xtr)), replace=False)]
    q = Int8MLP(net, calib)
    pf, pq = net(Xva), q(Xva)
    res = {
        "val_mse": float(np.mean(np.sum((pf - Yva) ** 2, axis=1))),
        "val_mse_int8": float(np.mean(np.sum((pq - Yva) ** 2, axis=1))),
        "mae_v": float(np.mean(np.abs(pf[:, 0] - Yva[:, 0])) * 0.2),
        "mae_w": float(np.mean(np.abs(pf[:, 1] - Yva[:, 1])) * 2.0),
        "mae_v_int8": float(np.mean(np.abs(pq[:, 0] - Yva[:, 0])) * 0.2),
        "mae_w_int8": float(np.mean(np.abs(pq[:, 1] - Yva[:, 1])) * 2.0),
        "int8_vs_float_w": float(np.mean(np.abs(pq[:, 1] - pf[:, 1])) * 2.0),
        "params": net.n_params, "int8_bytes": q.size_bytes,
        "train_samples": len(Xtr), "val_samples": len(Xva),
    }
    out = Path(out)
    net.save(out, **res, hidden=list(hidden), files=[Path(p).name for p in paths])
    np.save(out.with_name(out.stem + "_calib.npy"), calib)
    q.to_c_header(out.with_name(out.stem + "_int8.h"), names)
    _plot(hist, out.with_name(out.stem + "_training_curve.png"))
    mlp_mod._CACHE.clear()                  # the planner must load the new weights
    log(f"Validation: MSE {res['val_mse']:.4f} (int8 {res['val_mse_int8']:.4f})   "
        f"mean |error| v {100 * res['mae_v']:.1f} cm/s, omega {res['mae_w']:.3f} rad/s   "
        f"(int8: {100 * res['mae_v_int8']:.1f} cm/s, {res['mae_w_int8']:.3f} rad/s)")
    log(f"Model: {res['params']:,} parameters, int8 size {res['int8_bytes']:,} bytes -> {out}")
    return net, res


def _plot(hist, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    ep, tr, va = zip(*hist)
    fig, ax = plt.subplots(figsize=(5, 3.2))
    ax.plot(ep, tr, label="train")
    ax.plot(ep, va, label="validation")
    ax.set_xlabel("epoch")
    ax.set_ylabel("MSE (normalised v, omega)")
    ax.set_yscale("log")
    ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--features", choices=list(FEATURE_SETS), default="base14")
    ap.add_argument("--hidden", default="32,32", help="hidden layer sizes, e.g. 32,32")
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--dagger", type=int, default=0, help="DAgger rounds after behaviour cloning")
    ap.add_argument("--trials", type=int, default=100, help="trials per DAgger round")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--out", default=str(MODEL_DIR / "mlp_policy.npz"))
    args = ap.parse_args()
    hidden = [int(h) for h in args.hidden.split(",")]
    tag = Path(args.out).stem
    paths = [DATA_DIR / "round0.npz"]
    if not paths[0].exists():
        raise SystemExit("ai/dataset/round0.npz not found: run  python make_dataset.py  first")
    t0 = time.time()
    print(f"== Behaviour cloning ({args.features}, hidden {hidden}) ==")
    fit_and_export(paths, args.features, hidden, args.out, args.epochs)
    for k in range(1, args.dagger + 1):
        beta = 0.5 ** k
        print(f"== DAgger round {k}: MLP drives, expert takes over with p = {beta:g} ==")
        X, Y, ok = collect(args.trials, seed=200 + k, model=args.out, beta=beta,
                           workers=args.workers)
        print(f"  robot success while collecting: {100 * ok:.1f} %   " + describe(X, Y))
        p = save_round(DATA_DIR / f"dagger_{tag}_{k}.npz", X, Y, round=k, beta=beta)
        paths.append(p)
        fit_and_export(paths, args.features, hidden, args.out, args.epochs)
    print(f"Done in {(time.time() - t0) / 60:.1f} min")
