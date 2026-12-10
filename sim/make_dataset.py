"""
M19: expert dataset for imitation learning.

Robots drive in random multi-robot arenas (same generator as M17: 3-5 boxes,
random starts/goals, 3 x 3 m). Every robot runs MLPPlanner in teacher mode:
each 0.1 s tick it computes its input features (planners/features.py, with ToF
noise and dropouts, message delay and loss exactly as in M17) and the command
the DWA+ORCA expert gives at that state. One (features, command) pair = one sample.

Round 0 (this script): the EXPERT drives (beta = 1) -> plain behaviour cloning data.
Later rounds (train_mlp.py --dagger K): the MLP drives and the expert only labels
(DAgger, Ross et al. 2011). That adds states the MLP itself gets into (e.g. a bit
off the path, closer to a box), where pure expert data has no examples.

Arenas use seeds 100+ so they never overlap the test arenas (seed 0) of
run_trials.py.

Run (from sim/):
    python make_dataset.py                       (200 trials, 5 and 10 robots, ~3 min on 4 cores)
    python make_dataset.py --trials 50 --workers 4
Output: ai/dataset/round0.npz  (X: N x 30 float32, Y: N x 2 float32)
"""
import argparse
import random
import time
from pathlib import Path

import numpy as np

from multi_trials import random_multi_arena, run_multi_trial
from planners.features import EXT30
from planners.mlp import REPO_ROOT, MLPPlanner

DATA_DIR = REPO_ROOT / "ai" / "dataset"


def _collect_one(job):
    trial, world, tasks, seed, model, beta = job
    agents = []
    kw = dict(teacher=True, beta=beta, seed=seed, model=model if model else False)
    rows = run_multi_trial(world, tasks, MLPPlanner, seed=seed, planner_kwargs=kw,
                           agents_out=agents)
    X = [x for a in agents for x in a.planner.samples_x]
    Y = [y for a in agents for y in a.planner.samples_y]
    ok = sum(r["success"] for r in rows)
    return (np.array(X, np.float32).reshape(-1, len(EXT30)),
            np.array(Y, np.float32).reshape(-1, 2), ok, len(rows))


def collect(n_trials=200, robots=(5, 10), seed=100, model=None, beta=1.0, workers=1, size=3.0):
    """Returns X, Y, robot success rate of the DRIVING policy in these runs."""
    rng = random.Random(seed)
    jobs = []
    for t in range(n_trials):
        n = robots[t % len(robots)]
        world, grid, tasks = random_multi_arena(rng, n, size)
        jobs.append((t, world, tasks, seed * 1000 + t, model, beta))
    if workers > 1:
        from multiprocessing import Pool
        with Pool(workers) as pool:
            parts = pool.map(_collect_one, jobs)
    else:
        parts = [_collect_one(j) for j in jobs]
    X = np.concatenate([p[0] for p in parts])
    Y = np.concatenate([p[1] for p in parts])
    ok = sum(p[2] for p in parts) / max(1, sum(p[3] for p in parts))
    return X, Y, ok


def save_round(path, X, Y, **info):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, X=X, Y=Y, features=np.array(EXT30), **{
        k: np.array(v) for k, v in info.items()})
    return path


def load_rounds(paths):
    Xs, Ys = [], []
    for p in paths:
        d = np.load(p)
        Xs.append(d["X"])
        Ys.append(d["Y"])
    return np.concatenate(Xs), np.concatenate(Ys)


def describe(X, Y):
    v, w = Y[:, 0] * 0.2, Y[:, 1] * 2.0
    nb = np.abs(X[:, 10:14]).sum(axis=1) > 0
    return (f"{len(X):,} samples   v: mean {v.mean():.3f} m/s (0 in {100 * np.mean(v < 0.01):.0f} %)"
            f"   |omega|: mean {np.abs(w).mean():.2f} rad/s   neighbour within 2 m: "
            f"{100 * nb.mean():.0f} %   front ToF < 0.5 m: {100 * np.mean(X[:, 0] * 1.2 < 0.5):.0f} %")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=200)
    ap.add_argument("--seed", type=int, default=100)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--out", default=str(DATA_DIR / "round0.npz"))
    args = ap.parse_args()
    t0 = time.time()
    X, Y, ok = collect(args.trials, seed=args.seed, workers=args.workers)
    out = save_round(args.out, X, Y, round=0, beta=1.0, seed=args.seed, trials=args.trials)
    print(f"Expert drove {args.trials} trials (5 and 10 robots): robot success {100 * ok:.1f} %")
    print(describe(X, Y))
    print(f"Saved {out}   ({time.time() - t0:.0f} s)")
