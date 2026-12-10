"""
M20: small MLP (multi-layer perceptron) that imitates the DWA+ORCA expert,
written in plain numpy (no TensorFlow / PyTorch needed).

Why numpy: the PC runs Python 3.15. TensorFlow and the TFLite converter
(ai-edge-litert) have no Python 3.15 wheels yet, so training in numpy keeps the
project on the existing requirements (numpy + matplotlib). The network is tiny
(14 -> 32 -> 32 -> 2, about 1,600 weights), so numpy trains it in a minute.
For the ESP32 we do the int8 quantization ourselves, with the same arithmetic
TFLite Micro uses for an int8 fully-connected layer, and export a C header
(ai/models/mlp_policy_int8.h). An optional .tflite export is in
ai/export_tflite.py (needs Python 3.12/3.13 + tensorflow, see the M19-M20 report).

Contents
  MLP          float network: forward, Adam training, save/load (.npz)
  Int8MLP      int8 version: quantize from a float MLP + calibration inputs,
               run with integer arithmetic (exactly what the C code does), C header
  MLPPlanner   the robot planner: M17 high-level logic + MLP local controller
               (teacher=True also runs the expert, for dataset / DAgger;
                shield=True checks the MLP's command with one arc; if it is not
                safe, DWA drives that tick - see _shield)
"""
import json
import math
import random
import time
from pathlib import Path

import numpy as np

from planners.features import decode_command, encode_command, make_features
from planners.policy_base import LocalSwap

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
DEFAULT_MODEL = REPO_ROOT / "ai" / "models" / "mlp_policy.npz"


# ======================= float MLP =======================
class MLP:
    """Fully connected: ReLU hidden layers, linear output."""

    def __init__(self, sizes, seed=0, feature_set="base14"):
        rng = np.random.default_rng(seed)
        self.sizes = list(sizes)
        self.feature_set = feature_set
        self.W = [rng.normal(0, math.sqrt(2.0 / a), (a, b)).astype(np.float32)
                  for a, b in zip(sizes, sizes[1:])]
        self.b = [np.zeros(b, np.float32) for b in sizes[1:]]
        self.meta = {}

    @property
    def n_params(self):
        return sum(w.size + b.size for w, b in zip(self.W, self.b))

    def forward(self, X, keep=False):
        h = np.asarray(X, np.float32)
        acts = [h]
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            h = h @ W + b
            if i < len(self.W) - 1:
                h = np.maximum(h, 0.0)
            acts.append(h)
        return (h, acts) if keep else h

    __call__ = forward

    def loss_and_grads(self, X, Y, out_w=None):
        """Mean squared error (each output weighted by out_w) and its gradients."""
        out, acts = self.forward(X, keep=True)
        out_w = np.ones(Y.shape[1], np.float32) if out_w is None else np.asarray(out_w, np.float32)
        err = out - Y
        loss = float(np.mean(np.sum(out_w * err ** 2, axis=1)))
        g = 2.0 * out_w * err / len(X)
        gW, gb = [None] * len(self.W), [None] * len(self.W)
        for i in reversed(range(len(self.W))):
            gW[i] = acts[i].T @ g
            gb[i] = g.sum(axis=0)
            if i > 0:
                g = (g @ self.W[i].T) * (acts[i] > 0)
        return loss, gW, gb

    def save(self, path, **meta):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        self.meta.update(meta)
        arrays = {f"W{i}": w for i, w in enumerate(self.W)}
        arrays.update({f"b{i}": b for i, b in enumerate(self.b)})
        np.savez(path, sizes=np.array(self.sizes), feature_set=self.feature_set,
                 meta=json.dumps(self.meta), **arrays)
        return path

    @classmethod
    def load(cls, path):
        d = np.load(path, allow_pickle=False)
        net = cls([int(s) for s in d["sizes"]], feature_set=str(d["feature_set"]))
        net.W = [d[f"W{i}"].astype(np.float32) for i in range(len(net.W))]
        net.b = [d[f"b{i}"].astype(np.float32) for i in range(len(net.b))]
        net.meta = json.loads(str(d["meta"]))
        return net


def train(net, X, Y, Xval=None, Yval=None, epochs=60, batch=256, lr=2e-3, weight_decay=1e-5,
          out_w=None, seed=0, log=print, lr_drop_every=20):
    """Adam. Returns history [(epoch, train_loss, val_loss)]."""
    rng = np.random.default_rng(seed)
    params = net.W + net.b
    m = [np.zeros_like(p) for p in params]
    v = [np.zeros_like(p) for p in params]
    b1, b2, eps, step = 0.9, 0.999, 1e-8, 0
    hist = []
    for ep in range(1, epochs + 1):
        rate = lr * (0.5 ** ((ep - 1) // lr_drop_every))
        order = rng.permutation(len(X))
        tot = 0.0
        for s in range(0, len(X), batch):
            idx = order[s:s + batch]
            loss, gW, gb = net.loss_and_grads(X[idx], Y[idx], out_w)
            tot += loss * len(idx)
            grads = gW + gb
            step += 1
            for i, (p, g) in enumerate(zip(params, grads)):
                if i < len(net.W):
                    g = g + weight_decay * p
                m[i] = b1 * m[i] + (1 - b1) * g
                v[i] = b2 * v[i] + (1 - b2) * g * g
                mh = m[i] / (1 - b1 ** step)
                vh = v[i] / (1 - b2 ** step)
                p -= (rate * mh / (np.sqrt(vh) + eps)).astype(np.float32)
        tr = tot / len(X)
        va = evaluate(net, Xval, Yval, out_w) if Xval is not None else float("nan")
        hist.append((ep, tr, va))
        if log and (ep == 1 or ep % 10 == 0 or ep == epochs):
            log(f"  epoch {ep:3d}  train MSE {tr:.4f}  val MSE {va:.4f}")
    return hist


def evaluate(net, X, Y, out_w=None):
    out = net(X)
    out_w = np.ones(Y.shape[1]) if out_w is None else np.asarray(out_w)
    return float(np.mean(np.sum(out_w * (out - Y) ** 2, axis=1)))


# ======================= int8 MLP =======================
def _qparams(lo, hi):
    """Asymmetric int8 (scale, zero_point) for a float range [lo, hi] that contains 0."""
    lo, hi = min(float(lo), 0.0), max(float(hi), 0.0)
    scale = max(hi - lo, 1e-8) / 255.0
    zp = int(round(-128 - lo / scale))
    return scale, max(-128, min(127, zp))


class Int8MLP:
    """Post-training int8 quantization, TFLite-Micro style:
       weights: int8, symmetric, one scale per layer
       biases:  int32, scale = input_scale * weight_scale
       activations: int8 with scale + zero point, from calibration data (min/max)
       layer:   acc = sum((x_q - zp_in) * w_q) + b_q            (int32)
                y_q = clamp(round(acc * M) + zp_out, -128, 127), M = s_in * s_w / s_out
                (ReLU = clamp at zp_out from below)"""

    def __init__(self, net, X_calib):
        self.feature_set = net.feature_set
        self.sizes = net.sizes
        _, acts = net.forward(X_calib, keep=True)
        self.in_scale, self.in_zp = _qparams(acts[0].min(), acts[0].max())
        self.layers = []
        s_in, zp_in = self.in_scale, self.in_zp
        for i, (W, b) in enumerate(zip(net.W, net.b)):
            relu = i < len(net.W) - 1
            s_w = max(float(np.abs(W).max()), 1e-8) / 127.0
            Wq = np.clip(np.round(W / s_w), -127, 127).astype(np.int8)
            bq = np.round(b / (s_in * s_w)).astype(np.int32)
            a = acts[i + 1]
            s_out, zp_out = _qparams(a.min(), a.max())
            self.layers.append(dict(Wq=Wq, bq=bq, s_w=s_w, s_in=s_in, zp_in=zp_in,
                                    s_out=s_out, zp_out=zp_out, M=s_in * s_w / s_out, relu=relu))
            s_in, zp_in = s_out, zp_out
        self.out_scale, self.out_zp = s_in, zp_in

    @property
    def size_bytes(self):
        """Weights (1 byte) + biases (4 bytes) + a few scales."""
        return sum(L["Wq"].size + 4 * L["bq"].size + 16 for L in self.layers) + 8

    def quantize_input(self, X):
        q = np.round(np.asarray(X, np.float64) / self.in_scale) + self.in_zp
        return np.clip(q, -128, 127).astype(np.int32)

    def forward(self, X):
        q = self.quantize_input(np.atleast_2d(X))
        for L in self.layers:
            acc = (q - L["zp_in"]) @ L["Wq"].astype(np.int32) + L["bq"]
            y = np.round(acc * L["M"]).astype(np.int64) + L["zp_out"]
            lo = L["zp_out"] if L["relu"] else -128
            q = np.clip(y, lo, 127).astype(np.int32)
        out = (q - self.out_zp) * self.out_scale
        return out.astype(np.float32) if np.ndim(X) == 2 else out[0].astype(np.float32)

    __call__ = forward

    def to_c_header(self, path, feature_names):
        """C header for the firmware (M21). Weights stored [out][in] (row = one neuron)."""
        lines = ["// Auto-generated by sim/train_mlp.py - int8 MLP policy (M20)",
                 "// Do not edit by hand. Inference: see the comments in planners/mlp.py (Int8MLP).",
                 "#pragma once", "#include <stdint.h>", "",
                 f"#define MLP_N_IN {self.sizes[0]}", f"#define MLP_N_OUT {self.sizes[-1]}",
                 f"#define MLP_N_LAYERS {len(self.layers)}",
                 f"static const float MLP_IN_SCALE = {self.in_scale:.9g}f;",
                 f"static const int32_t MLP_IN_ZP = {self.in_zp};",
                 f"static const float MLP_OUT_SCALE = {self.out_scale:.9g}f;",
                 f"static const int32_t MLP_OUT_ZP = {self.out_zp};",
                 "// outputs: [0] = v / 0.2 m/s, [1] = omega / 2.0 rad/s",
                 "// inputs (same order and scaling as sim/planners/features.py):"]
        lines += [f"//   {i:2d} {n}" for i, n in enumerate(feature_names)]
        for k, L in enumerate(self.layers):
            n_in, n_out = L["Wq"].shape
            lines += ["", f"// layer {k}: {n_in} -> {n_out}{' + ReLU' if L['relu'] else ''}",
                      f"static const int32_t L{k}_IN_ZP = {L['zp_in']};",
                      f"static const int32_t L{k}_OUT_ZP = {L['zp_out']};",
                      f"static const float L{k}_M = {L['M']:.9g}f;  // s_in*s_w/s_out",
                      f"static const int8_t L{k}_W[{n_out}][{n_in}] = {{"]
            for row in L["Wq"].T:
                lines.append("  {" + ", ".join(str(int(x)) for x in row) + "},")
            lines.append("};")
            lines.append(f"static const int32_t L{k}_B[{n_out}] = {{"
                         + ", ".join(str(int(x)) for x in L["bq"]) + "};")
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text("\n".join(lines) + "\n")
        return path


# ======================= planner =======================
_CACHE = {}


def load_policy(model=None, int8=False):
    """Load (and cache) a trained model. int8=True uses the quantized network,
    calibrated with the inputs saved next to the model (…_calib.npy)."""
    model = Path(model or DEFAULT_MODEL)
    key = (str(model), int8)
    if key not in _CACHE:
        net = MLP.load(model)
        if int8:
            calib = np.load(model.with_name(model.stem + "_calib.npy"))
            _CACHE[key] = Int8MLP(net, calib)
        else:
            _CACHE[key] = net
    return _CACHE[key]


class MLPPlanner(LocalSwap):
    """M17 high-level logic + MLP local controller.

    teacher=True: every tick also runs the DWA+ORCA expert on the same state and
    records (features, expert command) -> dataset. The robot then DRIVES the
    expert's command with probability beta, otherwise the MLP's (DAgger).
    With no network (policy=None and model=False) the expert always drives."""

    def __init__(self, path, model=None, int8=False, policy=None, teacher=False, beta=0.0,
                 seed=0, feature_set=None, shield=False, shield_mode="dwa", **kwargs):
        super().__init__(path, **kwargs)
        if policy is None and model is not False:
            policy = load_policy(model, int8)
        self.policy = policy
        self.feature_set = feature_set or getattr(policy, "feature_set", "base14")
        self.teacher, self.beta = teacher, beta
        self.rng = random.Random(seed)
        self.samples_x, self.samples_y = [], []
        self._prev_d = None
        self.infer_s, self.infer_n = 0.0, 0
        self.shield = shield
        self.shield_mode = shield_mode      # "dwa" (M20b) or "arcs" (first M20 version)
        self.shield_fixes = 0

    def _local(self, obs, carrot, expert):
        # when recording, always store the bigger "ext30" set: its first 14 columns
        # ARE base14, so one dataset serves both feature sets
        fs = "ext30" if self.teacher else self.feature_set
        x = make_features(obs, self._prev_d, carrot, self.goal, self.neighbours,
                          fs, self.world_map, self._parked)
        self._prev_d = list(obs.distances)
        if self.teacher:
            self.samples_x.append(x)
            self.samples_y.append(encode_command(*expert))
            if self.policy is None or self.rng.random() < self.beta:
                return expert
            x = x[:self.policy.sizes[0]]
        t0 = time.perf_counter()
        y = self.policy(x[None, :])[0]
        self.infer_s += time.perf_counter() - t0
        self.infer_n += 1
        v, w = decode_command(y)
        return self._shield(obs, v, w) if self.shield else (v, w)

    # ---------- optional safety shield ----------
    def _shield(self, obs, v, w):
        """Check the MLP's command with ONE imagined 2 s arc (DWA's test: no contact with
        the known map or a neighbour's predicted path, and able to stop in time).
        shield_mode="dwa" (M20b, default): if it fails, the full DWA+ORCA expert picks
        the command for this one tick (147 arcs, scored). The MLP still drives about
        95 % of the ticks (5 robots) / 93 % (10 robots), so most ticks cost only 1 arc.
        Before, a failed check usually ended in "stop and turn"; robots then waited
        for each other -> timeouts. With DWA as the fallback they keep moving safely:
        5 robots 96.2 % -> 99.6 %, 10 robots 86.9 % -> 94.7 %, still 0 collisions.
        shield_mode="arcs" (first M20 version): try 8 nearby commands (slower / turning
        more) and take the first safe one; if none is safe, the one that stays
        furthest away. 9 arcs, no scoring."""
        v = min(max(v, 0.0), self.v_max)
        cands = [(v, w), (0.5 * v, w), (0.5 * v, w + 0.8), (0.5 * v, w - 0.8),
                 (0.0, w), (0.0, w + 1.0), (0.0, w - 1.0), (0.0, 1.0), (0.0, -1.0)]
        V = np.array([c[0] for c in cands])
        W = np.clip(np.array([c[1] for c in cands]), -self.omega_max, self.omega_max)
        xs, ys, _ = self.rollout(obs.x, obs.y, obs.theta, V, W)
        clear = self._map_clearance(xs, ys)
        dyn = self._dynamic_clearance(obs, xs, ys)
        stop = V ** 2 / (2 * self.accel)
        ok = (clear > self.safe_dist) & (stop < clear - self.safe_dist + 1e-9) & (dyn > self.safe_dist)
        if ok[0]:
            return v, w
        self.shield_fixes += 1
        if self.shield_mode == "dwa":
            return self._choose(obs)
        k = int(np.argmax(ok)) if ok.any() else int(np.argmax(np.minimum(clear, dyn)))
        return float(V[k]), float(W[k])
