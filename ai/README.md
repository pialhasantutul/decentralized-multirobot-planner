# ai/ — imitation-learning MLP (M19–M20)

| Path | What |
|---|---|
| `dataset/round0.npz` | M19 expert dataset: 319,361 samples from 200 multi-robot trials (5 and 10 robots), DWA+ORCA expert driving. `X` = 30 features (`ext30`; the first 14 are `base14`), `Y` = (v / 0.2, ω / 2.0). |
| `dataset/dagger_mlp_policy_{1..4}.npz` | DAgger rounds: the MLP drove, the expert labelled every state (about 160,000 samples each). |
| `models/mlp_policy.npz` | **The model**: 14 → 32 → 32 → 2, float weights (numpy). `--planner mlp` |
| `models/mlp_policy_calib.npy` | 2,000 inputs used to pick the int8 scales. |
| `models/mlp_policy_int8.h` | int8 weights + scales as a C header (our own int8 kernels, same arithmetic as `Int8MLP` in `sim/planners/mlp.py`). |
| `models/mlp_policy_int8.tflite` | The same network as a full-int8 TFLite model (5,488 bytes) for TFLite Micro + ESP-NN (M21). |
| `models/mlp_policy_tflite.h` | That `.tflite` file as a C array `g_mlp_model[]`. |
| `models/*_training_curve.png` | Train / validation loss per epoch. |
| `models/mlp_bc.npz` | Behaviour-cloning-only model (round 0 data only), kept for the comparison in the report. |
| `export_tflite.py` | Rebuilds the `.tflite` (needs Python 3.12/3.13 + TensorFlow, see the script). |

The datasets (~73 MB) are in `.gitignore`. They are rebuilt exactly (same seeds) by
`python make_dataset.py` and `python train_mlp.py --dagger 4` in `sim/`.

Report: `docs/test-reports/M19_M20_mlp_test.md`.
