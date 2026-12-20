# M17b — 3D "real world" demo (visual only)

Date: 2026-12-10 · Files: `sim/demo3d.py`, `sim/test_demo3d.py`, `sim/requirements-3d.txt`

## What it is

A 3D view of the multi-robot runs, made to look like the real arena: a 3 × 3 m floor with
15 cm walls, 30 cm cardboard boxes, a goal ring + flag per robot, and small two-wheel robots
built like ours (two acrylic decks on brass standoffs, two yellow TT motors, 65 mm wheels,
rear caster, 3S 18650 pack, ESP32-S3 board, TB6612 driver, 3 VL53L0X ToF boards at
0° / +45° / −45°). ToF rays are drawn live: green = nothing within 1.2 m, red = something seen.
A crashed robot turns black. Each robot leaves a trail on the floor.

**The 3D demo does not have its own physics or planners.** `DemoRun` builds the run exactly
like `multi_trials.run_multi_trial` (same `Simulation`, `Agent`, safety layer, radio bus with
20 ms delay, same seeds), and only draws it. All experiment numbers stay in the 2D simulator.

## Why PyVista (and not PyBullet / Webots)

| Option | Python 3.15 on Windows | Decision |
|---|---|---|
| PyBullet | no cp315 wheel (`pip download … --python-version 3.15` → "No matching distribution") | ✗ |
| Panda3D / Ursina | no cp315 wheel | ✗ |
| Webots | separate 3 GB program, its own robot controllers; our planners would need porting | ✗ |
| **PyVista + VTK 9.7.2** | cp315 `win_amd64` wheels exist for vtk, pillow; pyvista, pooch, scooby, imageio, imageio-ffmpeg are pure Python / have Windows wheels | ✓ |

A physics engine is not needed: the robot motion, sensors and collisions already come from
the tested 2D model (the robots drive on a flat floor).

## Tests (`python -m unittest -v test_demo3d`)

| Test | What it checks | Result |
|---|---|---|
| `TestSamePlannersAs2D.test_dwa_multi` | 5 robots, arena seed 1: every robot's success, collision and final error in the 3D loop = `run_multi_trial` (2D experiments) | ✅ |
| `TestSamePlannersAs2D.test_mlp_int8_shield` | same for the int8 MLP + DWA-fallback shield (M20b) | ✅ |
| `test_robots_move_and_trails_grow` | 3 s of sim time after 150 steps, all robots moved, trail point every 0.1 s | ✅ |
| `test_rays` | 3 rays per robot, ray length = ToF reading, red/green flag correct | ✅ |
| `test_finishes_and_status` | run ends, 0 crashed, ≥ 4/5 reached; nothing moves after the end | ✅ |
| `test_pose_matrix` | a point 10 cm in front of a robot at 90° lands at +y | ✅ |
| `test_parser_defaults` | command-line defaults / options | ✅ |
| `test_robot_model_size` | model fits the 0.10 m body circle, wheels touch the floor, < 12 cm tall | ✅ |
| `test_scene_follows_the_simulation` | every 3D part sits at the simulated pose, rays match, all 3 cameras work, N (new arena) removes and rebuilds the scene | ✅ |

Whole suite: `python -m pytest -q` in `sim/` → **207 tests, all OK** (198 before + 9 new).
The two PyVista tests skip themselves if PyVista is not installed.

Also checked by hand (Linux, Python 3.13, PyVista 0.49.3, VTK 9.7.2; live window under a virtual
X screen): the window opens, robots drive in real time (the loop follows the wall clock, so a
slow PC shows fewer frames, not slower robots), Space pauses, C changes camera, +/− changes
speed, N loads the next arena, Q quits. Not yet run on the Windows PC with Python 3.15.

## Demo runs (recorded with `--record`)

| Run | Result | File |
|---|---|---|
| 5 robots, `dwa_multi`, seed 1 | 5/5 reached, 0 crashed, 16.5 s | `docs/media/M17b_3d_demo_5robots_dwa.mp4` |
| 5 robots, `mlp_int8_shield`, seed 1 | 5/5 reached, 0 crashed, 21.9 s | `docs/media/M17b_3d_demo_5robots_mlp_int8_shield.mp4` |
| 10 robots, `mlp_int8_shield`, seed 3, at t = 8 s | picture | `docs/media/M17b_10robots_mlp_int8_shield.png` |

## How to run (Windows PowerShell)

```powershell
cd "E:\SE-331 Project\decentralized-multirobot-planner\sim"
python -m pip install -r requirements-3d.txt
python demo3d.py --robots 5
python demo3d.py --robots 5 --planner mlp_int8_shield
python demo3d.py --robots 10 --seed 3
python demo3d.py --robots 5 --record demo_5robots.mp4
python -m unittest -v test_demo3d
```

Keys: Space pause · C camera (corner → top → follow robot 0) · N new arena · + / − speed · Q quit.
Mouse: left drag rotate, wheel zoom, Shift + drag move.

## Limits

- Visual only: same 2D model underneath (flat floor, no wheel slip, boxes are known on the map).
- Wheels do not spin in the picture; the robot body moves and turns.
- If the window is black or crashes on an old laptop GPU, run with `--record demo.mp4`
  (draws off-screen) and play the video.
