"""Warehouse (godown) scenario for the presentation: the same robots, radio and
int8 MLP + shield planner as multi_trials / demo3d, in a warehouse layout with
storage racks, aisles, a charging/start zone and a packing station.
Renders a video and stills off-screen with PyVista."""
import math
import sys

import numpy as np
import pyvista as pv

import demo3d
from demo3d import DemoRun, Scene3D, COLORS
from planners.astar import make_planning_grid, plan_path
from world import Box, World

W, H = 5.0, 4.0
RACK_H = 0.55


def build_world():
    w = World(W, H)
    racks = []
    # 3 rows of racks, 2 racks per row, aisles 0.8 m wide
    for row_y in (1.0, 2.0, 3.0):
        for x0 in (1.4, 3.1):
            b = Box.from_center(x0 + 0.65, row_y, 1.3, 0.28)
            w.add_box(b)
            racks.append(b)
    return w, racks


def tasks_for(w):
    grid = make_planning_grid(w)
    # starts: charging docks on the left wall; goals: pick faces along the racks / packing zone
    starts = [(0.35, 0.45), (0.35, 1.25), (0.35, 2.05), (0.35, 2.85), (0.35, 3.6),
              (4.65, 0.45), (4.65, 3.6), (2.5, 0.35)]
    goals = [(3.75, 2.5), (2.05, 3.5), (3.75, 0.5), (2.05, 1.5), (3.75, 1.5),
             (0.9, 3.0), (1.0, 1.5), (2.4, 3.65)]
    tasks = []
    for s, g in zip(starts, goals):
        path = plan_path(grid, s, g, world=w)
        if path is None:
            raise SystemExit(f"no path {s} -> {g}")
        h = math.atan2(path[1][1] - s[1], path[1][0] - s[0])
        tasks.append((s, h, g, path))
    return tasks


class Quiet:
    def set_text(self, *a, **k):
        pass


def decorate(pl, racks):
    # floor lane markings (yellow) along the aisles, and zones
    lines = []
    for y in (0.5, 1.5, 2.5, 3.5):
        lines.append(pv.Box((1.2, 4.6, y - 0.012, y + 0.012, 0.0015, 0.003)))
    pl.add_mesh(pv.merge(lines), color="#f2b705")
    pl.add_mesh(pv.Box((0.0, 0.7, 0.05, H - 0.05, 0.001, 0.0025)), color="#3d8bfd", opacity=0.35)   # charging zone
    pl.add_mesh(pv.Box((4.3, 5.0, 1.2, 2.8, 0.001, 0.0025)), color="#2ca02c", opacity=0.35)          # packing zone
    for b in racks:
        posts = []
        for x in np.linspace(b.xmin + 0.02, b.xmax - 0.02, 4):
            for y in (b.ymin + 0.02, b.ymax - 0.02):
                posts.append(pv.Box((x - 0.018, x + 0.018, y - 0.018, y + 0.018, 0, RACK_H)))
        pl.add_mesh(pv.merge(posts), color="#2f5fb3", specular=0.3)
        for z in (0.30, RACK_H):
            pl.add_mesh(pv.Box((b.xmin, b.xmax, b.ymin, b.ymax, z - 0.02, z)), color="#f28c28", specular=0.2)
        # cartons on the top shelf
        rng = np.random.default_rng(int(b.xmin * 100 + b.ymin * 10))
        x = b.xmin + 0.05
        while x < b.xmax - 0.2:
            wbox = rng.uniform(0.14, 0.22)
            hbox = rng.uniform(0.10, 0.18)
            pl.add_mesh(pv.Box((x, x + wbox, b.ymin + 0.03, b.ymax - 0.03, RACK_H, RACK_H + hbox)),
                        color=("#b98a55" if rng.random() < 0.7 else "#d9c29b"))
            x += wbox + 0.04
    # packing table
    pass


def main(out_video, out_still, out_top):
    demo3d.BOX_HEIGHT = 0.30
    w, racks = build_world()
    tasks = tasks_for(w)
    run = DemoRun(len(tasks), "mlp_int8_shield", seed=7, world=w, tasks=tasks, time_limit=90.0)
    pl = pv.Plotter(off_screen=True, window_size=(1280, 720))
    pl.enable_anti_aliasing("fxaa")
    pl.add_text = lambda *a, **k: Quiet()
    scene = Scene3D(run, pl, show_trails=True)
    decorate(pl, racks)
    pl.set_background("#e9eef4", top="#b8c7d8")
    cam = pl.camera
    def corner():
        cam.position = (-0.6, -2.4, 3.6)
        cam.focal_point = (2.6, 2.0, 0)
        cam.up = (0, 0, 1)
        cam.view_angle = 42
    corner()
    fps, speed = 30, 2.0
    pl.open_movie(out_video, framerate=fps, quality=7)
    acc, shot = 0.0, False
    while not run.finished:
        acc += speed * (1.0 / fps) / run.sim.dt
        run.step(int(acc)); acc -= int(acc)
        scene.update()
        pl.write_frame()
        if not shot and run.status()["t"] >= 14:
            pl.screenshot(out_still)
            cam.position = (W / 2, H / 2, 7.5); cam.focal_point = (W / 2, H / 2, 0); cam.up = (0, 1, 0); cam.view_angle = 40
            pl.render(); pl.screenshot(out_top)
            corner(); shot = True
    for _ in range(fps):
        pl.write_frame()
    pl.close()
    print("done", run.status())


if __name__ == "__main__":
    main(*sys.argv[1:4])
