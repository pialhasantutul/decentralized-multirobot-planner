"""
M10 step 3: the world (arena) the robots live in.

- Arena: width x height metres, with walls on all four sides.
  Corner (0, 0) is bottom-left; x grows to the right, y grows upward.
- Boxes: static, axis-aligned rectangles (cardboard boxes).
- Moving obstacles: circles that move in a straight line and bounce off
  walls and boxes, speed <= 0.2 m/s.
- Collision = a circle (robot body) overlaps a wall, box, moving obstacle
  or another robot.
"""
import math
from dataclasses import dataclass

from grid_world import GridWorld

MAX_OBSTACLE_SPEED = 0.2  # m/s, from the project brief
EPS = 1e-9


@dataclass
class Box:
    xmin: float
    ymin: float
    xmax: float
    ymax: float

    @classmethod
    def from_center(cls, cx, cy, w, h):
        return cls(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)

    def distance_to(self, x, y):
        """Distance from point (x, y) to the box (0 if the point is inside)."""
        dx = max(self.xmin - x, 0.0, x - self.xmax)
        dy = max(self.ymin - y, 0.0, y - self.ymax)
        return math.hypot(dx, dy)

    def overlaps_circle(self, x, y, r):
        return self.distance_to(x, y) < r


class MovingObstacle:
    def __init__(self, x, y, vx, vy, radius=0.1):
        speed = math.hypot(vx, vy)
        if speed > MAX_OBSTACLE_SPEED + 1e-9:
            raise ValueError(f"speed {speed:.2f} m/s is above {MAX_OBSTACLE_SPEED} m/s")
        self.x, self.y = x, y
        self.vx, self.vy = vx, vy
        self.radius = radius

    def overlaps_circle(self, x, y, r):
        return math.hypot(self.x - x, self.y - y) < self.radius + r


class World:
    def __init__(self, width=3.0, height=3.0):
        self.width = width
        self.height = height
        self.boxes = []
        self.moving = []
        self.time = 0.0

    def add_box(self, box):
        self.boxes.append(box)
        return box

    def add_moving(self, obstacle):
        self.moving.append(obstacle)
        return obstacle

    # ---------- collision checks ----------
    def hits_wall(self, x, y, r):
        return x - r < 0 or y - r < 0 or x + r > self.width or y + r > self.height

    def hits_static(self, x, y, r):
        """Wall or box (things that never move)."""
        return self.hits_wall(x, y, r) or any(b.overlaps_circle(x, y, r) for b in self.boxes)

    def collides(self, x, y, r, robots=(), ignore=None):
        """True if a circle at (x, y) with radius r touches anything.
        robots: other robots to check; ignore: the robot itself (skipped)."""
        if self.hits_static(x, y, r):
            return True
        if any(m.overlaps_circle(x, y, r) for m in self.moving):
            return True
        for other in robots:
            if other is ignore:
                continue
            if math.hypot(other.x - x, other.y - y) < other.cfg.radius + r:
                return True
        return False

    def robot_collides(self, robot, robots=()):
        return self.collides(robot.x, robot.y, robot.cfg.radius, robots, ignore=robot)

    # ---------- time ----------
    def step(self, dt):
        """Move the moving obstacles by dt seconds. They bounce off walls and boxes."""
        for m in self.moving:
            new_x = m.x + m.vx * dt
            if self.hits_static(new_x, m.y, m.radius):
                m.vx = -m.vx          # bounce left/right
            else:
                m.x = new_x
            new_y = m.y + m.vy * dt
            if self.hits_static(m.x, new_y, m.radius):
                m.vy = -m.vy          # bounce up/down
            else:
                m.y = new_y
        self.time += dt

    # ---------- map for A* (M11) ----------
    def to_grid(self, resolution=0.1):
        """Make a GridWorld (10 cm cells by default). A cell is blocked if a box
        covers any part of it. Row 0 is the bottom strip (y from 0 to resolution)."""
        rows = round(self.height / resolution)
        cols = round(self.width / resolution)
        grid = GridWorld(rows, cols)
        for r in range(rows):
            for c in range(cols):
                cell = Box(c * resolution, r * resolution,
                           (c + 1) * resolution, (r + 1) * resolution)
                for b in self.boxes:
                    # EPS ignores tiny floating-point overlaps (e.g. 1.0999999 vs 1.1)
                    if (cell.xmin < b.xmax - EPS and cell.xmax > b.xmin + EPS and
                            cell.ymin < b.ymax - EPS and cell.ymax > b.ymin + EPS):
                        grid.add_obstacle((r, c))
                        break
        return grid


def default_arena():
    """The 3 m x 3 m test arena: 3 cardboard boxes + 1 moving obstacle."""
    w = World(3.0, 3.0)
    w.add_box(Box.from_center(1.0, 1.0, 0.3, 0.3))
    w.add_box(Box.from_center(2.0, 1.8, 0.4, 0.2))
    w.add_box(Box.from_center(1.2, 2.3, 0.2, 0.4))
    w.add_moving(MovingObstacle(1.5, 0.5, 0.15, 0.0, radius=0.1))
    return w


if __name__ == "__main__":
    world = default_arena()
    print(f"Arena {world.width} x {world.height} m, {len(world.boxes)} boxes, "
          f"{len(world.moving)} moving obstacle")
    grid = world.to_grid(0.1)
    # print with row 0 at the bottom, like the real arena seen from above
    print("\n".join(reversed(str(grid).splitlines())))
    m = world.moving[0]
    for i in range(5):
        print(f"t={world.time:4.1f}s  moving obstacle at ({m.x:.2f}, {m.y:.2f})")
        for _ in range(50):  # 1 second at 50 Hz
            world.step(0.02)
    print("Robot at (1.0, 0.8) r=0.1 collides?", world.collides(1.0, 0.8, 0.1))
    print("Robot at (0.5, 2.0) r=0.1 collides?", world.collides(0.5, 2.0, 0.1))
