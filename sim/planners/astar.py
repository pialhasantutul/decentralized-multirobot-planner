"""
M11 step 1: A* global path planner on a 10 cm grid.

1. make_planning_grid(): turn the world into a GridWorld. A cell is blocked if
   a robot standing in the middle of that cell would be closer than
   `inflation` metres to a wall or box ("inflating" the obstacles by the robot
   size + a safety margin). Then A* can treat the robot as a single point.
2. astar(): find the cheapest chain of cells from start to goal.
   8 moves (straight cost 1, diagonal cost sqrt 2), no cutting corners.
3. plan_path(): metres in, metres out: a list of (x, y) waypoints, with the
   grid's zig-zag removed by "shortcutting" (straight lines where they are free).
"""
import heapq
import math

from grid_world import GridWorld

SQRT2 = math.sqrt(2)
MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
         (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)]


# ---------- metres <-> cells ----------
def world_to_cell(x, y, resolution=0.1):
    """Point in metres -> (row, col). Row comes from y, col from x."""
    return (int(math.floor(y / resolution)), int(math.floor(x / resolution)))


def cell_to_world(cell, resolution=0.1):
    """(row, col) -> centre of that cell in metres (x, y)."""
    r, c = cell
    return ((c + 0.5) * resolution, (r + 0.5) * resolution)


def make_planning_grid(world, resolution=0.1, inflation=0.15):
    """inflation = robot radius (0.10 m) + safety margin (0.05 m)."""
    rows = round(world.height / resolution)
    cols = round(world.width / resolution)
    grid = GridWorld(rows, cols)
    for r in range(rows):
        for c in range(cols):
            x, y = cell_to_world((r, c), resolution)
            if world.hits_static(x, y, inflation):
                grid.add_obstacle((r, c))
    return grid


# ---------- A* ----------
def octile(a, b):
    """Shortest possible cost from a to b with 8 moves (never too big)."""
    dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dr + dc) + (SQRT2 - 2) * min(dr, dc)


def neighbors8(grid, cell):
    r, c = cell
    for dr, dc, cost in MOVES:
        n = (r + dr, c + dc)
        if not grid.is_free(n):
            continue
        # diagonal move only if both side cells are free (no corner cutting)
        if dr and dc and not (grid.is_free((r + dr, c)) and grid.is_free((r, c + dc))):
            continue
        yield n, cost


def astar(grid, start, goal):
    """Returns a list of cells from start to goal, or None if impossible."""
    if not (grid.is_free(start) and grid.is_free(goal)):
        return None
    open_heap = [(octile(start, goal), 0.0, start)]   # (f = g + h, g, cell)
    came_from = {start: None}
    g_cost = {start: 0.0}
    while open_heap:
        _, g, cell = heapq.heappop(open_heap)
        if cell == goal:                               # rebuild the path backwards
            path = []
            while cell is not None:
                path.append(cell)
                cell = came_from[cell]
            return path[::-1]
        if g > g_cost[cell]:
            continue                                   # an old, worse entry
        for n, step in neighbors8(grid, cell):
            new_g = g + step
            if new_g < g_cost.get(n, math.inf):
                g_cost[n] = new_g
                came_from[n] = cell
                heapq.heappush(open_heap, (new_g + octile(n, goal), new_g, n))
    return None


def nearest_free(grid, cell, max_dist=5):
    """If the robot starts a little too close to a wall, use the nearest free cell."""
    if grid.is_free(cell):
        return cell
    best = None
    for dr in range(-max_dist, max_dist + 1):
        for dc in range(-max_dist, max_dist + 1):
            n = (cell[0] + dr, cell[1] + dc)
            if grid.is_free(n):
                d = math.hypot(dr, dc)
                if best is None or d < best[0]:
                    best = (d, n)
    return best[1] if best else None


def simplify(cells):
    """Keep only the cells where the direction changes (corners)."""
    if len(cells) <= 2:
        return list(cells)
    out = [cells[0]]
    for prev, cur, nxt in zip(cells, cells[1:], cells[2:]):
        if (cur[0] - prev[0], cur[1] - prev[1]) != (nxt[0] - cur[0], nxt[1] - cur[1]):
            out.append(cur)
    out.append(cells[-1])
    return out


def line_is_free(grid, a, b, resolution=0.1, step=0.02, world=None, clearance=0.13):
    """Walk from a to b in 2 cm steps. Every point must be in a free cell and,
    if the world is given, at least `clearance` metres from walls and boxes
    (robot radius 0.10 m + 3 cm). The exact check matters because a point near
    the edge of a free cell can be closer to a box than the cell's centre."""
    n = max(1, int(math.dist(a, b) / step))
    for i in range(n + 1):
        x = a[0] + (b[0] - a[0]) * i / n
        y = a[1] + (b[1] - a[1]) * i / n
        if not grid.is_free(world_to_cell(x, y, resolution)):
            return False
        if world is not None and world.hits_static(x, y, clearance):
            return False
    return True


def shortcut(grid, pts, resolution=0.1, world=None):
    """Skip waypoints when a straight line to a later one is free
    (removes the zig-zag 'staircase' that grid paths have)."""
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not line_is_free(grid, pts[i], pts[j], resolution, world=world):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def plan_path(grid, start_xy, goal_xy, resolution=0.1, world=None):
    """Metres in, metres out. Returns [(x, y), ...] from start to goal, or None.
    Give `world` so shortcuts are checked against the real walls and boxes."""
    start = nearest_free(grid, world_to_cell(*start_xy, resolution))
    goal = world_to_cell(*goal_xy, resolution)
    if start is None:
        return None
    cells = astar(grid, start, goal)
    if cells is None:
        return None
    if len(cells) == 1:               # start and goal in the same cell: go straight there
        return [tuple(start_xy), tuple(goal_xy)]
    pts = [cell_to_world(c, resolution) for c in simplify(cells)]
    pts[0] = tuple(start_xy)          # begin exactly at the robot
    pts[-1] = tuple(goal_xy)          # end exactly at the goal
    return shortcut(grid, pts, resolution, world)


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


if __name__ == "__main__":
    # run from the sim folder:  python -m planners.astar
    from world import default_arena

    world = default_arena()
    grid = make_planning_grid(world)
    start, goal = (0.3, 0.3), (2.7, 2.7)
    path = plan_path(grid, start, goal, world=world)
    cells = astar(grid, world_to_cell(*start), world_to_cell(*goal))
    rows = [list(line) for line in str(grid).splitlines()]
    for r, c in cells:
        rows[r][c] = "*"
    sr, sc = world_to_cell(*start)
    gr, gc = world_to_cell(*goal)
    rows[sr][sc], rows[gr][gc] = "S", "G"
    print("\n".join("".join(r) for r in reversed(rows)))   # y up, like the arena
    print(f"{len(cells)} cells -> {len(path)} waypoints, length {path_length(path):.2f} m "
          f"(straight line {math.dist(start, goal):.2f} m)")
    print("waypoints:", [(round(x, 2), round(y, 2)) for x, y in path])
