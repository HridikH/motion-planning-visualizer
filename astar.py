"""A* grid search.

The continuous workspace is discretized to a unit grid (100 x 100 cells,
8-connected). A* is complete and optimal on this grid: it always finds the
shortest grid path if one exists. The price is the discretization itself
and the memory to store the open/closed sets.

Heuristic: octile distance, the exact cost of the best obstacle-free path
on an 8-connected grid. It is admissible and consistent, so the first time
a node is expanded its cost is final.
"""

import heapq
import math
import time

from maps import in_collision

SQRT2 = math.sqrt(2.0)
# 8-connected neighborhood: (dx, dy, step cost)
NEIGHBORS = [
    (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
    (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2),
]


def octile(a, b):
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dx + dy) + (SQRT2 - 2.0) * min(dx, dy)


def plan(start, goal, rects, size=100):
    """Run A* from start to goal (continuous coords, snapped to cells).

    Returns a dict with:
        path      : list of (x, y) waypoints (cell centers), [] if no path
        length    : path length
        expanded  : number of nodes expanded (closed set size)
        time      : planning time in seconds
        history   : expansion order, list of cells, for the animation
    """
    t0 = time.perf_counter()
    start_c = (int(round(start[0])), int(round(start[1])))
    goal_c = (int(round(goal[0])), int(round(goal[1])))

    g = {start_c: 0.0}
    parent = {start_c: None}
    closed = set()
    history = []  # cells in the order they were expanded
    # Heap entries: (f, g, cell). Ties broken on g to prefer deeper nodes.
    open_heap = [(octile(start_c, goal_c), 0.0, start_c)]

    while open_heap:
        f, g_cur, cell = heapq.heappop(open_heap)
        if cell in closed:
            continue  # stale heap entry, a better one was processed already
        closed.add(cell)
        history.append(cell)

        if cell == goal_c:
            # Reconstruct by walking parents back to the start.
            path = []
            while cell is not None:
                path.append((float(cell[0]), float(cell[1])))
                cell = parent[cell]
            path.reverse()
            return {
                "path": path,
                "length": g_cur,
                "expanded": len(closed),
                "time": time.perf_counter() - t0,
                "history": history,
            }

        for dx, dy, cost in NEIGHBORS:
            nxt = (cell[0] + dx, cell[1] + dy)
            if not (0 <= nxt[0] <= size and 0 <= nxt[1] <= size):
                continue
            if nxt in closed or in_collision(nxt[0], nxt[1], rects):
                continue
            # Forbid cutting a corner diagonally between two blocked cells.
            if dx != 0 and dy != 0:
                if in_collision(cell[0] + dx, cell[1], rects) and \
                   in_collision(cell[0], cell[1] + dy, rects):
                    continue
            ng = g_cur + cost
            if ng < g.get(nxt, float("inf")):
                g[nxt] = ng
                parent[nxt] = cell
                heapq.heappush(open_heap, (ng + octile(nxt, goal_c), ng, nxt))

    return {"path": [], "length": float("inf"), "expanded": len(closed),
            "time": time.perf_counter() - t0, "history": history}
