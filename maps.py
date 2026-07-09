"""Obstacle map presets for the planner comparison.

A map is a dict with:
    start, goal : (x, y) tuples in a 100 x 100 workspace
    rects       : list of axis-aligned rectangles (xmin, ymin, xmax, ymax)

Add a new layout by adding an entry to MAPS. Both planners read the same
map, so the comparison stays apples to apples.
"""

MAPS = {
    # Two staggered walls with gaps. Forces both planners to weave.
    "corridors": {
        "start": (5.0, 5.0),
        "goal": (95.0, 95.0),
        "rects": [
            (30.0, 0.0, 36.0, 70.0),   # lower wall, gap at the top
            (62.0, 30.0, 68.0, 100.0), # upper wall, gap at the bottom
        ],
    },
    # Scattered boxes. Lots of homotopy classes, good for RRT*.
    "cluttered": {
        "start": (5.0, 50.0),
        "goal": (95.0, 50.0),
        "rects": [
            (15.0, 10.0, 25.0, 40.0),
            (15.0, 60.0, 25.0, 90.0),
            (40.0, 30.0, 50.0, 75.0),
            (60.0, 0.0, 70.0, 35.0),
            (60.0, 55.0, 70.0, 100.0),
            (80.0, 25.0, 88.0, 70.0),
        ],
    },
    # Classic bug trap: the goal sits behind a U that opens away from
    # the start. Hard for greedy search, hard for naive sampling.
    "bugtrap": {
        "start": (20.0, 50.0),
        "goal": (60.0, 50.0),
        "rects": [
            (45.0, 25.0, 80.0, 32.0),  # bottom arm of the U
            (45.0, 68.0, 80.0, 75.0),  # top arm
            (45.0, 25.0, 52.0, 75.0),  # closed left side (faces the start)
        ],
    },
}


def in_collision(x, y, rects, margin=0.0):
    """True if point (x, y) is inside any obstacle (plus optional margin)."""
    for (x0, y0, x1, y1) in rects:
        if x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin:
            return True
    return False


def segment_in_collision(p, q, rects, step=0.5):
    """Check a straight segment by sampling points along it.

    Simple and robust. step=0.5 is small relative to the thinnest
    obstacle (6 units), so a segment cannot tunnel through.
    """
    import math

    dist = math.hypot(q[0] - p[0], q[1] - p[1])
    n = max(2, int(dist / step) + 1)
    for i in range(n + 1):
        t = i / n
        x = p[0] + t * (q[0] - p[0])
        y = p[1] + t * (q[1] - p[1])
        if in_collision(x, y, rects):
            return True
    return False
