"""RRT* in the continuous workspace.

RRT* grows a tree by random sampling, like plain RRT, but adds two steps
that make it asymptotically optimal (Karaman and Frazzoli, 2011):

  1. Choose parent: a new node connects to the neighbor that gives the
     lowest cost from the start, not just the nearest one.
  2. Rewire: existing neighbors switch their parent to the new node if
     that shortens their own path.

As samples go to infinity the tree cost converges to the optimum. On a
finite budget you get a good, not perfect, path whose quality keeps
improving the longer you run.
"""

import math
import random
import time

import numpy as np

from maps import in_collision, segment_in_collision

STEP = 3.0        # max edge length when extending toward a sample
GOAL_RATE = 0.05  # fraction of samples drawn at the goal (goal bias)
GOAL_TOL = 3.0    # a node this close to the goal counts as reaching it


def plan(start, goal, rects, iters=2500, seed=0, size=100.0):
    """Run RRT* for a fixed sample budget.

    Returns a dict with:
        path      : list of (x, y) waypoints, [] if the goal was never reached
        length    : path length
        expanded  : number of tree nodes
        time      : planning time in seconds
        history   : list of (node_count, parents_snapshot) for the animation
        nodes     : final node array
        parents   : final parent index list
    """
    t0 = time.perf_counter()
    rng = random.Random(seed)

    nodes = np.zeros((iters + 1, 2))
    nodes[0] = start
    parents = [-1]          # parent index per node, -1 for the root
    costs = [0.0]           # cost from start per node
    n = 1
    history = []

    for it in range(iters):
        # Sample: mostly uniform, sometimes the goal to pull growth there.
        if rng.random() < GOAL_RATE:
            sample = goal
        else:
            sample = (rng.uniform(0, size), rng.uniform(0, size))

        # Nearest node in the tree (vectorized L2 over all current nodes).
        d2 = np.sum((nodes[:n] - sample) ** 2, axis=1)
        near_i = int(np.argmin(d2))
        near = nodes[near_i]

        # Steer: move at most STEP from the nearest node toward the sample.
        dist = math.hypot(sample[0] - near[0], sample[1] - near[1])
        if dist < 1e-9:
            continue
        t = min(1.0, STEP / dist)
        new = (near[0] + t * (sample[0] - near[0]),
               near[1] + t * (sample[1] - near[1]))
        if in_collision(new[0], new[1], rects):
            continue

        # Neighbor radius shrinks as the tree grows (standard RRT* schedule).
        radius = min(50.0 * math.sqrt(math.log(n + 1) / (n + 1)), 4.0 * STEP)
        d2 = np.sum((nodes[:n] - new) ** 2, axis=1)
        neighbor_idx = np.where(d2 <= radius * radius)[0]

        # Choose parent: lowest cost-from-start among collision-free links.
        best_i, best_cost = -1, float("inf")
        for i in neighbor_idx:
            c = costs[i] + math.sqrt(d2[i])
            if c < best_cost and not segment_in_collision(nodes[i], new, rects):
                best_i, best_cost = int(i), c
        if best_i < 0:
            continue  # new point is unreachable from the current tree

        nodes[n] = new
        parents.append(best_i)
        costs.append(best_cost)
        n += 1

        # Rewire: let neighbors adopt the new node if it shortens them.
        for i in neighbor_idx:
            c_through_new = best_cost + math.sqrt(d2[i])
            if c_through_new < costs[i] and \
               not segment_in_collision(new, nodes[i], rects):
                parents[i] = n - 1
                costs[i] = c_through_new

        # Snapshot the tree every 50 nodes for the animation.
        if n % 50 == 0:
            history.append((n, list(parents)))

    history.append((n, list(parents)))

    # Best node within tolerance of the goal, accounting for the last hop.
    best_i, best_total = -1, float("inf")
    for i in range(n):
        d_goal = math.hypot(nodes[i][0] - goal[0], nodes[i][1] - goal[1])
        if d_goal <= GOAL_TOL and costs[i] + d_goal < best_total:
            if not segment_in_collision(nodes[i], goal, rects):
                best_i, best_total = i, costs[i] + d_goal

    path = []
    if best_i >= 0:
        path = [goal]
        i = best_i
        while i != -1:
            path.append((float(nodes[i][0]), float(nodes[i][1])))
            i = parents[i]
        path.reverse()

    return {
        "path": path,
        "length": best_total if best_i >= 0 else float("inf"),
        "expanded": n,
        "time": time.perf_counter() - t0,
        "history": history,
        "nodes": nodes[:n].copy(),
        "parents": list(parents),
    }
