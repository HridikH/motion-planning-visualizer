"""Run A* and RRT* on the same map, animate both side by side, save a GIF.

Usage:
    python compare.py                          # defaults: corridors map
    python compare.py --map cluttered
    python compare.py --map bugtrap --iters 4000 --seed 7
    python compare.py --map corridors --out my.gif
"""

import argparse

import matplotlib

matplotlib.use("Agg")  # headless: render straight to file
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Rectangle

import astar
import rrt_star
from maps import MAPS

N_FRAMES = 60  # animation frames per planner (both are stretched to this)


def draw_map(ax, m, title):
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 100)
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=11)
    ax.set_xticks([])
    ax.set_yticks([])
    for (x0, y0, x1, y1) in m["rects"]:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="dimgray"))
    ax.plot(*m["start"], "go", markersize=9, zorder=5, label="start")
    ax.plot(*m["goal"], "r*", markersize=14, zorder=5, label="goal")


def main():
    ap = argparse.ArgumentParser(description="A* vs RRT* side-by-side comparison")
    ap.add_argument("--map", default="corridors", choices=sorted(MAPS.keys()))
    ap.add_argument("--iters", type=int, default=2500, help="RRT* sample budget")
    ap.add_argument("--seed", type=int, default=1, help="RRT* random seed")
    ap.add_argument("--out", default=None, help="output GIF path")
    args = ap.parse_args()
    out = args.out or f"comparison_{args.map}.gif"

    m = MAPS[args.map]
    print(f"Map: {args.map}  start={m['start']}  goal={m['goal']}")

    print("Running A* ...")
    a_res = astar.plan(m["start"], m["goal"], m["rects"])
    print("Running RRT* ...")
    r_res = rrt_star.plan(m["start"], m["goal"], m["rects"],
                          iters=args.iters, seed=args.seed)

    # ---- stats table ----
    print()
    print(f"{'':14}{'A*':>12}{'RRT*':>12}")
    print(f"{'path length':14}{a_res['length']:>12.1f}{r_res['length']:>12.1f}")
    print(f"{'nodes':14}{a_res['expanded']:>12d}{r_res['expanded']:>12d}")
    print(f"{'time (s)':14}{a_res['time']:>12.3f}{r_res['time']:>12.3f}")
    print()

    # ---- animation ----
    fig, (ax_a, ax_r) = plt.subplots(1, 2, figsize=(11, 5.5))
    fig.suptitle(f"A* (grid) vs RRT* (sampling) on '{args.map}'", fontsize=13)
    draw_map(ax_a, m, f"A*: {a_res['expanded']} nodes, "
                      f"len {a_res['length']:.1f}, {a_res['time']*1e3:.0f} ms")
    draw_map(ax_r, m, f"RRT*: {r_res['expanded']} nodes, "
                      f"len {r_res['length']:.1f}, {r_res['time']*1e3:.0f} ms")

    # A* artists: expanded cells as dots, then the final path.
    a_scatter = ax_a.scatter([], [], s=4, c="skyblue", zorder=2)
    a_line, = ax_a.plot([], [], "b-", linewidth=2.5, zorder=4)

    # RRT* artists: tree edges as a line collection, then the final path.
    from matplotlib.collections import LineCollection
    r_edges = LineCollection([], colors="lightsalmon", linewidths=0.7, zorder=2)
    ax_r.add_collection(r_edges)
    r_line, = ax_r.plot([], [], "r-", linewidth=2.5, zorder=4)

    a_hist = a_res["history"]
    r_hist = r_res["history"]
    nodes = r_res["nodes"]

    def frame(k):
        # Phase 1 (frames 0..N_FRAMES-1): growth. Phase 2: show final paths.
        grow = min(k, N_FRAMES - 1) / (N_FRAMES - 1)

        # A*: reveal expansions in order.
        n_show = int(grow * len(a_hist))
        if n_show > 0:
            a_scatter.set_offsets(a_hist[:n_show])

        # RRT*: pick the tree snapshot closest to this progress point.
        snap_i = min(int(grow * len(r_hist)), len(r_hist) - 1)
        n_nodes, parents = r_hist[snap_i]
        segs = [(nodes[parents[i]], nodes[i])
                for i in range(1, n_nodes) if parents[i] >= 0]
        r_edges.set_segments(segs)

        if k >= N_FRAMES:  # growth done, draw the final paths
            if a_res["path"]:
                a_line.set_data(*zip(*a_res["path"]))
            if r_res["path"]:
                r_line.set_data(*zip(*r_res["path"]))
        return a_scatter, a_line, r_edges, r_line

    total = N_FRAMES + 15  # hold the final paths for 15 extra frames
    anim = FuncAnimation(fig, frame, frames=total, interval=50, blit=True)
    anim.save(out, writer=PillowWriter(fps=20))
    print(f"Wrote {out}")


if __name__ == "__main__":
    main()
