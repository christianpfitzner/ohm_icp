#!/usr/bin/env python3
"""Two scans of the hall, matched by your ICP, one iteration at a time. No ROS, no simulator.

    python3 student/two_scans.py                  every pair counts (d_max 0)
    python3 student/two_scans.py --d-max 0.3      pairs farther apart than 0.3 m do not count (STUDENT 1.7)
    python3 student/two_scans.py --save two.png   no window: the start and the end into a file

data/scan1.txt is the model M, data/scan2.txt the data D: two scans of the robot 1.5 s apart, one point (x, y)
per line, in m, in the frame of the laser. ICP moves D onto M. The window shows M grey, D where ICP starts
amber, D after the iteration red, and the pairs of step 1 light blue (dashed: a pair that does not count).
A key or a click shows the next iteration. The terminal prints one line per iteration, and at the end the
true motion of the robot, from the simulator.
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)

import icp                                                    # noqa: E402

DATA = os.path.join(os.path.dirname(HERE), "data")
COLORS = {"model": "0.6", "start": "#f2a516", "now": "#e5403a", "pair": "#66ccff"}


def load(name):
    """The points of data/<name> as an N x 2 array, and the true motion from its '# truth' line, if any."""
    truth = None
    with open(os.path.join(DATA, name), encoding="utf-8") as handle:
        for line in handle:
            if line.startswith("# truth:"):
                x, y, deg = (float(v) for v in line.split(":")[1].split()[:3])
                truth = icp.se2(x, y, math.radians(deg))
    return np.loadtxt(os.path.join(DATA, name)), truth


def match(d_max=0.0, max_iter=50, eps=1e-7):
    """Your ICP on the two scans: (M, D, trace, truth); trace has one entry (T, index, keep, error) per iteration."""
    M, _ = load("scan1.txt")
    D, truth = load("scan2.txt")
    trace = []
    icp.icp(M, D, d_max=d_max, max_iter=max_iter, eps=eps, trace=trace)
    return M, D, trace, truth


def pose_text(T):
    x, y, phi = icp.pose_of(T)
    return f"x {x:6.3f} m, y {y:6.3f} m, phi {math.degrees(phi):6.2f} deg"


def report(trace, truth, points):
    """The lines of the terminal: one per iteration, then ICP against the truth."""
    lines = [f"iteration {k:2d} | {int(np.count_nonzero(keep)):3d} of {points} pairs | "
             f"error {math.sqrt(max(error, 0.0)) * 1000:6.1f} mm | T: {pose_text(T)}"
             for k, (T, _, keep, error) in enumerate(trace, 1)]
    if trace and truth is not None:
        T = trace[-1][0]
        x, y, phi = icp.pose_of(np.linalg.inv(truth) @ T)
        lines += [f"ICP after {len(trace)} iterations: {pose_text(T)}",
                  f"the true motion:          {pose_text(truth)}",
                  f"ICP is off by {math.hypot(x, y):.3f} m and {abs(math.degrees(phi)):.2f} deg"]
    return lines


def draw(ax, M, D, trace, k, d_max, limits):
    """Iteration k (0: the start) into the axes ax."""
    ax.clear()
    ax.set_facecolor("0.13")
    ax.plot(M[:, 0], M[:, 1], ".", color=COLORS["model"], ms=4, label="M, the model (scan 1)")
    ax.plot(D[:, 0], D[:, 1], ".", color=COLORS["start"], ms=3, label="D where ICP starts (scan 2)")
    if k > 0:
        T, index, keep, error = trace[k - 1]
        before = icp.transform(trace[k - 2][0] if k > 1 else np.eye(3), D)     # D at step 1 of this iteration
        for j in range(0, len(D), 2):
            a, b = before[j], M[index[j]]
            ax.plot((a[0], b[0]), (a[1], b[1]), "-" if keep[j] else ":", color=COLORS["pair"], lw=0.7)
        now = icp.transform(T, D)
        ax.plot(now[:, 0], now[:, 1], ".", color=COLORS["now"], ms=4, label=f"D after iteration {k}")
        ax.set_title(f"iteration {k} of {len(trace)}: {int(np.count_nonzero(keep))} of {len(D)} pairs count, "
                     f"error {math.sqrt(error) * 1000:.0f} mm" + (f", d_max {d_max} m" if d_max > 0 else ""))
    else:
        ax.set_title(f"the start: {len(M)} points in M, {len(D)} in D")
    ax.plot(0, 0, "w^", ms=8)
    ax.set_xlim(limits[0], limits[1])
    ax.set_ylim(limits[2], limits[3])
    ax.set_aspect("equal")
    ax.set_xlabel("x in m (frame of the laser at scan 1)")
    ax.set_ylabel("y in m")
    ax.legend(loc="lower left", fontsize=8)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--d-max", type=float, default=0.0, help="m, pairs farther apart do not count; 0: all count")
    ap.add_argument("--max-iter", type=int, default=50)
    ap.add_argument("--save", metavar="FILE", help="no window: the start and the end into this image")
    args = ap.parse_args(argv)
    M, D, trace, truth = match(args.d_max, args.max_iter)
    for line in report(trace, truth, len(D)):
        print(line)
    import matplotlib
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    both = np.vstack((M, D))
    limits = (both[:, 0].min() - 0.5, both[:, 0].max() + 0.5, both[:, 1].min() - 0.5, both[:, 1].max() + 0.5)
    if args.save:
        fig, axes = plt.subplots(1, 2, figsize=(14, 6))
        draw(axes[0], M, D, trace, 0, args.d_max, limits)
        draw(axes[1], M, D, trace, len(trace), args.d_max, limits)
        fig.tight_layout()
        fig.savefig(args.save, dpi=120)
        print(f"written to {args.save}")
        return 0
    fig, ax = plt.subplots(figsize=(9, 7))
    fig.canvas.manager.set_window_title("ICP on two scans: a key or a click for the next iteration")
    for k in range(len(trace) + 1):
        draw(ax, M, D, trace, k, args.d_max, limits)
        fig.canvas.draw_idle()
        if k == len(trace):
            break
        try:
            plt.waitforbuttonpress()
        except Exception:                      # the window was closed
            return 0
        if not plt.fignum_exists(fig.number):
            return 0
    plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
