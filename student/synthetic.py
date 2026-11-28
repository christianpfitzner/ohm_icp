#!/usr/bin/env python3
"""Your ICP on two made-up scans of a room, one iteration at a time. No ROS, no simulator.

    python3 student/synthetic.py                              the robot moves 0.6 m, 0.1 m and turns 20 deg
    python3 student/synthetic.py --x 1.0 --deg 40             a motion of your own (x, y in m, deg)
    python3 student/synthetic.py --d-max 0.3                  pairs farther apart than 0.3 m do not count (STUDENT 1.7)
    python3 student/synthetic.py --metric line                point-to-line (extra task, STUDENT Z.1, Z.2)
    python3 student/synthetic.py --save view.png              no window: the start and the end into a file

A laser scanner (360 beams, 1 deg apart, 8 m, noise 1 cm) sees a corridor with a door, once from
the first pose (scan 1, the model M) and once after the robot moved by --x, --y, --deg (scan 2, the data D).
Both scans are in the frame of the robot when it took them, as your node gets them. ICP has to find the motion.

The window shows M grey, D where ICP starts amber, D after the iteration red, the pairs of step 1 light blue
(dotted: a pair that does not count). A key or a click shows the next iteration. The terminal prints one line
per iteration, and at the end the true motion and how far ICP is off.
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)

import icp                                                    # noqa: E402

# the room: walls as line segments (x0, y0, x1, y1) in m. A corridor 9.4 m long with a box in it and a door
# (x 3.5 to 4.5) into a side room with a pillar. Its end wall is beyond the 8 m of the scanner at scan 1.
ROOM = [(0, 0, 9.4, 0), (9.4, 0, 9.4, 3), (9.4, 3, 4.5, 3), (3.5, 3, 0, 3), (0, 3, 0, 0),       # corridor
        (1, 3, 1, 8), (1, 8, 8, 8), (8, 8, 8, 3), (8, 3, 4.5, 3),                               # side room
        (3, 5, 4, 5), (4, 5, 4, 6), (4, 6, 3, 6), (3, 6, 3, 5),                                 # pillar
        (6, 1, 6.6, 1), (6.6, 1, 6.6, 1.6), (6.6, 1.6, 6, 1.6), (6, 1.6, 6, 1)]                 # box
START = (1.0, 1.5, 0.0)                       # pose of the robot at scan 1 in the room: x, y, heading
BEAMS, RANGE_MAX, NOISE = 360, 8.0, 0.01


def scan(pose, noise=NOISE, seed=0):
    """The points of one scan from `pose` (x, y, heading in the room), in the frame of the robot."""
    rng = np.random.default_rng(seed)
    x, y, heading = pose
    points = []
    for k in range(BEAMS):
        angle = heading + math.radians(k * 360.0 / BEAMS)
        dx, dy = math.cos(angle), math.sin(angle)
        best = RANGE_MAX
        for x0, y0, x1, y1 in ROOM:                            # ray against segment: x + r d = p0 + s (p1 - p0)
            ex, ey = x1 - x0, y1 - y0
            det = -dx * ey + dy * ex
            if abs(det) < 1e-12:
                continue
            r = (-(x0 - x) * ey + (y0 - y) * ex) / det
            s = (dx * (y0 - y) - dy * (x0 - x)) / det
            if 0.0 <= s <= 1.0 and 0.05 < r < best:
                best = r
        if best < RANGE_MAX:
            r = best + rng.normal(0.0, noise)
            a = math.radians(k * 360.0 / BEAMS)
            points.append((r * math.cos(a), r * math.sin(a)))
    return np.array(points)


def dataset(x=0.6, y=0.1, deg=20.0, noise=NOISE):
    """(M, D, T_true): scan 1 at START, scan 2 after the motion (x, y, deg) in the frame of the robot at scan 1.
    T_true maps D onto M."""
    T_true = icp.se2(x, y, math.radians(deg))
    second = icp.se2(*START) @ T_true
    return scan(START, noise, seed=1), scan(icp.pose_of(second), noise, seed=2), T_true


def match(x=0.6, y=0.1, deg=20.0, d_max=0.0, metric="point", max_iter=50, noise=NOISE):
    """Your ICP on the dataset: (M, D, trace, T_true); trace has one entry (T, index, keep, error) per iteration."""
    M, D, T_true = dataset(x, y, deg, noise)
    trace = []
    icp.icp(M, D, d_max=d_max, max_iter=max_iter, trace=trace, metric=metric)
    return M, D, trace, T_true


def pose_text(T):
    x, y, phi = icp.pose_of(T)
    return f"x {x:6.3f} m, y {y:6.3f} m, phi {math.degrees(phi):7.2f} deg"


def report(trace, truth, points):
    """The lines of the terminal: one per iteration, then ICP against the truth."""
    lines = [f"iteration {k:2d} | {int(np.count_nonzero(keep)):3d} of {points} pairs | "
             f"error {math.sqrt(max(error, 0.0)) * 1000:6.1f} mm | T: {pose_text(T)}"
             for k, (T, _, keep, error) in enumerate(trace, 1)]
    if trace:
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
    ax.plot(M[:, 0], M[:, 1], ".", color="0.6", ms=4, label="M, the model (scan 1)")
    ax.plot(D[:, 0], D[:, 1], ".", color="#f2a516", ms=3, label="D where ICP starts (scan 2)")
    if k > 0:
        T, index, keep, error = trace[k - 1]
        before = icp.transform(trace[k - 2][0] if k > 1 else np.eye(3), D)     # D at step 1 of this iteration
        for j in range(0, len(D), 2):
            a, b = before[j], M[index[j]]
            ax.plot((a[0], b[0]), (a[1], b[1]), "-" if keep[j] else ":", color="#66ccff", lw=0.7)
        now = icp.transform(T, D)
        ax.plot(now[:, 0], now[:, 1], ".", color="#e5403a", ms=4, label=f"D after iteration {k}")
        ax.set_title(f"iteration {k} of {len(trace)}: {int(np.count_nonzero(keep))} of {len(D)} pairs count, "
                     f"error {math.sqrt(error) * 1000:.0f} mm" + (f", d_max {d_max} m" if d_max > 0 else ""))
    else:
        ax.set_title(f"the start: {len(M)} points in M, {len(D)} in D")
    ax.plot(0, 0, "w^", ms=8)
    ax.set_xlim(limits[0], limits[1])
    ax.set_ylim(limits[2], limits[3])
    ax.set_aspect("equal")
    ax.set_xlabel("x in m (frame of the robot at scan 1)")
    ax.set_ylabel("y in m")
    ax.legend(loc="lower left", fontsize=8)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--x", type=float, default=0.6, help="m, forward, the true motion between the scans")
    ap.add_argument("--y", type=float, default=0.1, help="m, to the left")
    ap.add_argument("--deg", type=float, default=20.0, help="deg, counter-clockwise")
    ap.add_argument("--d-max", type=float, default=0.0, help="m, pairs farther apart do not count; 0: all count")
    ap.add_argument("--metric", choices=("point", "line"), default="point", help="point-to-point or point-to-line")
    ap.add_argument("--noise", type=float, default=NOISE, help="m, standard deviation of a range")
    ap.add_argument("--max-iter", type=int, default=50)
    ap.add_argument("--save", metavar="FILE", help="no window: the start and the end into this image")
    args = ap.parse_args(argv)
    M, D, trace, truth = match(args.x, args.y, args.deg, args.d_max, args.metric, args.max_iter, args.noise)
    for line in report(trace, truth, len(D)):
        print(line)
    import matplotlib
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    both = np.vstack((M, D) + ((icp.transform(trace[-1][0], D),) if trace else ()))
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
    fig.canvas.manager.set_window_title("ICP on two scans of a room: a key or a click for the next iteration")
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
