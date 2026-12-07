"""ICP after Besl and McKay: the transform that maps the data set D onto the model set M.

    M   model, N_m x 2 numpy array, one point (x, y) per row      here: the older scan
    D   data,  N_d x 2 numpy array                                 here: the newer scan
    T   3 x 3 homogeneous transform (eq. 4.18): a point d of D lands at T (d, 1), close to its partner in M

The four steps of the script, section 4.1.3, and where they are:

    1  closest_points    for every d_j the closest m_i (brute force)                 STUDENT 1.1
    2  best_transform    R and t from the pairs: centroids, eq. 4.14 and 4.17         STUDENT 1.2, 1.3
    3  apply_step        move D by the step, add the step to T                        STUDENT 1.4
    4  icp               the loop: steps 1 to 3 until the error no longer changes     given
       pairs_kept        the weights of eq. 4.3: a pair too far apart does not count  STUDENT 1.7

Replace each `raise NotImplementedError("STUDENT ...")` by your code. The red box STUDENT ... in the handout
says what is given there, what to write and which test checks it.

numpy (the box in the handout, section "Getting started"):
    M[:, 0], M[:, 1]        the column of all x, of all y
    M.mean(axis=0)          the mean of every column: one point (x, y)
    M - c                   c subtracted from every row
    a * b, np.sum(a)        element by element; the sum of all entries
    A @ B                   the matrix product
"""
import math

import numpy as np


def closest_points(D, M):
    """Step 1, brute force: for every point d_j of D the closest point of M (STUDENT 1.1).

    Args:
        D: N_d x 2 numpy array, the data set.
        M: N_m x 2 numpy array, the model set.

    Returns:
        A tuple (index, distance) of two arrays of N_d numbers: M[index[j]] is the partner of D[j],
        distance[j] the distance between the two (not squared).
    """
    diff = D[:, None, :] - M[None, :, :]               # every d_j minus every m_i: N_d x N_m x 2
    # the squared distance of every d_j to every m_i (sum over the last axis of diff); then per row the
    # column of the smallest one (np.argmin) and the smallest one itself (np.min), as a distance, not squared
    # TODO STUDENT 1.1
    raise NotImplementedError("STUDENT 1.1")
    return index, distance


def best_transform(M, D):
    """Step 2: the T that maps the pairs (D[i], M[i]) onto each other best, eq. 4.4 (STUDENT 1.2, 1.3).

    Args:
        M: N x 2 numpy array, the partners in the model.
        D: N x 2 numpy array, the data points; row i of M and row i of D are pair i.

    Returns:
        T: 3 x 3 transform of eq. 4.18 with phi of eq. 4.14 and t of eq. 4.17.
    """
    # the two centroids, and both sets shifted by their own centroid (eq. 4.5 to 4.8)
    # TODO STUDENT 1.2
    raise NotImplementedError("STUDENT 1.2")
    # the angle from the two sums of eq. 4.14 with math.atan2; then the translation of eq. 4.17
    # TODO STUDENT 1.3
    raise NotImplementedError("STUDENT 1.3")
    return se2(t[0], t[1], phi)


def apply_step(T_step, T, D_now):
    """Step 3: move the data by the step of this iteration, and add the step to the transform so far (STUDENT 1.4).

    Args:
        T_step: 3 x 3 transform found in step 2 of this iteration.
        T: 3 x 3 transform of all iterations before: D_now = T applied to the original D.
        D_now: N_d x 2 numpy array, the data set where it is now.

    Returns:
        A tuple (T, D_now): T with T_step added after the old T; D_now moved by T_step.

    Example: iteration 1 finds T_1, iteration 2 finds T_2 for the points already moved by T_1. A point d ends at
    T_2 (T_1 d): as one matrix T_2 @ T_1, the newest step on the left.
    """
    # D_now moved by T_step; then T with T_step added, in the order of the example above
    # TODO STUDENT 1.4
    raise NotImplementedError("STUDENT 1.4")
    return T, D_now


def icp(M, D, T_init=None, max_iter=50, eps=1e-7, d_max=0.0, trace=None):
    """The ICP loop, steps 1 to 4 of the script. Given; your blocks are the functions it calls.

    Args:
        M: N_m x 2 numpy array, the model (the older scan).
        D: N_d x 2 numpy array, the data (the newer scan).
        T_init: 3 x 3 transform where D starts (task 2: the guess of the odometry); None = the identity.
        max_iter: At most this many iterations.
        eps: Step 4: stop when the error of eq. 4.4 (m^2) changed by less than this.
        d_max: Pairs farther apart than this do not count (STUDENT 1.7); 0 = every pair counts.
        trace: A list, or None. Every iteration appends (T, index, keep, error) to it (student/synthetic.py
            draws them).

    Returns:
        A tuple (T, info): T, 3 x 3, maps D onto M; info, a dict with iterations, error, pairs and points.
    """
    T = np.eye(3) if T_init is None else np.array(T_init, dtype=float)
    D_now = transform(T, D)
    error_prev, error, used, iteration = math.inf, math.inf, 0, 0
    for iteration in range(1, max_iter + 1):
        index, distance = closest_points(D_now, M)                         # step 1: the pairs
        keep = pairs_kept(distance, d_max)                                 #   the weights of eq. 4.3
        used = int(np.count_nonzero(keep))
        if used < 2:
            break
        M_pair = M[index[keep]]                                            # the partner of every kept point
        T_step = best_transform(M_pair, D_now[keep])                       # step 2
        T, D_now = apply_step(T_step, T, D_now)                            # step 3
        error = float(np.mean(np.sum((M_pair - D_now[keep]) ** 2, axis=1)))  # eq. 4.4
        if trace is not None:
            trace.append((T.copy(), index, keep, error))
        if abs(error_prev - error) < eps:                                  # step 4
            break
        error_prev = error
    return T, {"iterations": iteration, "error": error, "pairs": used, "points": len(D)}


def pairs_kept(distance, d_max):
    """The weights omega of eq. 4.3: a pair counts, or it does not (STUDENT 1.7).

    Args:
        distance: Array of N numbers, the distance of every pair in m.
        d_max: Pairs farther apart than this do not count; 0 switches it off (every pair counts).

    Returns:
        Array of N booleans, True for a pair that counts.
    """
    if d_max <= 0.0:
        return np.ones(len(distance), dtype=bool)
    # True for every pair whose distance is at most d_max: one comparison of the whole array
    # TODO STUDENT 1.7
    raise NotImplementedError("STUDENT 1.7")


# ------------------------------------------------------------------ given: transforms in 2D

def rotation(phi):
    """R(phi), 2 x 2."""
    c, s = math.cos(phi), math.sin(phi)
    return np.array([[c, -s], [s, c]])


def se2(x, y, phi):
    """T(phi, t) of eq. 4.18, 3 x 3."""
    c, s = math.cos(phi), math.sin(phi)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


def transform(T, P):
    """Every row p of P (N x 2) moved by T: R p + t."""
    return P @ T[:2, :2].T + T[:2, 2]


def pose_of(T):
    """(x, y, phi) of a 3 x 3 transform."""
    return float(T[0, 2]), float(T[1, 2]), math.atan2(T[1, 0], T[0, 0])
