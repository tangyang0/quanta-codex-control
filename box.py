import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.optimize import least_squares


def rot(ax, a):
    return R.from_euler(ax, a).as_matrix()


def fk(q, arm=None):
    if arm is None:
        arm = {
            "base_xyz": [0.192, -0.266, 0.8755],
            "base_rpy": [0, 0, 0],
            "tool_xyz": [0.217, 0, -0.010],
        }
    if arm["base_xyz"] is None or arm["base_rpy"] is None:
        raise ValueError("Missing calibrated base transform")
    a, b, c, d, e, f = q
    A = R.from_euler("xyz", arm["base_rpy"]).as_matrix() @ rot("z", a)
    B = A @ rot("y", b)
    C = A @ rot("y", b + c)
    D = A @ rot("y", b + c + d)
    E = D @ rot("z", e)
    F = E @ rot("x", f)
    return (
        np.array(arm["base_xyz"])
        + A @ [0.025, 0, 0]
        + B @ [-0.26, 0, 0]
        + C @ [0.2315, 0, 0.075]
        + D @ [0.0825, 0, 0.085]
        + E @ [0.0395, 0, -0.0945]
        + F @ arm["tool_xyz"],
        F,
    )


def solve(q, p, r, arm=None):
    def err(q):
        t, u = fk(q, arm)
        return np.r_[t - p, 0.15 * R.from_matrix(r.T @ u).as_rotvec()]

    m = least_squares(
        err,
        q,
        bounds=(
            (arm["lower"], arm["upper"])
            if arm is not None
            else (
                [-2.79, 0, -2.79, -1.56, -1.39, -1.74],
                [2.79, 3.43, 0, 1.56, 1.39, 1.74],
            )
        ),
    )
    return m.x, np.linalg.norm(m.fun)


if __name__ == "__main__":
    for tilt in [40, 45, 50, 55, 60]:
        for yaw in [0, 10, 20]:
            q = [0.4, 1.8, -1.8, 0.85, 0, 0]
            r = rot("z", np.deg2rad(yaw)) @ rot("y", np.deg2rad(tilt))
            for i, (y, z, a) in enumerate(
                [(-0.064, 0.877, 0), (-0.064, 0.928, 0), (-0.16, 0.934, 0)]
                + [(-0.16, 0.934, a) for a in range(10, 101, 10)]
            ):
                q, err = solve(q, [0.674, y, z], rot("x", np.deg2rad(a)) @ r)
                if err > 0.0005:
                    break
            print(tilt, yaw, i, a, round(err, 4))
