from __future__ import annotations

import numpy as np
from scipy.optimize import least_squares

JOINT_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]

_JOINT_ORIGINS = [
    ((0.0, 0.0, 0.12825), (0.0, 0.0, 0.0)),
    ((0.0, -0.03, 0.115), (1.5708, 0.0, 0.0)),
    ((0.0, 0.28, 0.0), (-3.1416, 0.0, 0.0)),
    ((0.0, -0.14, 0.02), (1.5708, 0.0, 0.0)),
    ((0.0285, 0.0, 0.105), (0.0, 1.5708, 0.0)),
    ((-0.105, 0.0, 0.0285), (0.0, -1.5708, 0.0)),
]
LOWER = np.array([-2.68, -2.61, -2.61, -2.60, -2.53, -2.60])
UPPER = -LOWER
VMAX = np.array([1.6, 1.6, 1.6, 1.6, 1.6, 3.2])
AMAX = np.array([0.86, 0.43, 0.34, 0.86, 8.6, 8.6])

TOOL_OFFSET = ((0.0, 0.0, 0.130), (0.0, 0.0, 1.57079632679))


def rpy_to_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def matrix_to_rpy(r: np.ndarray) -> list[float]:
    p = np.arcsin(np.clip(-r[2, 0], -1.0, 1.0))
    return [float(np.arctan2(r[2, 1], r[2, 2])), float(p), float(np.arctan2(r[1, 0], r[0, 0]))]


def make_tf(xyz, rpy) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rpy_to_matrix(*rpy)
    t[:3, 3] = xyz
    return t


def _rotz(q: float) -> np.ndarray:
    c, s = np.cos(q), np.sin(q)
    t = np.eye(4)
    t[:2, :2] = [[c, -s], [s, c]]
    return t


_ORIGIN_TFS = [make_tf(xyz, rpy) for xyz, rpy in _JOINT_ORIGINS]
T_EE_TOOL = make_tf(*TOOL_OFFSET)


def fk_all(q) -> list[np.ndarray]:
    t = np.eye(4)
    out = []
    for origin, qi in zip(_ORIGIN_TFS, q):
        t = t @ origin @ _rotz(qi)
        out.append(t.copy())
    return out


def fk(q) -> np.ndarray:
    return fk_all(q)[-1]


def manipulability(q, t_ee_cam: np.ndarray | None = None, eps: float = 1e-5) -> float:
    t_ee_cam = np.eye(4) if t_ee_cam is None else t_ee_cam
    q = np.asarray(q, float)
    t0 = fk(q) @ t_ee_cam
    jac = np.zeros((6, 6))
    for i in range(6):
        dq = q.copy()
        dq[i] += eps
        t1 = fk(dq) @ t_ee_cam
        jac[:3, i] = (t1[:3, 3] - t0[:3, 3]) / eps
        dr = t1[:3, :3] @ t0[:3, :3].T
        jac[3:, i] = np.array([dr[2, 1] - dr[1, 2], dr[0, 2] - dr[2, 0], dr[1, 0] - dr[0, 1]]) / (2 * eps)
    return float(np.sqrt(max(np.linalg.det(jac @ jac.T), 0.0)))


def ik_look_at(
    cam_pos,
    look_dir,
    t_ee_cam: np.ndarray,
    seed,
    table_z: float = 0.0,
    clearance: float = 0.05,
    n_restarts: int = 12,
    rng: np.random.Generator | None = None,
):
    rng = np.random.default_rng(0) if rng is None else rng
    cam_pos = np.asarray(cam_pos, float)
    look_dir = np.asarray(look_dir, float) / np.linalg.norm(look_dir)
    seed = np.asarray(seed, float)

    def residual(q, w_seed):
        links = fk_all(q)
        t_cam = links[-1] @ t_ee_cam
        r_pos = t_cam[:3, 3] - cam_pos
        r_dir = 0.3 * (t_cam[:3, 2] - look_dir)
        tip = (links[-1] @ T_EE_TOOL)[:3, 3]
        heights = np.array([links[3][2, 3], links[4][2, 3], links[5][2, 3], tip[2]])
        r_col = 5.0 * np.minimum(heights - (table_z + clearance), 0.0)
        r_seed = w_seed * (q - seed)
        return np.concatenate([r_pos, r_dir, r_col, r_seed])

    best = None
    starts = [seed] + [rng.uniform(LOWER * 0.9, UPPER * 0.9) for _ in range(n_restarts)]
    for k, q0 in enumerate(starts):
        sol = least_squares(residual, np.clip(q0, LOWER, UPPER), args=(0.01,), bounds=(LOWER, UPPER),
                            xtol=1e-10, ftol=1e-10, max_nfev=400)
        sol = least_squares(residual, sol.x, args=(1e-4,), bounds=(LOWER, UPPER),
                            xtol=1e-12, ftol=1e-12, max_nfev=400)
        q = sol.x
        t_cam = fk(q) @ t_ee_cam
        pos_err = float(np.linalg.norm(t_cam[:3, 3] - cam_pos))
        ang_err = float(np.degrees(np.arccos(np.clip(t_cam[:3, 2] @ look_dir, -1, 1))))
        margin = float(np.min(np.minimum(q - LOWER, UPPER - q)))
        score = (pos_err * 100 + ang_err / 10 + 0.05 * np.linalg.norm(q - seed)
                 + 5.0 * max(0.0, np.radians(10.0) - margin))
        if best is None or score < best[0]:
            best = (score, q, pos_err, ang_err)
        if k == 0 and pos_err < 1e-3 and ang_err < 0.5 and margin > np.radians(10.0):
            break
    return best[1], best[2], best[3]
