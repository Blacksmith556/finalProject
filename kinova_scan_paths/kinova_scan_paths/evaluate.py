from __future__ import annotations

import numpy as np

from . import kinematics as kin

READY_Q = np.array([0.0, 0.35, 2.3, 0.0, 0.9, 0.0])


def camera_mount(setup) -> np.ndarray:
    cam = setup["camera"]
    return kin.make_tf(cam["mount_xyz"], cam["mount_rpy"])


def sample_surface(setup, table_step=0.015):
    tz = setup["table"]["z"]
    (x0, x1), (y0, y1) = setup["table"]["workspace_x"], setup["table"]["workspace_y"]
    gx, gy = np.meshgrid(np.arange(x0, x1 + 1e-9, table_step), np.arange(y0, y1 + 1e-9, table_step))
    table_p = np.c_[gx.ravel(), gy.ravel(), np.full(gx.size, tz)]
    table_n = np.tile([0.0, 0.0, 1.0], (len(table_p), 1))

    obj_p, obj_n = [], []
    for ob in setup["objects"]:
        cx, cy = ob["center"]
        r, h = ob["radius"], ob["height"]
        for th in np.linspace(0, 2 * np.pi, 24, endpoint=False):
            n = np.array([np.cos(th), np.sin(th), 0.0])
            for z in np.linspace(tz + 0.1 * h, tz + 0.9 * h, 5):
                obj_p.append([cx + r * n[0], cy + r * n[1], z])
                obj_n.append(n)
        for rr in (0.0, 0.5 * r):
            for th in np.linspace(0, 2 * np.pi, 6, endpoint=False):
                obj_p.append([cx + rr * np.cos(th), cy + rr * np.sin(th), tz + h])
                obj_n.append([0.0, 0.0, 1.0])
    return (table_p, table_n), (np.array(obj_p), np.array(obj_n))


def visible(points, normals, t_cam, cam_cfg, max_incidence_deg=75.0):
    r, p = t_cam[:3, :3], t_cam[:3, 3]
    pc = (points - p) @ r
    z = pc[:, 2]
    in_range = (z > cam_cfg["min_range"]) & (z < cam_cfg["max_range"])
    with np.errstate(divide="ignore", invalid="ignore"):
        in_h = np.abs(pc[:, 0] / z) < np.tan(np.radians(cam_cfg["hfov_deg"] / 2))
        in_v = np.abs(pc[:, 1] / z) < np.tan(np.radians(cam_cfg["vfov_deg"] / 2))
    to_cam = p - points
    to_cam /= np.linalg.norm(to_cam, axis=1, keepdims=True)
    facing = np.sum(normals * to_cam, axis=1) > np.cos(np.radians(max_incidence_deg))
    return in_range & in_h & in_v & facing


def segment_time(qa, qb, vel_scale, acc_scale):
    d = np.abs(np.asarray(qb) - np.asarray(qa))
    v, a = kin.VMAX * vel_scale, kin.AMAX * acc_scale
    t = np.where(d < v**2 / a, 2 * np.sqrt(d / a), d / v + v / a)
    return float(np.max(t))


def min_height_along(qa, qb, n=20):
    lowest = np.inf
    for s in np.linspace(0, 1, n):
        links = kin.fk_all((1 - s) * qa + s * qb)
        tip = (links[-1] @ kin.T_EE_TOOL)[2, 3]
        lowest = min(lowest, links[3][2, 3], links[4][2, 3], links[5][2, 3], tip)
    return lowest


def evaluate_path(viewpoints, setup, seed=READY_Q):
    t_ee_cam = camera_mount(setup)
    tbl = setup["table"]
    cam_cfg, mot = setup["camera"], setup["motion"]
    (tp, tn), (op, on) = sample_surface(setup)

    qs, pos_errs, ang_errs, cam_tfs = [], [], [], []
    q_prev = np.asarray(seed, float)
    rng = np.random.default_rng(0)
    for vp in viewpoints:
        look = vp["look_at"] - vp["position"]
        q, pe, ae = kin.ik_look_at(vp["position"], look, t_ee_cam, q_prev,
                                   table_z=tbl["z"], clearance=tbl["clearance"], rng=rng)
        qs.append(q)
        pos_errs.append(pe)
        ang_errs.append(ae)
        cam_tfs.append(kin.fk(q) @ t_ee_cam)
        q_prev = q
    qs = np.array(qs)

    reachable = (np.array(pos_errs) < 0.005) & (np.array(ang_errs) < 2.0)

    seq = [np.asarray(seed, float)] + list(qs) + [np.asarray(seed, float)]
    seg_t = [segment_time(a, b, mot["velocity_scaling"], mot["acceleration_scaling"])
             for a, b in zip(seq[:-1], seq[1:])]
    times, t = [], 0.0
    for k in range(len(qs)):
        t += seg_t[k]
        times.append(t)
        t += mot["dwell_s"]
    total_time = t + seg_t[-1]
    scan_time = times[-1] - times[0] + mot["dwell_s"]
    clearance = min(min_height_along(a, b) for a, b in zip(seq[:-1], seq[1:])) - tbl["z"]

    vis_t = np.array([visible(tp, tn, T, cam_cfg) for T in cam_tfs])
    vis_o = np.array([visible(op, on, T, cam_cfg) for T in cam_tfs])
    cam_pos = np.array([T[:3, 3] for T in cam_tfs])
    multi = np.zeros(len(op), bool)
    for i in range(len(op)):
        idx = np.where(vis_o[:, i])[0]
        if len(idx) < 2:
            continue
        rays = cam_pos[idx] - op[i]
        rays /= np.linalg.norm(rays, axis=1, keepdims=True)
        cosang = rays @ rays.T
        multi[i] = np.any(cosang < np.cos(np.radians(15.0)))

    cam_path_len = float(np.sum(np.linalg.norm(np.diff(cam_pos, axis=0), axis=1)))
    rot = 0.0
    for a, b in zip(cam_tfs[:-1], cam_tfs[1:]):
        rot += np.degrees(np.arccos(np.clip(a[:3, 2] @ b[:3, 2], -1, 1)))
    max_step = float(np.degrees(np.max(np.abs(np.diff(np.array(seq), axis=0)))))
    margin = float(np.min(np.minimum(qs - kin.LOWER, kin.UPPER - qs)))
    manip = float(min(kin.manipulability(q, t_ee_cam) for q in qs))

    return {
        "joints": qs,
        "times": np.array(times),
        "camera_tfs": cam_tfs,
        "metrics": {
            "n_viewpoints": len(viewpoints),
            "reachable": int(reachable.sum()),
            "max_pos_err_mm": 1000 * float(max(pos_errs)),
            "max_ang_err_deg": float(max(ang_errs)),
            "min_clearance_cm": 100 * float(clearance),
            "min_joint_margin_deg": float(np.degrees(margin)),
            "min_manipulability": manip,
            "table_coverage_pct": 100 * float(vis_t.any(0).mean()),
            "object_coverage_pct": 100 * float(vis_o.any(0).mean()),
            "object_multiview_pct": 100 * float(multi.mean()),
            "camera_path_m": cam_path_len,
            "view_direction_change_deg": float(rot),
            "max_joint_step_deg": max_step,
            "scan_time_s": float(scan_time),
            "total_time_s": float(total_time),
        },
    }
