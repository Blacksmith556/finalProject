from __future__ import annotations

import numpy as np

PATH_INFO = {
    "P1_raster": "Top-down lawnmower grid at 40 cm height",
    "P2_arc": "Horizontal arc around the workspace, ~45 deg elevation",
    "P3_dome": "Two elevation rings (35 and 65 deg) around the workspace",
    "P4_sweep": "Single straight oblique pass, left to right",
    "P5_pan": "Fixed camera position, rotate to look across the table",
}


def _vp(pos, look_at):
    pos, look_at = np.asarray(pos, float), np.asarray(look_at, float)
    return {"position": pos, "look_at": look_at}


def p1_raster(c, ws_x, ws_y, height=0.40):
    xs = [ws_x[0] + 0.07, ws_x[1] - 0.09]
    ys = [ws_y[1] - 0.04, 0.0, ws_y[0] + 0.04]
    vps = []
    for i, x in enumerate(xs):
        row = ys if i % 2 == 0 else ys[::-1]
        for y in row:
            vps.append(_vp([x, y, height], [x, y, 0.0]))
    return vps


def p2_arc(c, radius=0.30, elevation_deg=45.0, az_range_deg=70.0, n=7):
    c = np.asarray(c, float)
    el = np.radians(elevation_deg)
    vps = []
    for az in np.radians(np.linspace(-az_range_deg, az_range_deg, n)):
        d = np.array([-np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)])
        vps.append(_vp(c + radius * d, c))
    return vps


def p3_dome(c, radius=0.32, rings=((35.0, 4, 70.0), (65.0, 3, 50.0))):
    c = np.asarray(c, float)
    vps = []
    for k, (el_deg, n, az_range) in enumerate(rings):
        el = np.radians(el_deg)
        azs = np.linspace(-az_range, az_range, n)
        if k % 2 == 1:
            azs = azs[::-1]
        for az in np.radians(azs):
            d = np.array([-np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)])
            vps.append(_vp(c + radius * d, c))
    return vps


def p4_sweep(c, ws_y, x=0.17, height=0.33, n=5):
    c = np.asarray(c, float)
    vps = []
    for y in np.linspace(ws_y[1] + 0.05, ws_y[0] - 0.05, n):
        vps.append(_vp([x, y, height], [c[0], y * 0.6, c[2]]))
    return vps


def p5_pan(c, ws_x, ws_y, pos=(0.22, 0.0, 0.42)):
    targets = [
        (ws_x[1] - 0.05, ws_y[1] - 0.05), (ws_x[1] - 0.05, ws_y[0] + 0.05),
        (ws_x[0] + 0.05, ws_y[0] + 0.05), (ws_x[0] + 0.05, ws_y[1] - 0.05),
        (c[0], c[1]),
    ]
    return [_vp(pos, [tx, ty, 0.0]) for tx, ty in targets]


def build_all(setup: dict) -> dict:
    c = setup["target_center"]
    ws_x, ws_y = setup["table"]["workspace_x"], setup["table"]["workspace_y"]
    return {
        "P1_raster": p1_raster(c, ws_x, ws_y),
        "P2_arc": p2_arc(c),
        "P3_dome": p3_dome(c),
        "P4_sweep": p4_sweep(c, ws_y),
        "P5_pan": p5_pan(c, ws_x, ws_y),
    }
