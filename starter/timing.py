"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def interp_pose(t_query, odom: dict):
    """Pose (x, y, yaw) của robot tại t_query (vô hướng hoặc mảng), nội suy tuyến tính theo timestamp.

    Phải unwrap yaw (np.unwrap) trước khi nội suy, để góc không bị nhảy 2π khi đi qua ±π.
    Ném ExtrapolationError nếu có t_query ngoài [odom["t"][0], odom["t"][-1]].
    Trả ba mảng cùng hình dạng với t_query.
    Ví dụ (slide 45): x = 1,00 tại 2,20 s; 1,30 tại 2,40 s → x(2,30) = 1,15.
    """
    q = np.asarray(t_query, float)
    t = np.asarray(odom["t"], float)
    if np.any((q < t[0]) | (q > t[-1])):
        raise ExtrapolationError("timestamp ngoài khoảng odometry")
    return (np.interp(q, t, odom["x"]), np.interp(q, t, odom["y"]),
            np.interp(q, t, np.unwrap(odom["yaw"])))


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    c_L = np.atleast_2d(np.asarray(c_L, float))
    p_B = frames.transform(calib["T_B_L"], c_L)
    x0, y0, yaw0 = interp_pose(t_point, odom)
    x1, y1, yaw1 = interp_pose(t_cam, odom)
    p_W = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw0), p_B) + np.column_stack((x0, y0, np.zeros(len(c_L))))
    p_B_cam = np.einsum("nij,nj->ni", np.transpose(lib_rot_z_batch(yaw1), (0, 2, 1)),
                        p_W - np.column_stack((x1, y1, np.zeros(len(c_L)))))
    p_C = frames.transform(frames.inv_T(calib["T_B_C"]), p_B_cam)
    return camera.project(calib["K"], p_C)[0]


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    if grid_ms is None:
        grid_ms = np.arange(-50, 251, 2, dtype=float)
    grid_ms = np.asarray(grid_ms, float)
    def evaluate(ms):
        parts = [tau_cost(log, calib, ms / 1000, seg) for seg in segments]
        valid = [(r, n) for r, n in parts if n and np.isfinite(r)]
        total_n = sum(n for _, n in valid)
        total = np.sqrt(sum(r * r * n for r, n in valid) / total_n) if total_n else float("inf")
        return total, [r for r, _ in parts]
    values = [evaluate(ms) for ms in grid_ms]
    curves = {"grid_ms": grid_ms.tolist(), "total": [v[0] for v in values]}
    for j, seg in enumerate(segments):
        curves[seg] = [v[1][j] for v in values]
    coarse = grid_ms[int(np.argmin(curves["total"]))]
    fine = np.arange(coarse - 3, coarse + 3.001, 0.25)
    best = min(fine, key=lambda ms: evaluate(ms)[0])
    return float(best / 1000), curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    cen = scan_centers(log.lidar, calib["pole_radius"])
    raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    valid = (raw - tau >= log.odom["t"][0]) & (raw - tau <= log.odom["t"][-1])
    raw = raw[valid]
    pole_id = cen["pole_id"][valid]
    p_B = frames.transform(calib["T_B_L"], cen["c_L"][valid])
    x, y, yaw = interp_pose(raw - tau, log.odom)
    p_W = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw), p_B) + np.column_stack((x, y, np.zeros(len(x))))
    means = {}
    for seg in ("S0", "S1", "S2"):
        a, b = log.segment(seg)
        mask = (raw - tau >= a) & (raw - tau <= b)
        means[seg] = {int(i): float(p_W[mask & (pole_id == i), 0].mean())
                      for i in np.unique(pole_id[mask])}
    shifts = {}
    speeds = {}
    for seg in ("S1", "S2"):
        common = means["S0"].keys() & means[seg].keys()
        shifts[seg] = float(np.mean([means[seg][i] - means["S0"][i] for i in common]))
        a, b = log.segment(seg)
        xa, ya, _ = interp_pose(a, log.odom)
        xb, yb, _ = interp_pose(b, log.odom)
        speeds[seg] = float(np.hypot(xb - xa, yb - ya) / (b - a))
    return {"dx_S1_m": shifts["S1"], "dx_S2_m": shifts["S2"],
            "v_S1": speeds["S1"], "v_S2": speeds["S2"],
            "ratio": shifts["S1"] / shifts["S2"],
            "tau_S1_ms": (tau + shifts["S1"] / speeds["S1"]) * 1000,
            "tau_S2_ms": (tau + shifts["S2"] / speeds["S2"]) * 1000}


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    points_L = np.atleast_2d(np.asarray(points_L, float))
    p_B = frames.transform(calib["T_B_L"], points_L)
    x, y, yaw = interp_pose(t0 + np.asarray(t_rel, float), odom)
    p_W = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw), p_B) + np.column_stack((x, y, np.zeros(len(points_L))))
    x0, y0, yaw0 = interp_pose(t0, odom)
    return (p_W - np.array([x0, y0, 0])) @ frames.rot_z(yaw0)


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    return cam["t_meas"]


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
