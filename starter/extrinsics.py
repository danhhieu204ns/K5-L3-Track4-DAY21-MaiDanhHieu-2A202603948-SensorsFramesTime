"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t0, t1 = log.segment(segment)
    lm = (log.lidar["scan_stamp"][cen["scan_id"]] >= t0) & (log.lidar["scan_stamp"][cen["scan_id"]] <= t1)
    cam = log.camera
    cm = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    ids = sorted(set(cen["pole_id"][lm]) & set(cam["pole_id"][cm]))
    centers = np.array([cen["c_L"][lm & (cen["pole_id"] == i)].mean(axis=0) for i in ids])
    actual = np.array([[cam["u"][cm & (cam["pole_id"] == i)].mean(),
                        cam["v"][cm & (cam["pole_id"] == i)].mean()] for i in ids])
    points = frames.transform(frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]), centers)
    uv, _ = camera.project(calib["K"], points)
    return {"pole_id": np.asarray(ids, int), "Z": points[:, 2], "du": uv[:, 0] - actual[:, 0],
            "dv": uv[:, 1] - actual[:, 1], "c_L": centers, "uv_cam": actual}


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z, du = np.asarray(Z, float), np.asarray(du, float)
    if len(Z) < 2 or np.unique(Z).size < 2:
        raise ValueError("cần ít nhất hai khoảng cách khác nhau")
    a, b = np.linalg.lstsq(np.column_stack((np.ones(len(Z)), 1 / Z)), du, rcond=None)[0]
    theta = float(np.degrees(np.arctan(a / f)))
    d = float(b / f)
    return {"a_px": float(a), "b_px_m": float(b), "theta_deg": theta, "d_m": d,
            "kind": "rotation" if abs(d) < 0.01 else "translation" if abs(a) < 1 else "both"}


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    r = pole_residuals(log, calib)
    if init is None:
        init = classify_offset(r["Z"], r["du"], calib["K"][0, 0])
    original = np.asarray(calib["T_B_L"], float)
    R, t = original[:3, :3], original[:3, 3]
    def cost(theta, d):
        T = frames.make_T(frames.rot_z(np.radians(theta)) @ R, t + [0, d, 0])
        P = frames.transform(frames.lidar_to_camera_T(T, calib["T_B_C"]), r["c_L"])
        return camera.reprojection_rmse(r["uv_cam"], camera.project(calib["K"], P)[0])
    before = cost(0, 0)
    center_theta, center_d = init["theta_deg"], init["d_m"]
    best = (float("inf"), center_theta, center_d)
    for theta in np.linspace(center_theta - span_deg, center_theta + span_deg, 31):
        for d in np.linspace(center_d - span_m, center_d + span_m, 31):
            candidate = (cost(theta, d), theta, d)
            if candidate[0] < best[0]:
                best = candidate
    coarse_theta, coarse_d = best[1:]
    step_theta, step_d = span_deg / 15 / 10, span_m / 15 / 10
    for theta in np.linspace(coarse_theta - 15 * step_theta, coarse_theta + 15 * step_theta, 31):
        for d in np.linspace(coarse_d - 15 * step_d, coarse_d + 15 * step_d, 31):
            candidate = (cost(theta, d), theta, d)
            if candidate[0] < best[0]:
                best = candidate
    after, theta, d = best
    new = dict(calib)
    new["T_B_L"] = frames.make_T(frames.rot_z(np.radians(theta)) @ R, t + [0, d, 0])
    return new, {"theta_deg": float(theta), "d_m": float(d), "rms_before_px": before, "rms_after_px": float(after)}
