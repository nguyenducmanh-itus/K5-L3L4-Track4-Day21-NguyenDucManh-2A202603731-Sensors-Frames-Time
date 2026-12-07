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
    t_scan = log.lidar["scan_stamp"][cen["scan_id"]]
    t0, t1 = log.segment(segment)
    lidar_rows = {}
    for pid in np.unique(cen["pole_id"][(t_scan >= t0) & (t_scan <= t1)]):
        m = (cen["pole_id"] == pid) & (t_scan >= t0) & (t_scan <= t1)
        lidar_rows[int(pid)] = np.mean(cen["c_L"][m], axis=0)
    cam = log.camera
    cm = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    camera_rows = {}
    for pid in np.unique(cam["pole_id"][cm]):
        m = cm & (cam["pole_id"] == pid)
        camera_rows[int(pid)] = np.array([np.mean(cam["u"][m]), np.mean(cam["v"][m])])
    ids = sorted(set(lidar_rows) & set(camera_rows))
    c_l = np.array([lidar_rows[i] for i in ids], float)
    uv_cam = np.array([camera_rows[i] for i in ids], float)
    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    p_c = frames.transform(T_C_L, c_l)
    uv_l, valid = camera.project(calib["K"], p_c)
    keep = valid & np.all(np.isfinite(uv_cam), axis=1)
    return {"pole_id": np.asarray(ids, int)[keep], "Z": p_c[keep, 2],
            "du": uv_l[keep, 0] - uv_cam[keep, 0], "dv": uv_l[keep, 1] - uv_cam[keep, 1],
            "c_L": c_l[keep], "uv_cam": uv_cam[keep]}


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z, du = np.asarray(Z, float).reshape(-1), np.asarray(du, float).reshape(-1)
    good = np.isfinite(Z) & np.isfinite(du) & (Z != 0)
    if np.unique(Z[good]).size < 2:
        raise ValueError("at least two distinct depths are required")
    A = np.column_stack((np.ones(good.sum()), 1.0 / Z[good]))
    a, b = np.linalg.lstsq(A, du[good], rcond=None)[0]
    d = float(b / f)
    theta = float(np.degrees(np.arctan(a / f)))
    kind = "rotation" if abs(d) < 0.01 else ("translation" if abs(a) < 1.0 else "both")
    return {"a_px": float(a), "b_px_m": float(b), "theta_deg": theta, "d_m": d, "kind": kind}


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    init = init or classify_offset((r := pole_residuals(log, calib))["Z"], r["du"], calib["K"][0, 0])
    theta0, d0 = float(init["theta_deg"]), float(init["d_m"])
    original = np.asarray(calib["T_B_L"], float)
    f = float(calib["K"][0, 0])

    def candidate(theta, d):
        out = dict(calib)
        T = original.copy()
        T[:3, :3] = frames.rot_z(np.radians(theta)) @ original[:3, :3]
        T[:3, 3] = original[:3, 3] + np.array([0.0, d, 0.0])
        out["T_B_L"] = T
        return out

    def score(theta, d):
        rr = pole_residuals(log, candidate(theta, d))
        return camera.reprojection_rmse(rr["uv_cam"], rr["uv_cam"] + np.column_stack((rr["du"], rr["dv"])))

    before = score(0.0, 0.0)
    best = (float("inf"), theta0, d0)
    step_t, step_d = 2 * span_deg / 30, 2 * span_m / 30
    for th in np.linspace(theta0 - span_deg, theta0 + span_deg, 31):
        for dd in np.linspace(d0 - span_m, d0 + span_m, 31):
            val = score(th, dd)
            if val < best[0]: best = (val, th, dd)
    _, th0, dd0 = best
    best = (float("inf"), th0, dd0)
    for th in np.linspace(th0 - step_t, th0 + step_t, 31):
        for dd in np.linspace(dd0 - step_d, dd0 + step_d, 31):
            val = score(th, dd)
            if val < best[0]: best = (val, th, dd)
    val, th, dd = best
    return candidate(th, dd), {"theta_deg": float(th), "d_m": float(dd),
                               "rms_before_px": float(before), "rms_after_px": float(val)}
