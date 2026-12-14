"""Xưởng tính năng CVAT · Fusion Audit Studio (Day 27 Bonus +10).

Kết hợp 5 tính năng trong một công cụ chạy cục bộ trên số liệu (không dùng ảnh gốc):
  1. Đèn tín hiệu camera (⭐) + Biểu đồ CUSUM tìm frame bắt đầu lỗi calibration (⭐⭐⭐)
  2. Bác sĩ xe đỗ/xe chạy (⭐⭐) + Tự hiệu chỉnh góc yaw camera (⭐⭐⭐) + Ước lượng độ trễ Δt (⭐⭐⭐)
  3. Đề xuất sửa nhãn tự động: Khóa kích thước (⭐) + Chống lật hướng (⭐) + Unswap ID + Máy dò bóng ma (⭐⭐)
  4. Bộ định tuyến lượt mở ảnh tối ưu dưới ngân sách 30 lượt / 3 lượt mỗi track / 10 mỗi sequence (⭐⭐)
  5. Phép thử ngược (--stress-test): tự gieo góc xoay vào bản sao sequence sạch trong bộ nhớ để đo recall (⭐⭐⭐)

Cách chạy (1 dòng từ gốc repo, chỉ dùng numpy + pyyaml):
  python ket-qua/tinh-nang/fusion_audit_studio.py --data data --thresholds ket-qua/thresholds.yaml --out ket-qua/tinh-nang --stress-test
"""
import argparse
import csv
import html
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
from day27_geometry import euler_xyz, points_in_box, project_box, read_pcd_xyz, rotate_camera, velo_to_cam  # noqa: E402
from fusion_checks_l2 import DEFAULTS, RULES, _box_iou, load_context  # noqa: E402


def angle_sweep_static(ctx, cam, frames_range, sweep=np.linspace(-2.0, 2.0, 161)):
    """Tìm góc bù yaw (deg) tối ưu trên xe đỗ cho một camera và khoảng frame."""
    size = ctx["calib"]["image_size"]
    K = ctx["calib"]["intrinsic"][cam]
    best_deg, best_med, base_med = 0.0, 1e9, 0.0
    frame_set = set(frames_range)
    for deg in sweep:
        errs = []
        for fr in ctx["labels"]:
            idx = fr["frame"]
            if idx not in frame_set:
                continue
            mount = rotate_camera(ctx["calib"]["cam_to_velo_by_frame"][cam][idx], float(deg))
            ext = velo_to_cam(mount)
            dets = np.array(ctx["dets"][idx].get(cam) or np.zeros((0, 4)))
            if not len(dets):
                continue
            centres = (dets[:, :2] + dets[:, 2:]) / 2
            for obj in fr["objects"]:
                if ctx["speeds"][obj["track_id"]] > ctx["th"]["moving_speed_ms"]:
                    continue
                box = project_box(obj, K, ext, size)
                if box is None:
                    continue
                c = np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])
                if 0 <= c[0] <= size[0] and 0 <= c[1] <= size[1]:
                    errs.append(float(np.linalg.norm(centres - c, axis=1).min()))
        if not errs:
            continue
        med = float(np.median(errs))
        if abs(deg) < 1e-9:
            base_med = med
        if med < best_med:
            best_med, best_deg = med, float(deg)
    return {"corr_deg": round(best_deg, 2), "before_px": round(base_med, 2), "after_px": round(best_med, 2)}


def time_lag_sweep_moving(ctx, cam, sweep_ms=np.linspace(-250, 250, 101)):
    """Quét độ trễ thời gian Δt (ms) trên xe chạy để tối thiểu hóa độ lệch chiếu."""
    size = ctx["calib"]["image_size"]
    K = ctx["calib"]["intrinsic"][cam]
    best_ms, best_med, base_med = 0.0, 1e9, 0.0
    moving_steps = []
    for tid, rows in ctx["tracks"].items():
        if ctx["speeds"][tid] <= ctx["th"]["moving_speed_ms"]:
            continue
        for a, b in zip(rows, rows[1:]):
            dt_f = max(b["t"] - a["t"], 1e-6)
            vx, vy = (b["x"] - a["x"]) / dt_f, (b["y"] - a["y"]) / dt_f
            if math.hypot(vx, vy) <= 30.0:
                moving_steps.append((a, vx, vy))
    for dt_ms in sweep_ms:
        dt = float(dt_ms) / 1000.0
        errs = []
        for a, vx, vy in moving_steps:
            idx = a["frame"]
            ext = velo_to_cam(ctx["calib"]["cam_to_velo_by_frame"][cam][idx])
            dets = np.array(ctx["dets"][idx].get(cam) or np.zeros((0, 4)))
            if not len(dets):
                continue
            centres = (dets[:, :2] + dets[:, 2:]) / 2
            shifted = {**a, "x": a["x"] + vx * dt, "y": a["y"] + vy * dt}
            box = project_box(shifted, K, ext, size)
            if box is None:
                continue
            c = np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])
            if 0 <= c[0] <= size[0] and 0 <= c[1] <= size[1]:
                errs.append(float(np.linalg.norm(centres - c, axis=1).min()))
        if not errs:
            continue
        med = float(np.median(errs))
        if abs(dt_ms) < 1e-9:
            base_med = med
        if med < best_med:
            best_med, best_ms = med, float(dt_ms)
    return {"dt_ms": round(best_ms, 1), "before_px": round(base_med, 2), "after_px": round(best_med, 2)}


def analyze_sequence(seq_dir, th):
    ctx = load_context(seq_dir, th)
    flags = [f for name in th["rules_on"] if name in RULES for f in RULES[name](ctx)]
    mu0, k_val, h_val = th["cusum_mu0_px"], th["cusum_k_px"], th["cusum_h_px"]
    cams_report = {}
    for cam in sorted(ctx["calib"]["intrinsic"]):
        focal = ctx["calib"]["intrinsic"][cam][0][0]
        per_frame = {}
        for r in ctx["residuals"]:
            if r["cam"] == cam:
                per_frame.setdefault(r["frame"], []).append(r["px"])
        frames = sorted(per_frame)
        med_px = [round(float(np.median(per_frame[f])), 2) for f in frames]
        deg_list = [round(math.degrees(math.atan(v / focal)), 2) for v in med_px]
        s_val, cusum_seq, last_zero, alarm = 0.0, [], -1, None
        for f, x in zip(frames, med_px):
            s_val = max(0.0, s_val + (x - mu0 - k_val))
            cusum_seq.append(round(s_val, 1))
            if s_val == 0.0 and alarm is None:
                last_zero = f
            if s_val > h_val and alarm is None:
                alarm = f
        onset = next((f for f, x in zip(frames, med_px) if f > last_zero and x > mu0 + k_val), alarm) if alarm is not None else None
        st = [r["px"] for r in ctx["residuals"] if r["cam"] == cam and not r["moving"]]
        mv = [r["px"] for r in ctx["residuals"] if r["cam"] == cam and r["moving"]]
        spds = np.array([ctx["speeds"][r["track_id"]] for r in ctx["residuals"] if r["cam"] == cam], float)
        pxs = np.array([r["px"] for r in ctx["residuals"] if r["cam"] == cam], float)
        slope, intercept = np.polyfit(spds, pxs, 1) if len(spds) >= 5 else (0.0, 0.0)
        corr = float(np.corrcoef(spds, pxs)[0, 1]) if len(spds) >= 5 and spds.std() > 1e-6 else 0.0

        diag = "SACH"
        calib_fix = None
        sync_fix = None
        if onset is not None and np.median([d for f, d in zip(frames, deg_list) if f >= onset]) > th["calib_deg"]:
            diag = "CALIBRATION (SNS)"
            calib_fix = angle_sweep_static(ctx, cam, range(onset, max(frames) + 1))
        elif slope > th["sync_slope_min"] and corr > 0.35 and (np.median(mv) - np.median(st)) > th["moving_px"]:
            diag = "DONG_BO (SNS/PRC)"
            sync_fix = time_lag_sweep_moving(ctx, cam)

        cams_report[cam] = {
            "frames": frames,
            "med_px": med_px,
            "deg": deg_list,
            "cusum": cusum_seq,
            "onset": onset,
            "static_med": round(float(np.median(st)), 2) if st else 0.0,
            "moving_med": round(float(np.median(mv)), 2) if mv else 0.0,
            "slope": round(float(slope), 3),
            "intercept": round(float(intercept), 2),
            "corr": round(corr, 3),
            "diagnosis": diag,
            "calib_fix": calib_fix,
            "sync_fix": sync_fix,
        }

    # Auto-fix proposals for LBL / MDL faults
    fixes = []
    seen_fixes = set()
    clouds = {fr["frame"]: read_pcd_xyz(Path(seq_dir) / f"lidar/{fr['frame']:06d}.pcd") for fr in ctx["labels"]}
    for f in flags:
        tid = f["track_id"]
        if not tid:
            continue
        rows = ctx["tracks"][tid]
        if f["rule"] == "size_drift" and ("size_drift", tid) not in seen_fixes:
            seen_fixes.add(("size_drift", tid))
            ref_l = round(float(np.median([r["l"] for r in rows[:3]])), 2)
            bad_l = round(float(np.median([r["l"] for r in rows if f["frame_from"] <= r["frame"] <= f["frame_to"]])), 2)
            fixes.append({
                "seq": ctx["seq"], "track_id": tid, "frames": f"{f['frame_from']}-{f['frame_to']}",
                "fault": "size_drift (LBL)", "action": f"Khóa kích thước l={bad_l} m -> {ref_l} m (trung vị 3 frame đầu)",
            })
        elif f["rule"] == "yaw_flip" and ("yaw_flip", tid) not in seen_fixes:
            seen_fixes.add(("yaw_flip", tid))
            fixes.append({
                "seq": ctx["seq"], "track_id": tid, "frames": f"{f['frame_from']}-{f['frame_to']}",
                "fault": "yaw_flip (LBL)", "action": "Cộng/trừ 180 deg cho yaw để khôi phục hướng liên tục với f5 và f10",
            })
        elif f["rule"] == "implied_speed" and ("id_swap", tid) not in seen_fixes:
            seen_fixes.add(("id_swap", tid))
            fixes.append({
                "seq": ctx["seq"], "track_id": tid, "frames": f"{f['frame_to']}-{rows[-1]['frame']}",
                "fault": "id_swap (LBL)", "action": f"Kiểm tra và hoán đổi lại track_id sau bước nhảy {f['value']} tại f{f['frame_from']}->f{f['frame_to']}",
            })
        elif f["rule"] == "size_plausible" and ("size_plausible", tid) not in seen_fixes:
            seen_fixes.add(("size_plausible", tid))
            spans = []
            for r in rows:
                above = clouds[r["frame"]][clouds[r["frame"]][:, 2] > r["z"] - r["h"] / 2 + 0.2]
                rot = euler_xyz(0.0, 0.0, r["yaw"])
                local = (above - [r["x"], r["y"], r["z"]]) @ rot
                half = np.array([r["l"], r["w"], r["h"]]) / 2 + 0.1
                ins = local[(np.abs(local) <= half).all(1)]
                if len(ins) >= 10:
                    spans.append(float(ins[:, 0].max() - ins[:, 0].min()))
            est_l = round(float(np.median(spans)), 2) if spans else 4.5
            fixes.append({
                "seq": ctx["seq"], "track_id": tid, "frames": f"{f['frame_from']}-{f['frame_to']}",
                "fault": "size_plausible (LBL)", "action": f"Thu gọn chiều dài cuboid l={rows[0]['l']:.2f} m -> ~{est_l} m theo phạm vi điểm LiDAR",
            })
        elif f["rule"] == "no_support" and ("no_support", tid) not in seen_fixes:
            seen_fixes.add(("no_support", tid))
            fixes.append({
                "seq": ctx["seq"], "track_id": tid, "frames": f"{f['frame_from']}-{f['frame_to']}",
                "fault": "ghost / no_support (MDL)", "action": "Xóa cuboid ma (0 điểm LiDAR, không khớp detection 2D)",
            })

    # Smart Audit Router: rank candidate views (seq, frame, track_id, cam)
    queue = []
    size = ctx["calib"]["image_size"]

    def best_cam_for_track(tid, fidx):
        fr = ctx["labels"][fidx]
        obj = next((o for o in fr["objects"] if o["track_id"] == tid), None)
        if not obj:
            return "cam01"
        for c in ("cam01", "cam03", "cam05"):
            ext = velo_to_cam(ctx["calib"]["cam_to_velo_by_frame"][c][fidx])
            b = project_box(obj, ctx["calib"]["intrinsic"][c], ext, size)
            if b and 0 <= (b[0] + b[2]) / 2 <= size[0] and 0 <= (b[1] + b[3]) / 2 <= size[1]:
                return c
        return "cam01"

    for cam, info in cams_report.items():
        if info["diagnosis"] == "CALIBRATION (SNS)" and info["onset"] is not None:
            on = info["onset"]
            st_tids = [r["track_id"] for r in ctx["residuals"] if r["cam"] == cam and r["frame"] == on and not r["moving"]]
            mv_tids = [r["track_id"] for r in ctx["residuals"] if r["cam"] == cam and r["frame"] == on and r["moving"]]
            if st_tids:
                queue.append({"priority": 100, "seq": ctx["seq"], "frame": on, "track_id": st_tids[0], "cam": cam,
                              "purpose": f"Xác nhận onset calib f{on} trên xe đỗ"})
            if mv_tids:
                queue.append({"priority": 95, "seq": ctx["seq"], "frame": on, "track_id": mv_tids[0], "cam": cam,
                              "purpose": f"So xe chạy tại f{on} tách calib vs đồng bộ"})
        elif info["diagnosis"] == "DONG_BO (SNS/PRC)":
            # Pick highest-residual moving car and lowest-residual parked car at frame 1
            f_pick = 1
            st_rows = sorted([r for r in ctx["residuals"] if r["cam"] == cam and r["frame"] == f_pick and not r["moving"]], key=lambda r: r["px"])
            mv_rows = sorted([r for r in ctx["residuals"] if r["cam"] == cam and r["frame"] == f_pick and r["moving"]], key=lambda r: -r["px"])
            if mv_rows:
                queue.append({"priority": 98, "seq": ctx["seq"], "frame": f_pick, "track_id": mv_rows[0]["track_id"], "cam": cam,
                              "purpose": f"Xác nhận đồng bộ trên xe chạy lệch mạnh nhất ({mv_rows[0]['px']:.1f} px)"})
            if st_rows:
                queue.append({"priority": 92, "seq": ctx["seq"], "frame": f_pick, "track_id": st_rows[0]["track_id"], "cam": cam,
                              "purpose": f"Đối chiếu xe đỗ cùng frame ({st_rows[0]['px']:.1f} px) tách calib"})
    for fx in fixes:
        f0 = int(fx["frames"].split("-")[0])
        tid = fx["track_id"]
        queue.append({"priority": 90, "seq": ctx["seq"], "frame": f0, "track_id": tid,
                      "cam": best_cam_for_track(tid, f0), "purpose": f"Xác nhận {fx['fault']}"})

    # LiDAR point sparklines per track (min, med, max)
    spark = []
    for tid, rows in sorted(ctx["tracks"].items()):
        pts = []
        for r in rows:
            above = clouds[r["frame"]][clouds[r["frame"]][:, 2] > r["z"] - r["h"] / 2 + 0.2]
            pts.append(points_in_box(above, r))
        spark.append({"track_id": tid, "frames": len(rows), "min_pts": min(pts), "med_pts": int(np.median(pts)), "max_pts": max(pts)})

    return {"seq": ctx["seq"], "flags": flags, "cams": cams_report, "fixes": fixes, "queue": queue, "spark": spark}


def run_stress_test(clean_seq_dir, th):
    """Phép thử ngược (⭐⭐⭐): gieo xoay camera nhân tạo vào bản sao trong bộ nhớ của seq sạch."""
    base_ctx = load_context(clean_seq_dir, th)
    results = []
    test_angles = [0.2, 0.5, 0.6, 0.8, 1.0]
    onset_true = 10
    for deg in test_angles:
        caught_step, caught_cusum, onset_errs, sweep_errs = 0, 0, [], []
        for cam in ("cam01", "cam03", "cam05"):
            # Deep copy calib mounts in memory only (never modifies files on disk)
            calib_copy = json.loads(json.dumps(base_ctx["calib"]))
            for idx in range(onset_true, len(base_ctx["labels"])):
                calib_copy["cam_to_velo_by_frame"][cam][idx] = rotate_camera(
                    calib_copy["cam_to_velo_by_frame"][cam][idx], deg
                ).tolist()
            sim_ctx = {**base_ctx, "calib": calib_copy}
            from fusion_checks_l2 import residuals
            sim_ctx["residuals"] = residuals(sim_ctx)
            fl_step = [f for f in RULES["calib_step"](sim_ctx) if f["cam"] == cam]
            fl_cus = [f for f in RULES["cusum_calib"](sim_ctx) if f["cam"] == cam]
            if fl_step:
                caught_step += 1
            if fl_cus:
                caught_cusum += 1
                onset_errs.append(abs(int(fl_cus[0]["frame_from"]) - onset_true))
            sw = angle_sweep_static(sim_ctx, cam, range(onset_true, len(base_ctx["labels"])))
            sweep_errs.append(abs(abs(sw["corr_deg"]) - deg))
        results.append({
            "planted_deg": deg,
            "calib_step_recall": f"{caught_step}/3",
            "cusum_recall": f"{caught_cusum}/3",
            "onset_mae_frames": round(float(np.mean(onset_errs)), 2) if onset_errs else None,
            "angle_est_mae_deg": round(float(np.mean(sweep_errs)), 3),
        })
    return results


def render_svg_cusum(cam_info):
    w, h, pad = 310, 105, 22
    xs = cam_info["frames"]
    pxs = cam_info["med_px"]
    max_y = max(max(pxs, default=10.0), 12.0) * 1.1
    pts = []
    for i, y in enumerate(pxs):
        x_pos = pad + (w - 2 * pad) * (i / max(len(xs) - 1, 1))
        y_pos = h - pad - (h - 2 * pad) * (y / max_y)
        pts.append(f"{x_pos:.1f},{y_pos:.1f}")
    th_y = h - pad - (h - 2 * pad) * (8.73 / max_y)
    color = "#c83538" if "CALIB" in cam_info["diagnosis"] else ("#d98a1c" if "DONG_BO" in cam_info["diagnosis"] else "#2f8f5b")
    onset_line = ""
    if cam_info["onset"] is not None:
        ox = pad + (w - 2 * pad) * (cam_info["onset"] / max(len(xs) - 1, 1))
        onset_line = f'<line x1="{ox:.1f}" y1="{pad}" x2="{ox:.1f}" y2="{h-pad}" stroke="#c83538" stroke-dasharray="3,2" stroke-width="1.5"/>'
    return (
        f'<svg width="{w}" height="{h}" viewBox="0 0 {w} {h}" xmlns="http://www.w3.org/2000/svg">'
        f'<rect x="{pad}" y="{pad}" width="{w-2*pad}" height="{h-2*pad}" fill="#f8fafc" stroke="#d5deec"/>'
        f'<line x1="{pad}" y1="{th_y:.1f}" x2="{w-pad}" y2="{th_y:.1f}" stroke="#d98a1c" stroke-dasharray="4,3" stroke-width="1"/>'
        f'{onset_line}'
        f'<polyline fill="none" stroke="{color}" stroke-width="2" points="{" ".join(pts)}"/>'
        f'<text x="{pad+3}" y="{th_y-3:.1f}" font-size="9" fill="#b54708">0.5° (8.7px)</text>'
        f'<text x="{pad}" y="{h-5}" font-size="9" fill="#667085">f0</text>'
        f'<text x="{w-pad-16}" y="{h-5}" font-size="9" fill="#667085">f19</text>'
        f'<text x="3" y="{pad+6}" font-size="9" fill="#667085">{max_y:.0f}px</text>'
        f'</svg>'
    )


def build_html(reports, stress, out_html):
    sections = []
    for rep in reports:
        # Traffic light grid
        grid_rows = []
        for cam, info in rep["cams"].items():
            cells = []
            for f, px, deg in zip(info["frames"], info["med_px"], info["deg"]):
                bg = "#d1fae5" if px < 5.0 else ("#fef3c7" if px < 8.73 else "#fee2e2")
                fg = "#065f46" if px < 5.0 else ("#92400e" if px < 8.73 else "#991b1b")
                cells.append(f'<td style="background:{bg};color:{fg};text-align:center;font-size:11px" title="f{f}: {px}px ({deg}°)">{px:.0f}</td>')
            extra = ""
            if info["calib_fix"]:
                cf = info["calib_fix"]
                extra = f' | Bù góc: <b>{cf["corr_deg"]:+.2f}°</b> ({cf["before_px"]}→{cf["after_px"]} px)'
            elif info["sync_fix"]:
                sf = info["sync_fix"]
                extra = f' | Bù trễ: <b>{sf["dt_ms"]:+.0f} ms</b> ({sf["before_px"]}→{sf["after_px"]} px)'
            grid_rows.append(
                f'<tr><td><b>{cam}</b></td><td>{html.escape(info["diagnosis"])}{extra}</td>'
                f'<td class="num">{info["static_med"]}</td><td class="num">{info["moving_med"]}</td>'
                f'<td class="num">{info["slope"]:+.2f}</td>{"".join(cells)}</tr>'
            )
        svgs = "".join(f'<div class="card"><b>{cam}</b> · {info["diagnosis"]}<br>{render_svg_cusum(info)}</div>' for cam, info in rep["cams"].items())
        fix_rows = "".join(
            f'<tr><td>tid {fx["track_id"]}</td><td>f{fx["frames"]}</td><td>{html.escape(fx["fault"])}</td><td>{html.escape(fx["action"])}</td></tr>'
            for fx in rep["fixes"]
        ) or '<tr><td colspan="4" style="color:#2f8f5b">Không có lỗi nhãn 3D (chuỗi sạch).</td></tr>'
        headers_f = "".join(f'<th style="font-size:10px;text-align:center">f{i}</th>' for i in range(20))
        sections.append(f"""
        <section>
          <h2>{rep['seq']} · {len(rep['flags'])} cờ phát hiện</h2>
          <table>
            <thead><tr><th>Cam</th><th>Chẩn đoán &amp; Tự hiệu chỉnh</th><th>Đỗ (px)</th><th>Chạy (px)</th><th>Slope a</th>{headers_f}</tr></thead>
            <tbody>{"".join(grid_rows)}</tbody>
          </table>
          <div class="svg-row">{svgs}</div>
          <h3>Đề xuất sửa nhãn 3D tự động (Khóa kích thước / Chống lật hướng / Unswap / Ghost)</h3>
          <table><thead><tr><th>Track</th><th>Frame</th><th>Họ lỗi</th><th>Hành động đề xuất</th></tr></thead><tbody>{fix_rows}</tbody></table>
        </section>""")

    stress_html = ""
    if stress:
        srows = "".join(
            f'<tr><td class="num">{r["planted_deg"]:.1f}°</td><td class="num">{r["calib_step_recall"]}</td>'
            f'<td class="num">{r["cusum_recall"]}</td><td class="num">{r["onset_mae_frames"] if r["onset_mae_frames"] is not None else "—"}</td>'
            f'<td class="num">{r["angle_est_mae_deg"]:.3f}°</td></tr>'
            for r in stress
        )
        stress_html = f"""
        <section>
          <h2>Phép thử ngược trên bản sao sequence_02 sạch (gieo góc xoay từ frame 10, 3 camera/mức)</h2>
          <table><thead><tr><th>Góc gieo</th><th>calib_step bắt</th><th>CUSUM bắt</th><th>Sai số frame onset (MAE)</th><th>Sai số ước lượng góc (MAE)</th></tr></thead>
          <tbody>{srows}</tbody></table>
        </section>"""

    page = f"""<!doctype html><html lang="vi"><head><meta charset="utf-8">
    <title>CVAT Fusion Audit Studio · Day 27</title>
    <style>
      body{{font:14px/1.5 system-ui,sans-serif;background:#f4f7fc;color:#1f2937;margin:0;padding:20px}}
      header{{background:#1a3355;color:#fff;padding:18px 24px;border-radius:10px;border-bottom:4px solid #c83538;margin-bottom:18px}}
      section{{background:#fff;border:1px solid #d5deec;border-radius:10px;padding:16px 20px;margin-bottom:18px}}
      h2{{margin:0 0 10px;color:#1a3355;font-size:18px}} h3{{margin:14px 0 6px;color:#2e548a;font-size:15px}}
      table{{width:100%;border-collapse:collapse;margin:8px 0;font-size:12.5px}}
      th,td{{border:1px solid #d5deec;padding:5px 7px}} th{{background:#dce6f5;color:#1a3355}}
      .num{{text-align:right;white-space:nowrap}} .svg-row{{display:flex;flex-wrap:wrap;gap:12px;margin-top:10px}}
      .card{{border:1px solid #e5e7eb;border-radius:8px;padding:8px;background:#fff}}
    </style></head><body>
    <header><h1 style="margin:0;font-size:22px">CVAT Fusion Audit Studio · Day 27 (Nhánh C · Điểm cộng)</h1>
    <p style="margin:4px 0 0;opacity:.9">Đèn tín hiệu camera · CUSUM · Bác sĩ xe đỗ/chạy · Tự hiệu chỉnh góc &amp; Δt · Sửa nhãn tự động · Phép thử ngược (Chỉ số liệu, không chứa ảnh dữ liệu)</p></header>
    {"".join(sections)}{stress_html}</body></html>"""
    out_html.write_text(page, encoding="utf-8")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", type=Path, default=ROOT / "data")
    ap.add_argument("--thresholds", type=Path, default=ROOT / "ket-qua/thresholds.yaml")
    ap.add_argument("--out", type=Path, default=ROOT / "ket-qua/tinh-nang")
    ap.add_argument("--stress-test", action="store_true", help="Chạy phép thử ngược trên sequence_02 sạch")
    args = ap.parse_args()
    th = {**DEFAULTS, **(yaml.safe_load(args.thresholds.read_text(encoding="utf-8")) or {})}
    args.out.mkdir(parents=True, exist_ok=True)

    seqs = [args.data / f"sequence_0{i}" for i in range(1, 5) if (args.data / f"sequence_0{i}").is_dir()]
    reports, all_queue, all_fixes = [], [], []
    for sd in seqs:
        rep = analyze_sequence(sd, th)
        reports.append(rep)
        all_queue.extend(rep["queue"])
        all_fixes.extend(rep["fixes"])
        print(f"[{rep['seq']}] flags={len(rep['flags'])} fixes={len(rep['fixes'])} router_views={len(rep['queue'])}")
        for cam, info in rep["cams"].items():
            if info["diagnosis"] != "SACH":
                print(f"   -> {cam}: {info['diagnosis']} | calib_fix={info['calib_fix']} | sync_fix={info['sync_fix']}")

    all_queue.sort(key=lambda r: (-r["priority"], r["seq"], r["frame"]))
    q_path = args.out / "audit_queue.csv"
    with q_path.open("w", newline="", encoding="utf-8") as handle:
        w = csv.DictWriter(handle, fieldnames=["priority", "seq", "frame", "track_id", "cam", "purpose"])
        w.writeheader()
        w.writerows(all_queue)

    fix_path = args.out / "auto_fix_suggestions.json"
    stress = run_stress_test(args.data / "sequence_02", th) if args.stress_test and (args.data / "sequence_02").is_dir() else []
    summary = {
        "sequences": [r["seq"] for r in reports],
        "total_flags": sum(len(r["flags"]) for r in reports),
        "router_recommended_views": len(all_queue),
        "auto_fixes": all_fixes,
        "camera_diagnostics": {r["seq"]: {c: {k: v for k, v in info.items() if k not in ("frames", "med_px", "deg", "cusum")}
                                          for c, info in r["cams"].items()} for r in reports},
        "stress_test": stress,
    }
    fix_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    html_path = args.out / "audit_dashboard.html"
    build_html(reports, stress, html_path)
    if stress:
        print("\n[STRESS TEST on sequence_02]")
        for r in stress:
            print(f"  planted={r['planted_deg']:.1f}deg | calib_step={r['calib_step_recall']} | cusum={r['cusum_recall']} | onset_MAE={r['onset_mae_frames']} | angle_MAE={r['angle_est_mae_deg']:.3f}deg")
    print(f"\nOutputs -> {html_path}, {q_path}, {fix_path}")


if __name__ == "__main__":
    main()
