# Báo cáo tổng hợp · Day 27 (Thực hiện cá nhân · Nhánh C)

## 1. Thông tin thực hiện

- Mã thực hiện: `2A202603221-HaKhanh` (Hà Khánh · MSSV `2A202603221`, thực hiện cá nhân toàn bộ T1–T6)
- Lớp / Level: `K5-L23` (Level 2–3)
- Nhánh thực hiện: **C (Giỏi)** — hoàn tất đầy đủ 6 luật có sẵn + 6 luật mở rộng tự viết trong `scripts/fusion_checks_l2.py` (`cusum_calib`, `sync_regression`, `lidar_extent`, `iou_2d_3d`, `accel_jump`, `ground_float`), kèm phân tích CUSUM, hồi quy theo vận tốc, ước lượng độ trễ `Δt` và phần điểm cộng Xưởng tính năng CVAT.
- Thông tin cá nhân và ghi nhận T1: xem [TEAM.md](../../TEAM.md)

## 2. Tóm tắt ngưỡng và kết quả kiểm định

- **Bảng ngưỡng đã khóa (`lock-d27`):** xem `ket-qua/thresholds.yaml` (giữ nguyên tiêu chí lô `calib_deg: 0.5`; đủ 6 ngưỡng chính và 8 ngưỡng Nhánh B/C đều có `# lý do:` rút trực tiếp từ phân bố `track_health_01..04.csv` trên 41 track).
- **Tinh chỉnh trên sequence sạch (`sequence_02`):** kiểm thử độ nhạy loại bỏ toàn bộ cờ giả tiền tinh chỉnh — nâng `moving_px: 6.0` và giữ `calib_min_frames: 3` (loại `2` cờ giả đơn frame ở `seq02 cam03/cam05` f1 với gap `4.48` và `4.32 px`), đặt `a_max_car_ms2: 40.0` (loại `35` cờ nhiễu ở ngưỡng `10 m/s²` trên xe sạch đạt `15–20.1 m/s²`), dùng trung vị liên camera cho `iou_2d_3d` (loại `7` cờ gán nhầm lỗi đơn camera sang nhãn track).
- **Kết quả trên `sequence_01`–`sequence_04`:** xem chi tiết tại `ket-qua/check_report.md`:
  - Tổng cờ sau tinh chỉnh: **`16/16`** đúng (Precision `16/16` trên 12 luật; `0` cờ sai trên `sequence_02` sạch).
  - Ước lượng Recall (Nhánh C): **`7/7`** lỗi vật lý độc lập đã xác nhận trên `sequence_01`–`sequence_04`.
  - Tách **Calibration vs Đồng bộ** bằng số liệu xe đỗ / xe chạy + CUSUM + hồi quy:
    - `sequence_01 / cam03` (f8–19): xe đỗ lệch `18.8 px`, xe chạy lệch `20.4 px`, CUSUM bắt đúng `onset = f8` (`S_max = 164.4 px`), hồi quy `a = -0.127 px/(m/s) ≈ 0` với `b = 13.21 px`, quét góc `rotate_camera()` thu hồi **`-0.91°`** (khớp ma trận `+0.90°`, hạ sai số về `2.16 px`) → **Calibration (`SNS`)**.
    - `sequence_03 / cam05` (f0–19): xe đỗ khớp `2.08 px`, xe chạy lệch `9.59 px` (`moving-static = 9.7 px` f0–9, `tid 10` lệch `71.1 px`), hồi quy `a = +1.981 px/(m/s)` (`b = 1.28 px`), hồi quy vận tốc ảnh (inliers `n = 50/59`) cho **`Δt = +218.8 ± 15.9 ms` (`r = 0.969`)** và quét 3D cho **`+206.0 ms`** (hạ sai số xe chạy về `2.15 px`) → **Đồng bộ (`SNS`/`PRC`)**.
- **Quỹ lượt mở ảnh đã dùng:** `22 / 30` lượt (phân bổ `seq01: 6`, `seq02: 3`, `seq03: 8`, `seq04: 5`; tối đa `2` lượt/track ≤ 3, `8` lượt/sequence ≤ 10; để dành **`8 / 30`** lượt cho `sequence_05`; chi tiết trong `ket-qua/audit_log.csv`).
- **Đóng gói CVAT:** xuất sẵn 4 gói task 3D (`seq01.zip`–`seq04.zip`, mỗi gói 20 frame × 3 camera kèm sidecar `.jpg.json`) ra ngoài repo tại `../d27-cvat/` bằng `scripts/build_cvat_task.py` (không nâng cấp server CVAT `v2.74.1` hiện có).

## 3. Kết quả sequence kiểm tra (sequence 05)

Gói `day27_holdout_seq05.zip` chưa có trong bộ dữ liệu `day27_practice` hiện tại. Theo đúng quy định `CHECKPOINTS.md` và `RULES.md`:

- Đã khởi tạo sẵn `ket-qua/flags_holdout.csv` đúng chuẩn cột, **không** chỉnh sửa ngưỡng sau mốc khóa `lock-d27`.
- Trong `ket-qua/qc6.csv` và `ket-qua/decision.md`, cả 3 camera của `sequence_05` được ghi nhận trung thực là `sync_signature=chua_kiem`, `main_root_cause=chua_kiem`, verdict **Hold**, nêu rõ điều kiện chạy đúng 1 lần `fusion_checks_l2.py` bằng `ket-qua/thresholds.yaml` đã khóa và kiểm chứng bằng quỹ `8 / 30` lượt còn lại ngay khi nhận gói hold-out.

## 4. Quyết định bàn giao và điều kiện

Tổng hợp quyết định theo đơn vị nhỏ nhất (chi tiết trong `ket-qua/qc6.csv` và `ket-qua/decision.md`):

- **Release ngay:** toàn bộ `sequence_02` (`cam01`, `cam03`, `cam05`, 10 track); `sequence_04 / cam03`; các cảm biến sạch (`seq01 cam01/cam05` + `cam03` f0–7; `seq03 cam01/cam03`; `seq04 cam01/cam05`) cùng các track sạch không gắn cờ sau khi tách phần lỗi.
- **Rework cảm biến (`SNS` / `PRC`):** `sequence_01 / cam03` từ frame `8–19` (hiệu chuẩn lại góc xoay `-0.91°` để `< 0.5°`); `sequence_03 / cam05` toàn chuỗi `0–19` (đồng bộ lại độ trễ `~206 ms` để `moving-static < 6.0 px` và `a < 0.5 px/(m/s)`).
- **Rework nhãn 3D (`LBL` / `MDL`):** `seq01 track 3` f10–19 (`l: 5.44 → 4.35 m`, `LBL`); `seq03 track 2` f6–9 (xoay `yaw ±180°`, `LBL`); `seq03 track 4 ↔ 6` f12–19 (tráo lại ID, `LBL`); `seq04 track 5` f0–19 (`l: 9.50 → ~4.77 m`, `LBL`); `seq04 track 90` f4–11 (xóa box ma 0 điểm LiDAR, `MDL`/`LBL`).
- **Hold (`chua_kiem`):** toàn bộ `sequence_05` chờ nhận gói hold-out sau tag `lock-d27`.

## 5. Tổng hợp đóng góp và phần nâng cao

- Báo cáo cá nhân và 3 câu Exit ticket: xem `report/team/2A202603221_HaKhanh.md`.
- Phần cộng điểm Xưởng tính năng CVAT (+10): xem `ket-qua/cvat_features.md` và mã chạy lại trong 1 dòng lệnh tại `ket-qua/tinh-nang/fusion_audit_studio.py` (kèm dashboard HTML tĩnh `audit_dashboard.html`, hàng đợi kiểm duyệt `audit_queue.csv` và kết quả phép thử ngược `auto_fix_suggestions.json`).
- **Ghi chú sử dụng AI (`RULES.md` mục 10):** Chỉ áp dụng trên mã nguồn và số liệu JSON/PCD/CSV (tuyệt đối không đưa ảnh dữ liệu vào AI); toàn bộ con số và ngưỡng đều được kiểm chứng lại bằng chạy script cục bộ trên `data/sequence_01..04`.
