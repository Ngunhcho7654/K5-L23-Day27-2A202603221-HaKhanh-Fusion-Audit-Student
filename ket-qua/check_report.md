# Bảng đúng/sai của bộ kiểm tra · Day 27 (Nhánh C)

## 1. Bảng Precision theo từng luật (trên `sequence_01`–`sequence_04`, sau khi chốt ngưỡng `lock-d27`)

Ghi chú: 6 luật đầu là luật có sẵn của `scripts/fusion_checks_l2.py` (trong đó `size_drift` xuất cả cờ `size_drift` và `yaw_flip`); 6 luật sau là luật mở rộng Nhánh B/C viết thêm theo `rule_template()`. Mọi cờ báo ra đều được kiểm chứng 100% trong `ket-qua/audit_log.csv` (tổng 22/30 lượt, để dành 8 lượt cho `sequence_05`).

| Luật | Nhóm | Sequence | Cờ báo | Đã xem | Đúng | Sai | Precision (đúng/đã xem) | Ghi chú |
| --- | --- | --- | ---: | ---: | ---: | ---: | --- | --- |
| `calib_step` | Có sẵn | `sequence_01` | 1 | 1 | 1 | 0 | `1/1` | `cam03`, f8–19 (`1.10 deg` ≈ `19.2 px`, góc xoay thực `+0.90°`); xác nhận bằng 4 lượt (f7, f8 xe đỗ/chạy, f12) |
| `moving_only` | Có sẵn | `sequence_03` | 1 | 1 | 1 | 0 | `1/1` | `cam05`, f0–9 (`moving-static 9.7 px`, đỉnh `13.8 px`); xác nhận bằng 4 lượt (xe đỗ vs 3 xe chạy) |
| `size_plausible` | Có sẵn | `sequence_04` | 1 | 1 | 1 | 0 | `1/1` | `track 5`, f0–19 (`l=9.50 m` vượt `[3.0, 6.0]`); cụm LiDAR thật dài `4.77 m` |
| `size_drift` | Có sẵn | `sequence_01` | 1 | 1 | 1 | 0 | `1/1` | `track 3`, f10–19 (`l`: `4.35 → 5.44 m`, `+25%`, `size_cv = 0.1111`) |
| `yaw_flip` | Có sẵn | `sequence_03` | 1 | 1 | 1 | 0 | `1/1` | `track 2`, f6–9 (nhảy `180.0°` tại f5→6 và lật lại tại f9→10) |
| `implied_speed` | Có sẵn | `sequence_03` | 2 | 2 | 2 | 0 | `2/2` | `track 4` và `track 6` tại f11→12 (`84.5` & `84.4 m/s`, tráo ID hai xe đỗ cách `8.45 m`) |
| `no_support` | Có sẵn | `sequence_04` | 1 | 1 | 1 | 0 | `1/1` | `track 90`, f4–11 (`0` điểm LiDAR cả 8 frame; box ma không có detection 2D khớp) |
| `cusum_calib` | Nhánh C | `sequence_01` | 1 | 1 | 1 | 0 | `1/1` | `cam03`, phát hiện điểm đổi chính xác `onset = f8`, `S_max = 164.4 px` (`0` báo giả trên 11 camera còn lại) |
| `sync_regression` | Nhánh C | `sequence_03` | 1 | 1 | 1 | 0 | `1/1` | `cam05`, f0–19 (`a = +1.98 px/(m/s)`, `r = 0.49`, ước lượng `Δt = +194 ms` / sweep `+206 ms`), bắt đủ cả đoạn xa f10–19 |
| `lidar_extent` | Nhánh B/C | `sequence_01`, `04` | 2 | 2 | 2 | 0 | `2/2` | `seq01 tid 3` f10–19 (`fill = 0.80`) và `seq04 tid 5` f0–19 (`fill = 0.50`); track sạch luôn `≥ 0.999` |
| `iou_2d_3d` | Nhánh B/C | `sequence_04` | 2 | 2 | 2 | 0 | `2/2` | Trung vị IoU liên camera: `seq04 tid 5` (`0.63`) và ghost `tid 90` (`0.04`); không báo nhầm lỗi đơn camera |
| `accel_jump` | Nhánh B/C | `sequence_03` | 2 | 2 | 2 | 0 | `2/2` | `tid 4` (`838 m/s²`) và `tid 6` (`841 m/s²`) tại f11→12; track sạch tối đa `20.1 m/s²` |
| `ground_float` | Nhánh B/C | *(không phát sinh)* | 0 | 0 | 0 | 0 | `0/0` | Mọi track seq 01–04 có `|Δz_bottom| ≤ 0.11 m < 0.30 m`; giữ bật để phòng lỗi lơ lửng ở `sequence_05` |
| **Tổng (sau tinh chỉnh)** | **12 luật** | **seq 01–04** | **16** | **16** | **16** | **0** | **`16/16`** | Bắt `7/7` lỗi vật lý độc lập; `0` cờ sai trên `sequence_02` sạch |

---

## 2. Sequence sạch (`sequence_02`) và lịch sử tinh chỉnh ngưỡng (loại cờ sai tiền tinh chỉnh)

`sequence_02` có **0 cờ** ở cả 12 luật. Để bảo đảm ngưỡng không quá lỏng (bỏ sót lỗi) cũng không quá chặt (sinh cờ giả), chúng tôi chạy thử kiểm tra độ nhạy (ablation) trên `sequence_02` và kiểm chứng 3 lượt mẫu tại `cam03` f1 và `cam05` f1 (nơi chênh lệch `moving - static` đạt đỉnh thoáng `4.48 px` và `4.32 px`):

| Thử nghiệm trước khi khóa | Cờ sai phát sinh (FP) | Ví dụ cụ thể (số liệu) | Điều chỉnh đã áp dụng vào `thresholds.yaml` |
| --- | ---: | --- | --- |
| `moving_px = 4.0`, `calib_min_frames = 1` | `2` cờ sai trên `seq02` sạch | `seq02 cam03` f1 (`gap = 4.48 px`, `tid 7` lệch `8.1 px` đơn frame, `IoU = 0.91`) và `cam05` f1 (`4.32 px`) | Nâng `moving_px: 6.0` và giữ `calib_min_frames: 3` → loại `2/2` cờ giả trên `seq02`, vẫn bắt gọn `seq03 cam05` (`gap = 9.7 px`, đỉnh `13.8 px`). |
| `a_max_car_ms2 = 10.0` (theo ví dụ tài liệu) | `35` cờ sai trên 4 sequence (`9` cờ trên `seq02` sạch) | `seq02 tid 7` f9→10 (`15 m/s²`), `seq03 tid 8` f4→5 (`20.1 m/s²`) do nhiễu tâm `~0.05 m` ở tần số `10 Hz` | Nâng `a_max_car_ms2: 40.0` (gấp 2 lần trần nhiễu `20.1 m/s²`, thấp hơn 20 lần đỉnh ID swap `838 m/s²`) → `0` cờ sai, precision `2/2`. |
| `size_cv = 0.01` | `2` cờ sai nguyên nhân trên `seq03` | `seq03 tid 4` & `tid 6` f12–19 bị gắn `size_drift` (`1%`) dù thực chất là tráo ID (`size_cv = 0.021`), không phải trôi kích thước | Giữ `size_cv: 0.05` (`2*size_cv = 10%`) → tách bạch hoàn toàn `size_drift` (`seq01 tid 3`, `+25%`) khỏi ID swap (`implied_speed`). |
| `iou_2d_3d` đơn camera (`min_iou < 0.70`) | `7` cờ gán nhầm nhãn track | `seq01 cam03` báo `5` track (`tid 4,5,6,7,9`, vd. `tid 7` `IoU = 0.55`) và `seq03 cam05` báo `2` track (`tid 8,10`) dù lỗi thuộc camera (`SNS`), không phải cuboid (`LBL`) | Chuyển `iou_2d_3d` sang **trung vị liên camera** (≥ 2 camera nhìn thấy) → loại toàn bộ `7` cờ gán nhầm, precision nâng từ `4/11` lên `2/2`. |

**Kết luận về `sequence_02`:** 3 lượt kiểm mẫu (`tid 2` & `tid 7` trên `cam03` f1, `tid 8` trên `cam05` f1) xác nhận IoU đạt `0.91–0.96`, mọi track có `336–618` điểm LiDAR, `size_cv = 0.0`, `max_yaw_jump = 0.0°`, độ lệch toàn camera `≤ 0.24°` (`4.1 px`). Vì vậy 0 cờ ở `sequence_02` phản ánh đúng dữ liệu sạch, không phải do ngưỡng lỏng.

---

## 3. Phân biệt Calibration và Đồng bộ thời gian (Nhánh B & Nhánh C)

### Tóm tắt đối chiếu trực tiếp
- **Calibration (`SNS`) — `sequence_01 / cam03`, frame 8–19:** xe đỗ `track 2` lệch `15.8 px` (`dx = -15.7 px`, `track 4` lệch `16.4 px`, trung vị xe đỗ f8–19 = `18.8 px`), xe chạy `track 7` lệch `23.6 px` (`dx = -23.6 px`, trung vị xe chạy f8–19 = `20.4 px`) trên `cam03` frame `8–19`. Cả xe đỗ và xe chạy đều dịch sang trái như nhau (`a = -0.127 px/(m/s) ≈ 0`, hệ số chặn `b = 13.21 px`); quét góc `rotate_camera()` thu hồi góc xoay **`-0.91°`** (trùng khớp ma trận `calib_log.json` xoay **`+0.90°`** từ frame 8), đưa sai số xe đỗ từ `18.8 px` về **`2.16 px`**.
- **Đồng bộ thời gian (`SNS` / `PRC`) — `sequence_03 / cam05`, frame 0–19 (rõ nhất 0–9):** xe đỗ `track 3` lệch `1.9 px` (trung vị xe đỗ toàn chuỗi = `2.08 px`), nhưng xe chạy `track 7` lệch `13.6–17.4 px` (`11.52 m/s`), `track 10` lệch `71.1 px` (`12.88 m/s`, ở gần camera f1), `track 8` lệch `47.9 px` (f10), trung vị xe chạy = `9.59 px` trên `cam05` frame `0–19`. Hồi quy theo tốc độ cho hệ số dốc **`a = +1.981 px/(m/s)`** (`r = 0.494`, hệ số chặn `b = 1.28 px ≈ 0`); hồi quy theo vận tốc ảnh (inliers, `n = 50/59`) cho **`Δt = +218.8 ± 15.9 ms` (`r = 0.969`, hệ số chặn `-0.56 px`)**, khớp quét dịch thời gian 3D **`Δt = +206.0 ms`** (≈ 2 frame ở 10 Hz) làm giảm sai số xe chạy từ `9.59 px` xuống **`2.15 px`**.

### Bảng tổng hợp 12 cặp `Sequence × Camera` (Nhánh B: xe đỗ/xe chạy + Nhánh C: CUSUM & hồi quy)

| Sequence | Camera | Xe đỗ trung vị (px) | Xe chạy trung vị (px) | Gap `moving-static` trung vị (px) | CUSUM `S_max` (px) | Điểm đổi CUSUM | Hồi quy `px = a·v + b`: `a` (px/(m/s)) | `b` (px) | `r` | Ước lượng `Δt` (ms) | Chẩn đoán |
| --- | --- | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: | ---: | --- |
| `sequence_01` | `cam01` | 2.41 | 2.01 | -0.42 | 0.0 | — | -0.005 | 2.82 | -0.012 | ~0 | Sạch |
| `sequence_01` | `cam03` | **15.84** *(f8–19: 18.8)* | **13.28** *(f8–19: 20.4)* | +1.45 | **164.4** | **f8** *(f8–19)* | -0.127 | **13.21** | -0.073 | ~0 *(góc `+0.90°`)* | **Calibration (`SNS`)** |
| `sequence_01` | `cam05` | 2.44 | 2.15 | -0.61 | 0.0 | — | +0.003 | 2.71 | +0.010 | ~0 | Sạch |
| `sequence_02` | `cam01` | 1.70 | 2.31 | +0.68 | 0.0 | — | +0.061 | 2.10 | +0.180 | ~0 | Sạch |
| `sequence_02` | `cam03` | 1.60 | 3.06 | +0.60 | 0.0 | — | +0.111 | 2.06 | +0.251 | ~0 | Sạch |
| `sequence_02` | `cam05` | 2.07 | 2.50 | +0.23 | 0.0 | — | +0.032 | 2.50 | +0.099 | ~0 | Sạch |
| `sequence_03` | `cam01` | 2.19 | 1.71 | -0.62 | 0.0 | — | -0.041 | 2.81 | -0.092 | +7 | Sạch |
| `sequence_03` | `cam03` | 2.05 | 2.23 | +0.03 | 0.0 | — | +0.042 | 2.16 | +0.138 | +4 | Sạch |
| `sequence_03` | `cam05` | **2.08** | **9.59** *(f0–9: 12.5)* | **+6.05** *(f0–9: +9.7)* | 1.1 | — | **+1.981** | 1.28 | **+0.494** | **+206 ms** *(r=0.969)* | **Đồng bộ (`SNS`/`PRC`)** |
| `sequence_04` | `cam01` | 2.58 | 2.09 | -0.32 | 0.0 | — | -0.084 | 4.10 | -0.132 | ~0 | Sạch *(tid 5 kéo nền)* |
| `sequence_04` | `cam03` | 1.79 | 2.92 | +1.09 | 0.0 | — | +0.089 | 2.34 | +0.192 | ~0 | Sạch |
| `sequence_04` | `cam05` | 3.08 | 2.31 | -0.95 | 0.0 | — | -0.115 | 4.03 | -0.267 | ~0 | Sạch *(tid 5 kéo nền)* |

*(Tham số CUSUM hiệu chuẩn từ `sequence_02` sạch, `n = 60` cặp frame×camera: `μ0 = 2.27 px`, `σ0 = 0.75 px`, `k = 3.2 px`, `h = 12.0 px`. Lưu ý `sequence_03 cam05` có `CUSUM S_max = 1.1 px` do xe đỗ vẫn khớp ~2 px kéo trung vị toàn cảnh xuống thấp — điều này giúp CUSUM tách cực sạch lỗi calibration khỏi lỗi đồng bộ!)*

---

## 4. Ước lượng Recall (Nhánh C) và Kiểm chứng AI

- **Nhánh C — Recall:** `recall = 7 / 7` (mẫu số = **7 lỗi vật lý độc lập** đã xác nhận trên `sequence_01`–`sequence_04`: ① `seq01 cam03` calib f8–19, ② `seq01 tid 3` size drift f10–19, ③ `seq03 cam05` time-sync f0–19, ④ `seq03 tid 2` yaw flip f6–9, ⑤ `seq03 tid 4↔6` ID swap f11→12, ⑥ `seq04 tid 5` over-length `9.50 m` f0–19, ⑦ `seq04 tid 90` ghost cuboid f4–11). Đây là **ước lượng** trên tập lỗi phát hiện qua kiểm định và rà soát phân bố toàn bộ 41 track vì không có nhãn chuẩn.
- **Kiểm chứng AI (`RULES.md` mục 10):** Trợ lý AI chỉ xử lý mã nguồn và số liệu JSON/PCD/CSV, **tuyệt đối không đưa ảnh camera vào AI**. Toàn bộ con số (ngưỡng, CUSUM, hệ số hồi quy, góc xoay `-0.91°`, độ trễ `+206 ms`, số điểm LiDAR, IoU 2D–3D) được tái chạy kiểm tra trực tiếp bằng script Python (`scripts/fusion_checks_l2.py` và `ket-qua/tinh-nang/fusion_audit_studio.py`) trên dữ liệu local `data/sequence_01..04`.
