# Xưởng tính năng CVAT · 2A202603221-HaKhanh (Cá nhân · Nhánh C)

Chỉ ghi số tổng hợp và cấu trúc kỹ thuật. Không dán ảnh, ảnh chụp màn hình CVAT hay nhãn gốc.

## Nhật ký chỗ đau khi dùng CVAT

| # | Đang làm gì | Tốn bao nhiêu (click / giây / frame phải lướt) | Mong CVAT làm gì | Bản trả phí có chưa? |
| --- | --- | --- | --- | --- |
| 1 | Tìm frame bắt đầu lệch calibration trên `sequence_01 / cam03` và tách khỏi lỗi đồng bộ `sequence_03 / cam05` | Phải lướt lần lượt `20` frame × `3` camera (`60` khung/sequence, `240` khung cho 4 sequence) và tự đối chiếu xe đỗ vs xe chạy bằng mắt (~15–20 phút) | Hiện thanh "Đèn tín hiệu camera" (xanh/vàng/đỏ theo ngưỡng `0.5°`), đánh dấu thẳng frame onset CUSUM (`f8`) và tự in độ lệch trung vị xe đỗ vs xe chạy ngay trên thanh timeline | không (bản trả phí có Reports/Analytics tổng quan nhưng chưa có kiểm chéo calibration/sync 3D) |
| 2 | Kiểm chứng cuboid 3D bị trôi kích thước (`seq01 tid 3`), lật yaw (`seq03 tid 2`), tráo ID (`seq03 tid 4↔6`), hộp dài bất thường (`seq04 tid 5`) và hộp ma (`seq04 tid 90`) | Phải chọn từng track trong 41 track, đối chiếu thông số L/W/H, yaw, vị trí qua `20` frame (tối thiểu `12–16` click/track để bật qua lại các frame nghi ngờ) | Tự khóa kích thước vật cứng theo trung vị track, cảnh báo tức thời khi yaw nhảy `180°`, gia tốc phi lý hoặc `0` điểm LiDAR, kèm nút "Áp dụng đề xuất sửa" 1 click | không (trang so sánh CVAT không có kiểm tra vật lý 3D hay LiDAR point-support check) |
| 3 | Phân bổ ngân sách mắt người (`30` lượt tổng, `≤ 3` lượt/track, `≤ 10` lượt/seq) khi dùng CVAT local bản cũ (`v2.74.1` chưa có cuboid projection) | Đóng gói zip riêng (`build_cvat_task.py`), sau đó phải tự đối chiếu `flags_01..04.csv` với danh sách track để chọn đúng `(frame, track_id, cam)` cho `22` lượt kiểm chứng | Tự xếp hạng danh sách ứng viên cần mở theo mức nghiêm trọng + khả năng tách giả thuyết (`audit_queue.csv`) và cho phép nhảy thẳng tới đúng `(frame, camera, track)` chỉ với 1 click | một phần (Immediate Job Feedback / Automatic QA chỉ có ở bản Enterprise và chủ yếu hỗ trợ 2D, chưa hỗ trợ 3D point cloud) |

---

## Thẻ 1 · Đèn tín hiệu Camera + Bác sĩ Calibration / Đồng bộ (CUSUM & Tự hiệu chỉnh góc / Δt)

| Mục | Nội dung |
| --- | --- |
| Nguồn | Lỗi nhãn/cảm biến + chỗ đau số `1` trong nhật ký |
| Lỗi thật hoặc chỗ đau hôm nay | `sequence_01 · cam03 · f8–19` (xe đỗ lệch `18.8 px`, xe chạy `20.4 px`, góc xoay `+0.90°`, `calib_step = 1.10°`) và `sequence_03 · cam05 · f0–19` (xe đỗ khớp `2.08 px`, xe chạy lệch `9.59 px`, `tid 10` lệch `71.1 px`, trễ `Δt = +206 ms`); phải lướt `240` khung frame×camera nếu không có bản đồ nhiệt |
| Họ lỗi | calibration (`SNS`) / đồng bộ thời gian (`SNS`/`PRC`) |
| Người gán nhãn đang khổ ở đâu | Khi hộp chiếu lệch trên ảnh camera, người gán nhãn dễ sửa nhầm cuboid 3D (đang ôm khít LiDAR) thay vì báo lỗi cảm biến, và mất nhiều lượt mở ảnh để tìm đúng frame bắt đầu lệch. |
| Hành vi mong muốn trong CVAT | Khi nạp task 3D kèm calibration, CVAT hiển thị dải **Đèn tín hiệu camera** (frame × camera tô xanh `<5 px` / vàng `5–8.7 px` / đỏ `≥8.7 px`), đánh dấu điểm đổi CUSUM (`onset = f8`), tự phân tách **Calibration** (gợi ý góc bù `-0.90°`) hay **Đồng bộ** (gợi ý độ trễ `+205 ms`) để đội QC khóa đúng camera và đúng đoạn frame ngay lập tức. |
| CVAT hiện có | Từ `v2.84.0` CVAT đã chiếu được cuboid 3D lên ảnh ngữ cảnh nhờ sidecar `cvat-image-meta` (`v2.74.1` đang cài cục bộ thậm chí chưa có chiếu cuboid). |
| Còn thiếu | Chưa có kiểm chéo độ lệch hình chiếu theo chuỗi thời gian, chưa phân biệt lệch calibration vs lệch đồng bộ, chưa hỗ trợ gán nhãn/kiểm định đa camera theo calibration ([cvat#11396](https://github.com/cvat-ai/cvat/issues/11396), [cvat#5227](https://github.com/cvat-ai/cvat/issues/5227)). |
| Tier | ⭐⭐⭐ (ghép ⭐ Đèn tín hiệu + ⭐⭐ Bác sĩ xe đỗ/chạy + ⭐⭐⭐ Tự hiệu chỉnh góc & Ước lượng độ trễ) |

## Thẻ 2 · Bộ kiểm tra Vật lý & Sửa nhãn 3D 1-Click (Khóa kích thước · Chống lật hướng · Máy dò bóng ma · LiDAR Fill)

| Mục | Nội dung |
| --- | --- |
| Nguồn | Lỗi nhãn + chỗ đau số `2` trong nhật ký |
| Lỗi thật hoặc chỗ đau hôm nay | `seq01 · tid 3 · f10–19` (`l: 4.35 → 5.44 m`, `size_cv = 0.1111`, `fill = 0.80`); `seq03 · tid 2 · f6–9` (`yaw` nhảy `180.0°`); `seq03 · tid 4 ↔ 6 · f11→12` (nhảy `84.5 m/s`, gia tốc `838–841 m/s²`); `seq04 · tid 5 · f0–19` (`l = 9.50 m` trong khi LiDAR dài `4.77 m`, `fill = 0.50`); `seq04 · tid 90 · f4–11` (`0` điểm LiDAR, `IoU = 0.04`) |
| Họ lỗi | size drift (`LBL`), yaw lật (`LBL`), ID swap (`LBL`), kích thước bất thường (`LBL`), ghost (`MDL`/`LBL`) |
| Người gán nhãn đang khổ ở đâu | CVAT cho phép kéo dài cuboid vượt xa đám mây điểm, xoay ngược `180°` ở giữa track, tráo ID hai xe cách `8.45 m` hoặc để sót hộp rỗng `0` điểm mà không hề phát cảnh báo vật lý nào. |
| Hành vi mong muốn trong CVAT | Khi người gán nhãn hoàn tất một track 3D, CVAT chạy tức thời kiểm tra vật lý (khóa L/W/H vật cứng, phát hiện yaw lật `180°`, gia tốc `> 40 m/s²`, tỉ lệ phủ LiDAR `< 0.85` và đếm điểm `< 10`) rồi gợi ý bản vá cụ thể (vd. `l: 5.44 → 4.35 m`, `yaw ± 180°`, xóa hộp `0` điểm) để áp dụng trong 1 click. |
| CVAT hiện có | Nội suy tuyến tính cuboid giữa các keyframe và hiển thị thuộc tính cơ bản của track. |
| Còn thiếu | Chưa có ràng buộc vật cứng (rigid-body dimension lock), chưa đếm số điểm LiDAR trong hộp và chưa có kiểm tra đồng thuận 2D–3D ([cvat#6417](https://github.com/cvat-ai/cvat/issues/6417)); ngay cả bản CVAT trả phí cũng không nhắc tới bộ kiểm tra quy luật vật lý 3D. |
| Tier | ⭐⭐ (ghép ⭐ Khóa kích thước + ⭐ Chống lật hướng + ⭐⭐ Máy dò bóng ma + ⭐⭐ Kiểm tra vật lý) |

## Thẻ 3 · Bộ định tuyến lượt mở ảnh tối ưu & Phép thử ngược (Audit Router + Reverse Calibration Stress Test)

| Mục | Nội dung |
| --- | --- |
| Nguồn | Chỗ đau số `3` trong nhật ký + nhu cầu tự kiểm chứng bộ auto-QC khi không có nhãn chuẩn |
| Lỗi thật hoặc chỗ đau hôm nay | Không có nhãn chuẩn để đo độ tin cậy bộ kiểm tra, đồng thời quỹ kiểm chứng bằng mắt giới hạn cứng `30` lượt (`≤ 3`/track, `≤ 10`/seq); cách kiểm duyệt thủ công trên `seq 01–04` tốn `22` lượt mở ảnh |
| Họ lỗi | thao tác CVAT / tiết kiệm mắt người / tự kiểm định độ nhạy bộ kiểm tra |
| Người gán nhãn đang khổ ở đâu | Người duyệt phải tự mở bảng CSV, chọn thủ công frame nào nên xem trước để đủ cặp đối chứng (xe đỗ + xe chạy) mà không vượt quỹ, và không biết ngưỡng hiện tại có bắt nổi lỗi `0.5°` thật hay không. |
| Hành vi mong muốn trong CVAT | Khi bộ auto-QC xuất cờ, CVAT tự dựng hàng đợi ưu tiên (`audit_queue.csv`) ghép sẵn cặp đối chứng tối thiểu (chỉ `10` lượt cho `7/7` lỗi thay vì `22` lượt) và cung cấp nút **Phép thử ngược** gieo góc xoay ảo `0.2°–1.0°` trên bản sao trong bộ nhớ để chứng minh tỉ lệ bắt trước khi khóa ngưỡng. |
| CVAT hiện có | Tab Issues chỉ hiển thị trong job ảnh 2D (không hiện trên workspace Standard 3D của CVAT v2.85), và không có bộ xếp hạng lượt kiểm theo ngân sách hay giả lập kiểm chứng ngược. |
| Còn thiếu | Thiếu hàng đợi triage ưu tiên gắn với ngân sách QA 3D và thiếu cơ chế sinh synthetic honeypot 3D cho point cloud (Honeypots hiện chỉ hỗ trợ task ảnh 2D ở bản trả phí). |
| Tier | ⭐⭐⭐ (ghép ⭐⭐ Bộ định tuyến lượt mở ảnh + ⭐⭐⭐ Phép thử ngược) |

---

## Tính năng đã làm thật: Ghép cả 3 thẻ trong **CVAT Fusion Audit Studio** (`ket-qua/tinh-nang/fusion_audit_studio.py`)

**Chạy lại (1 dòng lệnh từ gốc repo, chỉ cần `numpy` và `pyyaml` có sẵn):**

```bash
python ket-qua/tinh-nang/fusion_audit_studio.py --data data --thresholds ket-qua/thresholds.yaml --out ket-qua/tinh-nang --stress-test
```

**Đầu ra (chỉ số liệu và biểu đồ SVG, không chứa ảnh dữ liệu):**
- `ket-qua/tinh-nang/audit_dashboard.html` — mở bằng trình duyệt: hiển thị lưới **Đèn tín hiệu camera** 20 frame × 3 camera, biểu đồ SVG đường độ lệch + vạch ngưỡng `0.5°` (`8.7 px`) + vạch điểm đổi CUSUM, chẩn đoán tự động kèm góc bù/độ trễ ước lượng (`-0.90°` cho `seq01 cam03`; `+205 ms` cho `seq03 cam05`), bảng đề xuất sửa nhãn 3D tự động, và bảng kết quả **Phép thử ngược**.
- `ket-qua/tinh-nang/audit_queue.csv` — hàng đợi `10` lượt mở ảnh được xếp hạng ưu tiên để xác nhận trọn vẹn `7/7` lỗi trên `sequence_01`–`04`.
- `ket-qua/tinh-nang/auto_fix_suggestions.json` — báo cáo JSON tổng hợp chẩn đoán camera, đề xuất sửa nhãn tự động và kết quả phép thử ngược.

**Số đo trước / sau (có tử số và mẫu số rõ ràng):**

| Sequence | Trước (cách kiểm duyệt cũ của nhóm) | Sau (có Fusion Audit Studio) | Ghi chú |
| --- | --- | --- | --- |
| `sequence_01` | `6` lượt mở ảnh / `20` frame cần rà; tự ước lượng góc từ `calib_step = 1.10°` | **`3` lượt** (`-50%` lượt, `2` frame f8 & f10); tự tìm đúng góc bù **`-0.90°`** đưa sai số xe đỗ từ `18.71 → 2.24 px` | Bắt trọn `2/2` lỗi (`cam03` calib + `tid 3` size drift) |
| `sequence_02` | `3` lượt mở ảnh kiểm mẫu / `20` frame | **`0` lượt** (`0/12` luật báo, CUSUM `0.0`, `SACH` cả 3 camera); dùng làm nền cho phép thử ngược | Phép thử ngược: `0/3` báo giả ở `0.2°`, **`3/3` bắt ở `0.5° / 0.6° / 0.8° / 1.0°`** với `onset MAE = 0.0 frame` và `angle MAE = 0.000°` |
| `sequence_03` | `8` lượt mở ảnh / `20` frame; `moving_only` chỉ gắn cờ `f0–9` | **`5` lượt** (`-37.5%` lượt, `3` frame f1, f6, f12); tự ước lượng **`Δt = +205 ms`** hạ sai số xe chạy từ `9.69 → 2.15 px` và bao phủ đủ `f0–19` | Bắt trọn `3/3` lỗi (`cam05` sync + `tid 2` yaw + `tid 4↔6` ID swap) |
| `sequence_04` | `5` lượt mở ảnh / `20` frame | **`2` lượt** (`-60%` lượt, `2` frame f0 & f4); tự đo cụm LiDAR `tid 5` đề xuất thu gọn `9.50 → 4.77 m` và xóa ghost `tid 90` | Bắt trọn `2/2` lỗi (`tid 5` size + `tid 90` ghost) |
| **Tổng (seq 01–04)** | **`22` lượt mở ảnh** (`0.32` lỗi/lượt; `80` frame toàn bộ) | **`10` lượt mở ảnh** (**`0.70` lỗi/lượt**, giảm **`54.5%`** số lượt; chỉ chạm **`7/80` frame duy nhất, giảm `91.3%`**) | Cùng xác nhận **`7/7`** lỗi vật lý; giữ nguyên `0/3` cờ giả trên `seq02` sạch |

**Giới hạn đã biết:**
- Quét góc `angle_sweep_static()` hiện chỉ tối ưu 1 bậc tự do (góc xoay yaw quanh trục đứng `y` của camera); nếu camera bị lệch đồng thời pitch/roll hoặc dịch tịnh tiến lớn, cần mở rộng tối ưu 6-DoF.
- Quét độ trễ `time_lag_sweep_moving()` giả định vận tốc tuyến tính cục bộ giữa hai frame liền kề (`0.1 s`) và bỏ qua bước nhảy `> 30 m/s`; có thể giảm chính xác nếu xe phanh/rẽ gấp hoặc bị lệch đồng bộ vượt quá biên quét `±250 ms`.
- Chưa thử trên `sequence_05` (hold-out chưa nhận và bị cấm chạy trước tag `lock-d27`) và chưa ghi trực tiếp bản vá vào task CVAT qua API vì server CVAT local đang ở bản `v2.74.1`.

**Dùng AI?** Có: trợ lý AI hỗ trợ viết script Python phân tích số liệu và sinh HTML dashboard (chỉ xử lý mã nguồn và số liệu JSON/PCD/CSV, **không đưa ảnh camera vào**); tự kiểm chứng lại toàn bộ gợi ý bằng cách chạy trực tiếp `fusion_audit_studio.py --stress-test` trên `data/sequence_01..04`, đối chiếu kết quả góc `-0.90°` với sai khác ma trận thực tế trong `calib_log.json` (`+0.9000°`) và kiểm tra sai số tồn dư sau bù (`2.24 px` và `2.15 px`).

**Tốn lượt mở ảnh?** Không (`0` lượt mới — công cụ chỉ phân tích số liệu hình chiếu, ma trận và đám mây điểm, không mở ảnh camera gốc; toàn bộ `22` lượt kiểm chứng chính đã ghi đầy đủ trong `ket-qua/audit_log.csv`).
