# Team · Day 27

## Thông tin nhóm

- Tên nhóm (mã nhóm): 2A202603221-HaKhanh (Làm cá nhân)
- Lớp / Level: K5-L23 (Level 2–3)
- Nhánh thực hiện: C (đầy đủ A + B + C: 6 luật có sẵn + 6 luật tự viết, CUSUM, hồi quy theo vận tốc, ước lượng độ trễ Δt và phần nâng cao Xưởng tính năng CVAT)
- Repo nhóm: `K5-L23-Day27-2A202603221-HaKhanh-Fusion-Audit-Student`

## Thành viên

Bài thực hiện cá nhân (bỏ qua phần chia nhóm 4–5 người). Dùng bí danh `P1` trong cột `reviewer` của `ket-qua/audit_log.csv`.

| STT | Họ tên | MSSV | Email | Bí danh | Vai trò |
| --: | ------ | ---- | ----- | ------- | ------- |
|   1 | Hà Khánh | 2A202603221 | hakhanh699669@gmail.com | P1 | Cá nhân kiêm toàn bộ vai: Trưởng guideline (`thresholds.yaml`), Người chạy lệnh (`labkit`, `fusion_checks_l2.py`), Trưởng nhật ký (`audit_log.csv`), Trưởng QC (`qc6.csv`, `decision.md`), Điều phối (`present.pdf`, báo cáo) |

Toàn bộ `sequence_01`–`sequence_04` được xử lý trên cùng một máy local; các gói zip CVAT (`seq01.zip`–`seq04.zip`) được xuất ra ngoài repo tại `../d27-cvat/` theo quy định.

## Ghi nhận T1 · Ba nhân chứng (frame 0, sequence 01)

- Xe đỗ track: `track_id = 4` (tọa độ `(23.2, 4.8)`, `speed_ms = 0.36 m/s`, `l = 4.35 m, w = 1.80 m, h = 1.46 m`, có `372` điểm LiDAR trong cuboid; độ lệch hình chiếu trên 3 camera tại frame 0: `cam01 = 1.57 px`, `cam03 = 1.27 px`, `cam05 = 2.94 px`).
- Xe chạy track: `track_id = 8` (tọa độ `(17.5, 1.8)`, `speed_ms = 10.74 m/s`, `l = 4.24 m, w = 1.82 m, h = 1.49 m`, có `376` điểm LiDAR trong cuboid; độ lệch hình chiếu tại frame 0: `cam01 = 0.34 px`, `cam03 = 1.19 px`, `cam05 = 0.87 px`).
- Nhân chứng đang bất đồng (nếu có): Ở frame 0 của `sequence_01`, cả 3 nhân chứng (điểm LiDAR, cuboid 3D, hình chiếu trên cả `cam01`, `cam03`, `cam05`) đều **đồng ý hoàn toàn** (trung vị độ lệch toàn cảnh frame 0 chỉ `1.2 px` trên `cam01`, `1.2 px` trên `cam03`, `1.5 px` trên `cam05`; tất cả 10 track có 364–383 điểm LiDAR). Sự bất đồng trên `sequence_01` chỉ xuất hiện ở các frame sau (`cam03` lệch bậc thang calibration từ frame 8 và `track 3` trôi chiều dài từ frame 10).

## Cá nhân

Báo cáo cá nhân nằm trong `report/team/` theo dạng:

```text
report/team/2A202603221_HaKhanh.md
```
