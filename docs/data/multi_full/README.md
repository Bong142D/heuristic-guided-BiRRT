# Kết quả đầy đủ 75 map

[Báo cáo M0–M4](../../KET_QUA_MULTI_ROBOT.md) · [Bảng tổng hợp](tables.md) · [Bảng theo loại kịch bản](tables_by_kind.md)

## Năm hình

| Hình | File |
|---|---|
| Tỉ lệ thành công theo môi trường | [success_by_env.png](figures/success_by_env.png) |
| Chỉ số theo số robot | [metrics_by_n.png](figures/metrics_by_n.png) |
| Tỉ lệ chi phí ghép cặp | [paired_ratios.png](figures/paired_ratios.png) |
| Ảnh hưởng độ rộng khe | [gap_width.png](figures/gap_width.png) |
| Cùng kịch bản, năm phương pháp | [example_paths.png](figures/example_paths.png) |

## Dữ liệu thô giữ nguyên từng byte

Thư mục [raw/](raw/) lưu đủ 75 file kết quả được dùng trong báo cáo, gồm lượt chạy lại `blobs_20/map_0`. Có cả bản cũ của map này, 75 kịch bản đầu vào, 75 bản đồ PCD, log, script chạy và snapshot mã nguồn/binary của workspace WSL đã dùng. Dữ liệu thô vẫn giữ mọi bản ghi, bao gồm 24 bản ghi thiếu vùng xung đột; việc tính chúng là thất bại chỉ áp dụng trong bước phân tích.

Các file được nén gzip không mất dữ liệu. Mỗi phần chứa tối đa 64 MiB dữ liệu gốc; file nhiều phần được ghép **sau khi giải nén từng phần** theo thứ tự trong [MANIFEST.json](raw/MANIFEST.json). Script phục hồi tự thực hiện việc này và đối chiếu SHA-256 của từng phần lẫn toàn bộ file gốc. Không ghép các phần thành một JSON trước khi giải nén.

Bộ lưu trữ có **391 file gốc**, **476 phần gzip**: 7.906.039.456 byte trước nén, 2.648.083.472 byte sau nén (khoảng 2,65 GB). Đã giải nén để đối chiếu toàn bộ 391 file bằng SHA-256, bao gồm khớp manifest của cả 75 kết quả, 75 kịch bản và 75 bản đồ dùng trong báo cáo. Các phần gzip nằm trực tiếp trong Git; clone nhánh chứa kết quả sẽ lấy được chúng.

Từ repo đã clone, kiểm tra bộ lưu trữ mà không giải nén ra đĩa:

```bash
python3 archive_multi_results.py verify
```

Khôi phục sang một thư mục mới (chạy được với Python trên Windows hoặc WSL):

```bash
python3 archive_multi_results.py restore --out restored_multi_full
```

Thư mục khôi phục có `results/`, `scenarios/`, `dataset_maps_200x200/`, `logs/`, `original_blobs_20_map_0/`, `pipeline/`, `runtime_snapshot/`. File có sẵn và khác SHA-256 sẽ không bị ghi đè. Snapshot binary là bản Linux/ROS Noetic của máy đã chạy; mã nguồn và cấu hình được giữ để đối chiếu hoặc build lại trong môi trường phù hợp.

Manifest cũng giữ quyền file và thời điểm sửa gốc. Khi phục hồi trên Linux/WSL, script đặt lại quyền thực thi cho các script/binary cùng mốc sửa file; trên Windows, quyền POSIX không được áp dụng.

Kiểm tra lại dữ liệu đã khôi phục:

```bash
python3 check_multi_paths.py restored_multi_full/results \
  --scenarios restored_multi_full/scenarios \
  --dataset-root restored_multi_full/dataset_maps_200x200 \
  --report-json build/check_restored.json
```

Mã thoát 1 của bộ kiểm tra là kết quả đã biết: 24 bản ghi thiếu vùng xung đột. [Báo cáo kiểm tra gốc](check_full.json) giữ đủ định danh và thông báo; không sửa dữ liệu để làm kiểm tra trở thành đạt.
