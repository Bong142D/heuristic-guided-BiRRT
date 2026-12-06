# Kết quả thí nghiệm đa robot M0–M4

Đợt đầy đủ bắt đầu ngày 11/11/2026, hoàn tất 75 bản đồ vào ngày 16/11/2026. Phần tổng hợp ngày 16/11 chạy lại `blobs_20/map_0`, kiểm tra độc lập đường đi và tạo các bảng, hình dưới đây.

**Kết quả chính:** M1 giảm 10,3% thời gian tìm đường và 2,1% độ dài so với M0 trên các ca ghép cặp, nhưng tỉ lệ chồng chéo tăng 10,1%. M3 loại hết vùng chứa điểm đầu/đích với chi phí search+BFS tăng khoảng 1,5% so với M1. M4 đạt 33,52% trên N ≤ 8; trên các ca cùng thành công với M3, tìm đường tốn 5,63 lần và đường dài hơn 9,9%. Kiểm tra độc lập phát hiện **24 bản ghi thiếu vùng xung đột trong 53.727 bản ghi được kiểm tra**; các bản ghi đó tính là thất bại trong bảng.

> **Cập nhật 22/11/2026: lỗi thiếu vùng đã sửa, kết luận không đổi.** Nguyên nhân: bước lấy mẫu bỏ các đỉnh của đường, nên cắt mất góc nhọn. Cách sửa và kiểm thử: mục "Sửa lỗi bỏ sót vùng (22/11)" ở cuối file. Vùng được tính lại trên đường đã lưu, planner không chạy lại. Kiểm tra độc lập trên đủ 53.727 bản ghi: **0 vi phạm**. Bảng mới: [data/multi_full_rezoned/tables.md](data/multi_full_rezoned/tables.md). Các bảng 16/11 bên dưới giữ nguyên để đối chiếu; mọi con số trích trong phần trả lời RQ lệch so với bảng mới không quá 0,5%.

## Thiết lập và cách đọc số liệu

- 15 môi trường × 5 bản đồ; N = 2, 4, 8, 16; năm loại kịch bản: `random_50`, `random_150`, `parallel`, `crossing`, `swap`.
- Mỗi (bản đồ, loại, N) dự kiến 10 kịch bản, mỗi kịch bản một lần chạy. Hai bản đồ bị chia cắt chỉ sinh được hai loại ngẫu nhiên: `flappy_10_gap2/map_1` và `flappy_10_gap4/map_4`. Mẫu số thực tế được ghi trong bảng.
- Robot bán kính 0,25 m, lề 0,10 m; D = 0,60 m. Giới hạn mỗi lần gọi planner 5 s, ngưỡng tổng `search_time` 60 s. Đây là giới hạn kiểm tra theo vòng: M0–M3 kiểm tra trước khi lập robot tiếp theo; M4 kiểm tra sau cả lần thử thứ tự. Vì vậy tổng có thể vượt 60 s, và ngưỡng này không gồm `map_time`/`zone_time`. M4 chỉ chạy với N ≤ 8.
- Cấu hình `paper_table1_final.json`, seed gốc 1. Các phương pháp chạy xen kẽ trên cùng kịch bản. Thời gian tìm đường là `search_time`; thời gian chặn ô/BFS (`map_time`) và tính vùng (`zone_time`) được ghi riêng.

| Mã | Phương pháp | Tên trong dữ liệu |
|---|---|---|
| M0 | RRT-Connect độc lập | `connect+independent` |
| M1 | RRT-FConnect độc lập | `fconnect+independent` |
| M2 | RRT-Connect + giữ chỗ điểm đầu, đích | `connect+reserve` |
| M3 | RRT-FConnect + giữ chỗ điểm đầu, đích | `fconnect+reserve` |
| M4 | RRT-FConnect, đường tách hẳn nhau | `fconnect+separated` |

**Quy ước thống kê.** Thành công trong bảng tổng hợp là planner báo thành công **và không bị bộ kiểm tra độc lập phát hiện vi phạm**; bản ghi vi phạm được tính là thất bại `independent_check`, không sửa dữ liệu gốc. Chi phí báo cáo bằng trung vị [Q1; Q3] trên các ca thành công; thời gian trên mọi lần chạy được ghi thêm trong bảng số liệu. Tỉ lệ ghép cặp là tổng chỉ số ở tử chia tổng ở mẫu trên đúng các (bản đồ, kịch bản, trial) mà cả hai phương pháp thành công. Vì vậy không suy ra tỉ lệ ghép cặp từ hai trung vị tính trên những tập khác nhau. Tỉ lệ dưới 1 nghĩa là giảm chi phí.

Khoảng tin cậy 95% dùng bootstrap 2.000 lần theo kịch bản, seed 20261116. Mỗi kịch bản có một trial. Khoảng tin cậy này mô tả biến thiên giữa kịch bản **trên 75 bản đồ cố định**; không phải khoảng tin cậy cho mọi bản đồ mới. Các loại kịch bản không được cân lại trọng số để bù phần không sinh được trên hai bản đồ bị chia cắt.

**Giới hạn phạm vi.** Đây là kết quả hình học của giai đoạn 1. Thành công của M0–M3 chưa đảm bảo các robot thực thi đồng thời mà không va chạm; việc phối hợp thời gian thuộc giai đoạn 2.

## Chạy lại `blobs_20/map_0`

Ngày 16/11, chạy lại từ 10:18 đến 10:39, mất 1.256 s (khoảng 21 phút), cùng cấu hình, seed và đủ 950 bản ghi như lần cũ. Windows được giữ thức cả máy lẫn màn hình; không chạy kiểm tra nặng đồng thời với planner. Chênh lệch tốc độ MONOTONIC so với RAW trước khi chạy là −0,000103%.

| Phương pháp | Planner báo thành công cũ | Planner báo thành công mới | Tổng search cũ → mới (s, mọi lần chạy) |
|---|---|---|---|
| M0 | 168/200 | 200/200 | 857,0 → 61,0 |
| M1 | 187/200 | 199/200 | 544,0 → 48,7 |
| M2 | 170/200 | 200/200 | 826,3 → 62,9 |
| M3 | 184/200 | 200/200 | 497,9 → 48,5 |
| M4 | 102/150 | 114/150 | 2.281,4 → 1.009,7 |

**Nhiễu ảnh hưởng cả thời gian lẫn success.** Lần cũ có một lần gọi planner ghi tới 64,38 s dù giới hạn là 5 s; lần mới lớn nhất 5,003 s. Có 138 bản ghi thay đổi success hoặc số vòng lặp; vì planner dừng theo thời gian, cùng seed không buộc kết quả giống nhau khi lượt cũ bị gián đoạn. Không sửa riêng cột thời gian: tập tổng hợp dùng toàn bộ lượt mới, rồi loại khỏi tập thành công những bản ghi vi phạm kiểm tra độc lập.

Riêng lượt mới: kiểm tra đủ 913 bản ghi planner báo thành công, có 2 vi phạm, không bỏ qua bản ghi nào. Hai vi phạm đều ở `swap`, N = 8, scenario 187, cặp robot (2,5), lần lượt M1 và M3: khoảng cách thật 0,574 m < D nhưng không có vùng tương ứng. Bản NumPy gốc xác nhận cùng lỗi, nên đây không phải sai khác do bộ tăng tốc. Theo tiêu chí đã kiểm tra, M1 còn 198/200 và M3 còn 199/200; các dòng khác của bảng cũ/mới không đổi. Khoảng cách tới vật cản nhỏ nhất trên lượt mới là 0,487 m, đạt yêu cầu ≥ 0,30 m. [Log kiểm tra lượt chạy lại](data/multi_full/check_rerun.txt).

Bản cũ được giữ ở `~/rrt_results/multi/full/rerun_blobs20_map0/archive/map_0_result.json` trong WSL; bản mới ban đầu ghi ở `rerun_blobs20_map0/results/blobs_20/`. [Đối chiếu cũ/mới và SHA-256](data/multi_full/rerun_comparison.json) ghi đầy đủ mẫu số, tổng thời gian, cực đại và các bản ghi thay đổi.

Tập đầu vào báo cáo ở `~/rrt_results/multi/full/analysis/results/` là các liên kết tới 74 kết quả cũ và lượt chạy lại map trên; kịch bản vẫn dùng bản đầy đủ ban đầu. Không ghi đè các file kết quả gốc.

## Kiểm tra độc lập và lỗi lấy mẫu vùng

Bộ kiểm tra dùng bản đồ gốc, các đường XY đã lưu và hình học riêng: kiểm tra đầu/đích, độ dài, clearance tới ô vật cản, cặp đường gần nhau phải có vùng, giữ chỗ điểm đầu/đích và khoảng cách giữa các đường của M4. Đây là kiểm tra theo **cặp có vùng hay không**, chưa chứng minh mọi thành phần và mọi biên độ dài cung của từng vùng đều chính xác.

Để xử lý đủ dữ liệu, hai phép đo khoảng cách được tăng tốc bằng [multi_check_native.cpp](../multi_check_native.cpp), không dùng mã planner. Trước khi dùng, đối chiếu với NumPy gốc trên 304 cặp đường (có cắt nhau, thẳng hàng, tiếp xúc, đoạn suy biến), 105 ca clearance và 273 bản ghi thực từ đủ 15 môi trường: cùng danh sách vi phạm, khoảng cách khớp với dung sai 1e−10. [Log đối chiếu](data/multi_full/native_validation.txt). Hai vi phạm mới trên lượt chạy lại cũng được xác nhận riêng bằng NumPy.

**Lỗi đã xác định:** `findConflictZones` so các điểm lấy mẫu theo độ dài cung với bước 0,1 m. Ở cặp (2,5) của scenario 187, khoảng cách thật giữa các đoạn là 0,574303 m, trong khi khoảng cách nhỏ nhất giữa các mẫu là 0,602274 m. Vì vậy phép so với D = 0,6 m bỏ sót vùng. Ước lượng sai số khoảng 2 mm ghi trong comment hiện tại không bảo đảm cho đường gấp khúc này. [Chẩn đoán số](data/multi_full/zone_sampling_diagnostic.json).

**Đã sửa ngày 22/11**, xem mục cuối file. Đoạn dưới là ghi chú ngày 16/11. **Việc cần sửa sau báo cáo này:** kiểm tra khoảng cách đoạn–đoạn ở bước phát hiện vùng, hoặc bổ sung bước kiểm tra bảo đảm không bỏ sót gần ngưỡng; thêm hồi quy cho ca trên. Sau đó tái tính vùng và đo lại `zone_time` trên các đường đã lưu. Chưa thể dùng việc kiểm tra lấy mẫu trước đây để kết luận bộ phát hiện vùng đã đạt trên toàn bộ dữ liệu.

<!-- GENERATED RESULTS START -->

## Kết quả kiểm tra toàn bộ

Đã kiểm tra đủ **75 map**, **53,727 bản ghi planner báo thành công**; **24 bản ghi vi phạm**, **0 bản ghi thiếu đường đã lưu**. Khoảng cách tới vật cản nhỏ nhất **0.465 m**, yêu cầu ≥ 0,30 m. Báo cáo kiểm tra trả mã 1 vì có vi phạm; không đánh dấu kiểm tra đầy đủ đã đạt.

[Log kiểm tra đầy đủ](data/multi_full/check_full.txt) · [Toàn bộ định danh và mô tả vi phạm](data/multi_full/check_full.json).

| Mã | Planner báo thành công | Bị loại do kiểm tra độc lập | Đạt sau kiểm tra |
|---|---|---|---|
| M0 | 12433/14760 | 4 | 12429/14760 (84.21%) |
| M1 | 12599/14760 | 7 | 12592/14760 (85.31%) |
| M2 | 12416/14760 | 4 | 12412/14760 (84.09%) |
| M3 | 12568/14760 | 9 | 12559/14760 (85.09%) |
| M4 | 3711/11070 | 0 | 3711/11070 (33.52%) |

Các phát hiện (đếm thông báo, một bản ghi có thể có nhiều thông báo): thiếu vùng cho cặp đường gần nhau: 24.

## Bảng chính: cùng tập N = 2, 4, 8

Mỗi phương pháp có cùng mẫu số; chi phí là trung vị [Q1; Q3] trên các ca đạt kiểm tra. Success có CI 95%.

| Mã | Thành công (CI 95%) | Tổng độ dài m | Số vùng | Chồng chéo % | Search ms |
|---|---|---|---|---|---|
| M0 | 9565/11070 = 86.40% [85.77%; 87.06%] | 1196.2 [700.8; 2072.0] | 20.0 [5.0; 72.0] | 11.0 [3.6; 23.8] | 421.9 [120.4; 1352.6] |
| M1 | 9712/11070 = 87.73% [87.10%; 88.32%] | 1183.2 [705.4; 2021.9] | 17.0 [4.0; 68.0] | 12.7 [3.4; 29.2] | 353.1 [103.8; 1185.1] |
| M2 | 9569/11070 = 86.44% [85.80%; 87.06%] | 1195.2 [700.5; 2070.5] | 19.0 [5.0; 72.0] | 10.9 [3.5; 23.5] | 422.1 [117.3; 1347.2] |
| M3 | 9684/11070 = 87.48% [86.89%; 88.09%] | 1178.4 [704.3; 2018.1] | 17.0 [4.0; 66.0] | 12.5 [3.4; 28.9] | 352.8 [100.7; 1179.6] |
| M4 | 3711/11070 = 33.52% [32.67%; 34.39%] | 687.8 [518.7; 1044.8] | 0.0 [0.0; 0.0] | 0.0 [0.0; 0.0] | 353.7 [77.4; 1458.6] |

## So sánh ghép cặp

M1/M0, M3/M1, M3/M2 gồm N = 2–16; M4/M3 chỉ N ≤ 8. Tất cả chỉ dùng các ca cả hai đạt kiểm tra. Search+map gồm tìm đường và chặn ô/BFS, chưa gồm tính vùng hay ghi file.

| So sánh | Ca chung | Search (CI 95%) | Search+map (CI 95%) | Độ dài (CI 95%) | Số vùng (CI 95%) | Chồng chéo (CI 95%) |
|---|---|---|---|---|---|---|
| M1/M0 | 11949 | 0.897 [0.884; 0.910] | 0.897 [0.884; 0.910] | 0.979 [0.978; 0.981] | 0.911 [0.905; 0.916] | 1.101 [1.096; 1.106] |
| M3/M1 | 12260 | 1.013 [1.004; 1.022] | 1.015 [1.006; 1.025] | 1.001 [1.000; 1.002] | 0.999 [0.996; 1.001] | 0.994 [0.992; 0.996] |
| M3/M2 | 11903 | 0.899 [0.886; 0.913] | 0.900 [0.887; 0.913] | 0.980 [0.978; 0.981] | 0.908 [0.903; 0.914] | 1.104 [1.098; 1.109] |
| M4/M3 | 3663 | 5.625 [5.118; 6.159] | 5.570 [5.073; 6.093] | 1.099 [1.092; 1.106] | 0.000 [0.000; 0.000] | 0.000 [0.000; 0.000] |

## Ảnh hưởng của số robot và độ rộng khe

| N | M3 đạt kiểm tra | M4 đạt kiểm tra |
|---|---|---|
| 2 | 3394/3690 (91.98%) | 2191/3690 (59.38%) |
| 4 | 3221/3690 (87.29%) | 1134/3690 (30.73%) |
| 8 | 3069/3690 (83.17%) | 386/3690 (10.46%) |
| 16 | 2875/3690 (77.91%) | không chạy |

Chi phí và số vùng trong các hình chỉ tính trên các ca thành công, nên có ảnh hưởng của việc các ca khó thất bại. Không suy ra một định luật N² chỉ từ các đường trung vị. Hai biến thể khe bị chia cắt có ít loại kịch bản hơn; đường tổng hợp theo khe không phải so sánh với thành phần kịch bản hoàn toàn giống nhau.

![Tỉ lệ thành công đã kiểm tra theo môi trường](data/multi_full/figures/success_by_env.png)

*M0–M3 có N = 2–16; M4 chỉ N = 2–8. Dùng bảng chính khi cần cùng tập N.*

![Chỉ số theo số robot](data/multi_full/figures/metrics_by_n.png)

*Dải màu của chi phí là IQR trên các ca đạt kiểm tra.*

![Tỉ lệ chi phí ghép cặp theo môi trường](data/multi_full/figures/paired_ratios.png)

*Thanh ngang là CI bootstrap 95%; đường dọc là tỉ lệ 1.*

![Ảnh hưởng độ rộng khe](data/multi_full/figures/gap_width.png)

![Cùng một kịch bản ở cả năm phương pháp](data/multi_full/figures/example_paths.png)

*Ví dụ chọn trong các kịch bản mà cả năm phương pháp đạt kiểm tra, chỉ để minh họa; không dùng ví dụ này để kết luận hơn kém.*

## Dữ liệu và tái lập

- Tổng cộng **14,760 kịch bản**, **70,110 bản ghi**, 75 map, 15 môi trường. Đã kiểm tra đúng tập (map, scenario, trial, method), không trùng bản ghi, đúng seed và giới hạn N của M4.
- [Bảng tổng hợp và so sánh theo môi trường/N](data/multi_full/tables.md); [bảng theo đủ năm loại kịch bản](data/multi_full/tables_by_kind.md).
- [Số liệu JSON và manifest SHA-256](data/multi_full/summary.json): kết quả, kịch bản, bản đồ, nguồn planner, binary và script tổng hợp. [Dữ liệu thô đầy đủ trong Git](data/multi_full/README.md#dữ-liệu-thô-giữ-nguyên-từng-byte) được nén không mất dữ liệu; giải nén khôi phục nguyên từng byte của 75 kết quả và các đầu vào/log/snapshot đi kèm.
- Lệnh kiểm tra, đối chiếu tăng tốc và tạo lại bảng/hình: mục 7 của [HowToRunCode.md](HowToRunCode.md#7-multi-robot-path-planning-trên-bản-đồ-tĩnh).

**Giới hạn còn lại:** `blobs_20/map_1` từng chạy đồng thời với một lượt kiểm tra trong 15:10–15:22 ngày 11/11, theo nhật ký cũ; lượt này chưa chạy lại trong công việc hiện tại. Cần thận trọng với chênh lệch thời gian nhỏ. CI trên đây mô tả biến thiên giữa kịch bản, không bao quát hoàn toàn nhiễu phần cứng hay hệ thống.

<!-- GENERATED RESULTS END -->

## Trả lời RQ1, RQ2 và RQ4

**RQ1 — RRT-FConnect so với RRT-Connect.** Trên 11.949 ca cả M1 và M0 đạt kiểm tra, tỉ lệ search là 0,897 [0,884; 0,910], độ dài 0,979 [0,978; 0,981]. Lợi ích phụ thuộc môi trường: search nhanh hơn rõ ở blobs_20, narrow_10/20, các khe 2/4 m và rooms_20; chậm hơn ở flappy_10 (1,140 lần) và flappy_20 (1,046 lần). Trên blobs_40 và flappy_20, success của M1 thấp hơn M0. Số vùng giảm 8,9% khi gộp các ca chung, nhưng phần độ dài nằm trong vùng **tăng 10,1%**: ít vùng hơn không đồng nghĩa ít chồng chéo hơn. Giả thuyết RQ1 chỉ được hỗ trợ một phần.

**RQ2 — Giữ chỗ điểm đầu/đích.** Trong các ca đạt kiểm tra, M1 có 5.013 ca chứa vùng liên quan điểm đầu/đích; M3 có 0. Không lần nào phải bỏ giữ chỗ vì chặn lối (`reserve_dropped = 0`). Trên 12.260 ca M3 và M1 cùng thành công, search+BFS tăng 1,5% [0,6%; 2,5%], độ dài tăng khoảng 0,1%; tổng số vùng gần như không đổi, tỉ lệ chồng chéo giảm khoảng 0,6%. Trên cùng tập N ≤ 8, success M3 là 87,48%, M1 là 87,73% (chênh 0,25 điểm phần trăm; chưa kiểm định riêng chênh lệch success). Giữ chỗ đạt mục tiêu hình học với chi phí gộp nhỏ, chưa phải lời giải phối hợp thời gian.

**RQ4 — Số robot, khe và đường tách hẳn.** Success M4 giảm từ 59,38% với N = 2 xuống 30,73% với N = 4 và 10,46% với N = 8. Có 6.422 thất bại `blocked`, so với 937 `planner_limit`. Trên 3.663 ca M4 và M3 cùng thành công, M4 tốn 5,625 [5,118; 6,159] lần search, search+BFS 5,570 [5,073; 6,093] lần và đường dài hơn 9,9% [9,2%; 10,6%]. Trung vị độ dài thô của M4 thấp vì tập thành công nghiêng về N nhỏ và bài dễ; không dùng hai trung vị khác tập để kết luận M4 cho đường ngắn hơn. Kết quả ủng hộ việc cho phép đường gần nhau rồi xử lý phối hợp ở giai đoạn 2; chưa xác nhận quy luật N² hay an toàn khi thực thi.

## Sửa lỗi bỏ sót vùng (22/11/2026)

**Nguyên nhân.** `resample` đặt điểm cách nhau 0,1 m dọc đường nhưng bỏ các đỉnh gốc. Ở góc nhọn, hai điểm hai bên có thể cách đỉnh 0,05 m, nên góc bị cắt. Ví dụ ở scenario 187: hai đỉnh cách nhau 0,5743 m, nhưng các điểm gần nhất cách nhau 0,6023 m > D. Mô phỏng lại trên cả 24 vi phạm: chỉ cần giữ đỉnh là sửa được cả 24.

**Cách sửa** (commit `9ddc01f`):
- `resample` giữ mọi đỉnh.
- `vertexGuard` đo chính xác từ mỗi đỉnh của đường này tới các đoạn của đường kia. Hai đường không cắt nhau luôn gần nhau nhất tại một đỉnh, nên không bỏ sót chỗ nào gần hơn D.
- Kiểm thử trong `test_multi_zones`:
  - ca scenario 187;
  - một góc cách giữa cạnh 0,599 m;
  - 6.000 cặp ngẫu nhiên, một nửa đặt trong khoảng D ± 3 mm.

  Kết quả: 0 bỏ sót, 0 thừa, khoảng cách nhỏ nhất khớp tuyệt đối. Khi tắt `vertexGuard`: 133 cặp bị bỏ sót.

**Tính lại trên dữ liệu.** `recompute_multi_zones` đọc đường đã lưu (làm tròn 0,1 mm) và ghi file mới vào `~/rrt_results/multi/full/analysis/results_rezoned`. File gốc không đổi. `check_multi_paths.py` trên dữ liệu mới: **53.727 bản ghi, 0 vi phạm**, khoảng cách tới vật cản nhỏ nhất 0,465 m.

So với dữ liệu cũ, trên các bản ghi thành công:

| | M0 | M1 | M2 | M3 |
|---|---|---|---|---|
| Tổng số vùng | +0,49% | +0,51% | +0,50% | +0,50% |
| Tổng độ dài vùng | +0,29% | +0,22% | +0,30% | +0,22% |
| Chồng chéo trung bình | 0,2159 → 0,2164 | 0,2402 → 0,2407 | 0,2135 → 0,2140 | 0,2383 → 0,2388 |

- Số vùng đổi ở 17.378 bản ghi, phần lớn ±1–2 vùng: đặt điểm cả ở đỉnh làm một số vùng sát ngưỡng tách hoặc gộp khác đi.
- Số cặp robot có vùng đổi ở 53 bản ghi: 24 lỗi đã biết, còn lại là cặp sát ngưỡng mà bộ kiểm tra cho qua nhờ dung sai 1 cm.
- Vùng chứa điểm đầu/đích của M2, M3 vẫn là 0. M4 không có vùng.
- `zone_time` tăng từ khoảng 12 ms lên khoảng 25 ms mỗi lần chạy, đo lại ngoài planner.

**Bảng sau khi sửa.** [data/multi_full_rezoned/tables.md](data/multi_full_rezoned/tables.md), tạo bằng `report_multi_results.py` với báo cáo kiểm tra mới.

| Mã | Đạt sau kiểm tra, mọi N | Cùng tập N = 2, 4, 8 |
|---|---|---|
| M0 | 12433/14760 (84,23%) | 86,43% |
| M1 | 12599/14760 (85,36%) | 87,74% |
| M2 | 12416/14760 (84,12%) | 86,47% |
| M3 | 12568/14760 (85,15%) | 87,51% |
| M4 | 3711/11070 (33,52%) | 33,52% |

Tỉ số ghép cặp (mọi môi trường):

| | Số ca | Search | Độ dài |
|---|---|---|---|
| M1/M0 | 11.960 | 0,897 [0,885; 0,910] | 0,979 |
| M3/M1 | 12.273 | search+BFS 1,016 [1,007; 1,024] | |
| M4/M3 | 3.664 | 5,634 [5,149; 6,169] | 1,099 |

Số vùng M1/M0 là 0,911 và độ dài vùng 1,101. Kết luận RQ1, RQ2, RQ4 ở trên giữ nguyên.

## I3: rút gọn đường (21–22/11/2026)

**Phương pháp.** Bật `--shortcut`. Ngay sau planner, `shortcutPath` (`multi/shortcut.h`) rút gọn đường trên đúng bản đồ của robot đó: từ mỗi đỉnh nhảy tới đỉnh xa nhất mà đoạn thẳng còn trống, lặp tới khi không bỏ được đỉnh nào nữa. Đoạn được kiểm tra bằng `segmentFreeXY`, tức duyệt chính xác các ô đoạn đi qua. Không dùng `OccMap::isSegmentValid`, vì raycaster của nó bỏ ô trên đoạn dài: lượt thử đầu có đường cách vật cản chỉ 0,168 m. Đường gốc được lưu thành `path_raw`, nên mỗi lần chạy cho cả hai phía của phép so.

**Thiết lập.** M0–M3, map_0 của 15 môi trường, 200 kịch bản mỗi map, 1 lần chạy, cùng seed với lượt 75 map. Vùng tính lại bằng code đã sửa. Kiểm tra độc lập: 9.708 bản ghi, 0 vi phạm, cách vật cản ≥ 0,481 m. Bảng đầy đủ: [data/i3/tables.md](data/i3/tables.md), tạo bằng `analyze_shortcut.py`.

**Kết quả.** Sau / trước rút gọn, CI 95% bootstrap theo kịch bản:

| Mã | Lần chạy | Độ dài | Góc quay | Số vùng | Cặp xung đột | Độ dài vùng | Chồng chéo TB |
|---|---|---|---|---|---|---|---|
| M0 | 2393 | 0,834 [0,832; 0,835] | 0,059 | 0,507 [0,498; 0,517] | 0,983 | 0,788 [0,768; 0,809] | 0,203 → 0,204 |
| M1 | 2460 | 0,834 [0,832; 0,836] | 0,062 | 0,504 [0,495; 0,514] | 0,985 | 0,700 [0,683; 0,718] | 0,225 → 0,216 |
| M2 | 2406 | 0,835 [0,833; 0,836] | 0,059 | 0,509 [0,500; 0,519] | 0,983 | 0,790 [0,772; 0,811] | 0,200 → 0,200 |
| M3 | 2449 | 0,834 [0,833; 0,836] | 0,062 | 0,506 [0,497; 0,515] | 0,985 | 0,696 [0,678; 0,714] | 0,223 → 0,212 |

- Rút gọn tốn trung vị 2,8 ms mỗi lần chạy (p99 28 ms).
- Chồng chéo phụ thuộc môi trường:
  - giảm ở flappy (flappy_10: 0,43 → 0,34);
  - tăng nhẹ ở blobs và rooms (blobs_40: 0,19 → 0,23), vì đường thẳng hơn dồn vào cùng một lối.

  Bảng theo môi trường và theo N có trong file bảng.

**Kết luận.** I3 rẻ và có ích: đường ngắn hơn 17%, gần như hết gấp khúc, số vùng giảm một nửa. Nhưng số cặp robot có xung đột gần như giữ nguyên: rút gọn gộp vùng vụn, không tách được các đường. Việc tách đường thuộc I1.

**Giới hạn.**
- Laptop chậm 1,6–2,5 lần trong phần lớn lượt chạy. Đo trên các lần gọi planner có cùng số vòng lặp với lượt 75 map; bảng "Tốc độ planner" trong file bảng. Planner dừng theo giới hạn 5 s nên nhiều bài khó thất bại hơn: M3 thành công 2449/3000, lượt 75 map trên cùng kịch bản là 2711/3000. **Không dùng success và thời gian của lượt này.**
- Các tỉ số trên vẫn đúng vì so trên cùng đường. Nhưng ở narrow_20, blobs_40, flappy_10_gap2 tập thành công nghiêng về bài dễ.
- Sau lượt này đã thêm `--canary` cho thí nghiệm dài.

## I1: planner biết đường của robot khác (29/11/2026)

**Phương pháp.** Mode `fconnect+aware` (M5) = M3 cộng trường mềm từ đường của các robot đã lập (`multi/soft_field.h`). Trọng số w = 1 khi cách đường cũ dưới D, giảm tuyến tính về 0 ở `soft_radius`. Hai chỗ dùng w trong RRT-FConnect:
- tia LEA: mỗi bước trong vùng mềm chỉ tính 1/(1 + `soft_cost`·w);
- APF: điểm mới bị đẩy ra xa đường cũ `soft_push`·(bước)·w.

Cả M3 và M5 đều bật rút gọn (I3). Ở M5, đoạn rút gọn không được làm tăng độ dài có trọng số. Thiết kế chi tiết: HUONG_DAN_MULTI_ROBOT.md, mục 0.3, bước 6b.

**Kiểm tra.**
- `aware` với mọi tham số bằng 0 cho đường giống hệt `reserve`: 15/15 kịch bản, cả bật và tắt rút gọn.
- `test_multi_soft`: khoảng cách của trường so với khoảng cách chính xác trên 20.000 điểm ngẫu nhiên, không sai.
- `check_multi_paths.py` trên các lượt thử: 0 vi phạm.

### Quét tham số (map_1)

Chỉnh tham số trên **map_1**, còn thí nghiệm chính chạy trên map_0, để không chọn tham số trên chính dữ liệu đánh giá. 4 môi trường (blobs_20, narrow_10, flappy_10, rooms_10), mỗi môi trường 40 kịch bản (2 cho mỗi loại × N). M3 chạy một lần làm mốc. Tỉ số M5/M3 tính trên các kịch bản cả hai thành công, CI 95% bootstrap theo kịch bản. Bảng đầy đủ: [data/i1_sweep/round1.md](data/i1_sweep/round1.md), [data/i1_sweep/round2.md](data/i1_sweep/round2.md). Mọi cấu hình đều thành công 160/160, trừ hai cấu hình push = 2 ở vòng 1 (159/160).

**Vòng 1** (27 + 8 cấu hình): `soft_cost` {1, 3, 10} × `soft_push` {0; 0,5; 1} × `soft_radius` {0,6; 1,2; 1,8}, rồi thêm push {1,5; 2}.
- **Lực đẩy APF quyết định phần lớn tác dụng.** Không đẩy (push = 0): độ dài vùng còn 0,66–0,78 lần. Push = 1: 0,48–0,58. Push = 2: 0,41–0,44.
- Đổi lại, với push ≥ 1 thời gian lập tăng ×1,5–3,2. Tách ra thì phần lớn là do **số vòng lặp** (×1,4–2,4); mỗi vòng chỉ tốn thêm 8–34%. Không đẩy thì thời gian gần như không đổi (×0,98–1,07). Nguyên nhân: lực đẩy hay đẩy điểm mới vào tường, vòng lặp đó bị bỏ.

**Sửa:** `soft_push_safe` (mặc định bật). Nếu điểm sau khi đẩy nằm trong vật cản, hoặc đoạn nối tới nó bị chặn, thì giữ điểm chưa đẩy.

**Vòng 2** (`soft_push_safe`; cost {3, 10} × push {0,5; 1; 1,5; 2} × radius {0,6; 1,2}). Vài dòng chính:

| Cấu hình | Độ dài | Độ dài vùng | Chồng chéo | Số vùng | Cặp xung đột | Thời gian lập |
|---|---|---|---|---|---|---|
| c10_p2_r0.6 (**chọn**) | 1,030 | 0,481 [0,441; 0,521] | 0,616 | 1,198 | 1,011 | 1,30 |
| c10_p1_r0.6 | 1,023 | 0,545 | 0,647 | 1,167 | 1,005 | 1,12 |
| c10_p0.5_r0.6 | 1,019 | 0,590 | 0,672 | 1,136 | 1,007 | 1,03 |
| c3_p0.5_r1.2 | 1,015 | 0,647 | 0,708 | 1,108 | 1,002 | 1,15 |
| *vòng 1, c10_p1_r0.6 (không safe)* | 1,032 | 0,485 | 0,592 | 1,163 | 1,012 | 1,55 |

Với cùng mức giảm vùng, bản safe nhanh hơn rõ: c10_p2_r0.6 safe ×1,30, so với ×1,55 của c10_p1_r0.6 không safe.

**Luật chọn** (đặt trước khi xem bảng vòng 2): độ dài vùng nhỏ nhất, với đường dài thêm ≤ 3% và success không giảm. Kết quả: **`soft_cost` = 10, `soft_push` = 2, `soft_radius` = 0,6 (= D), safe.**

**Thứ tự lập** (cấu hình đã chọn): `index` 0,481, `long_first` 0,497, `short_first` 0,499. CI chồng lên nhau, nên thứ tự không quan trọng ở mức này; giữ `index`.

**Điều sweep đã cho thấy.** Số cặp xung đột gần như không đổi (1,00–1,02), và số vùng tăng 10–20%. I1 rút ngắn đoạn đi chung và chẻ nó thành nhiều đoạn ngắn hơn, chứ không làm hai robot hết gặp nhau. Muốn hết hẳn xung đột thì phải tách lối (như M4), và việc đó thường thất bại khi chỉ có một khe.

### Thí nghiệm RQ3 (map_0, 29–30/11/2026)

**Thiết lập.** 15 môi trường × map_0 × 200 kịch bản, 1 lần chạy, 1 tiến trình. M3 và M5 chạy chung một lượt, xen kẽ từng kịch bản, cùng seed. Cả hai bật rút gọn. Cấu hình đã chốt từ sweep, không chỉnh thêm. Chạy từ 11:45 29/11 đến 04:34 30/11. Bảng đầy đủ: [data/i1/tables.md](data/i1/tables.md), [data/i1/summary.json](data/i1/summary.json). Kiểm tra độc lập (`check_multi_paths.py`): 5099 lần chạy, 0 vi phạm, gần vật cản nhất 0,378 m.

**Đo thời gian.** Sau mỗi map dài, laptop nóng lên và canary đo sau map vượt 1,15. Vì vậy blobs_40 được chạy lại một lần, còn flappy_10_gap2 bị đánh dấu chậm hai lần (2,25 rồi 1,27).
- Lần chạy thứ hai của flappy_10_gap2 được giữ: chi phí mỗi vòng lặp của M3 ở hai lần chạy độc lập lệch nhau 1,5% (12,9 so với 13,1 µs), nên máy không chậm trong lúc chạy.
- Từ 23:27 29/11 dùng `--canary-tolerance 0.30`, và flappy_10_gap4 được nhận theo ngưỡng này (1,20).
- Hai phương pháp xen kẽ từng kịch bản, nên tỉ số thời gian M5/M3 không bị lệch theo nhiệt độ máy. Ghi chú nằm ở `ACCEPTED.txt` và `NOTES.txt` trong thư mục kết quả.

**Kết quả chung** (2351 kịch bản cả hai thành công, tỉ số M5/M3, CI 95%):

| Độ dài | Số vùng | Cặp xung đột | Độ dài vùng | Vùng đối đầu | Thời gian lập | Vòng lặp | Chồng chéo TB |
|---|---|---|---|---|---|---|---|
| 1,022 [1,020; 1,024] | 1,197 [1,18; 1,21] | 0,997 [0,99; 1,00] | **0,478** [0,466; 0,489] | 0,684 [0,66; 0,71] | 1,375 [1,33; 1,43] | 1,241 | 0,207 → 0,120 |

Kết quả khớp với sweep trên map_1 (độ dài vùng 0,481, độ dài 1,030, thời gian 1,30). Theo N, độ dài vùng tăng từ 0,385 (N = 2) lên 0,495 (N = 16): nhiều robot thì ít chỗ để tránh. Theo loại kịch bản, độ dài vùng nằm trong 0,45–0,53.

**Thành công giảm ở chỗ hẹp.** M3 thành công 2729/3000, M5 2370/3000 (592 lần `planner_limit` và 38 lần `time_total`, so với 271 lần `planner_limit` của M3).

| Môi trường | M3 | M5 |
|---|---|---|
| flappy_10_gap2 | 122 | 25 |
| rooms_10_gap2 | 186 | 81 |
| narrow_20 | 100 | 33 |
| blobs_40 | 128 | 88 |
| flappy_20 | 195 | 167 |
| flappy_10_gap6 | 200 | 183 |
| flappy_10_gap4 | 199 | 193 |
| 8 môi trường còn lại | 1599 | 1600 |

Nguyên nhân (xem trên flappy_10_gap2): 119/175 lần thất bại là ở robot thứ hai. Robot đầu đã đi qua khe duy nhất. Trường mềm phủ kín khe đó, nên tia LEA thấy khe "ngắn", còn APF đẩy cây ra khỏi khe. Lần lập hết 5 s mà không qua được. Với N ≥ 8, M5 không thành công kịch bản nào (0/100), còn M3 thành công 43/100. Khi khe rộng hơn (gap4, gap6) thì gần như không mất. Sweep không thấy chuyện này, vì 4 môi trường của sweep đều có nhiều lối đi.

**Trả lời RQ3.** Cho planner biết đường của robot trước làm giảm hơn một nửa đoạn đi chung (độ dài vùng ×0,48, vùng đối đầu ×0,68). Cái giá là đường dài thêm 2% và thời gian lập ×1,4. Nhưng số cặp robot có xung đột không đổi, và số vùng tăng 20%. Khi chỉ có một lối hẹp, I1 làm mất nhiều kịch bản. Đúng như thiết kế hiện tại, trường mềm là "phạt" chứ không phải "cấm", nhưng phạt nặng (cost 10, push 2) thì trong khe một lối nó hoạt động gần như cấm. Hướng sửa `soft_fallback` (lập lại không có trường mềm khi lần đầu thất bại) đang được kiểm trên map_1, xem mục sau.

### `soft_fallback`: kiểm trên map_1 (30/11/2026)

**Cách làm.** Bật cờ `soft_fallback`: nếu một lần lập có trường mềm thất bại, robot đó được lập lại một lần không có trường mềm. Cả hai lần gọi đều tính vào thời gian. Kiểm trên map_1 (map để chỉnh), không dùng map_0. Chọn 5 môi trường M5 mất nhiều ca nhất ở RQ3: flappy_10_gap2, rooms_10_gap2, narrow_20, blobs_40, flappy_20. Cấu hình còn lại giữ như RQ3. M3 và M5 chạy chung một lượt. Chạy 04:39–14:38. Kiểm tra độc lập: 905 lần chạy, 0 vi phạm. Bảng: [data/i1_fallback_map1/tables.md](data/i1_fallback_map1/tables.md).

| Môi trường | M3 thành công | M5 + fallback thành công | Độ dài vùng (M5/M3) | Thời gian lập |
|---|---|---|---|---|
| flappy_10_gap2 (80 kịch bản) | 74 | 77 | 0,773 | ×9,9 |
| rooms_10_gap2 | 104 | 100 | 0,813 | ×3,0 |
| narrow_20 | 12 | 19 | 0,822 | ×1,2 |
| blobs_40 | 57 | 76 | 0,598 | ×1,4 |
| flappy_20 | 196 | 190 | 0,574 | ×1,6 |
| **Tổng** | **443** | **462** | **0,596** [0,579; 0,612] | ×1,93 |

Đường dài thêm 4,2%, số cặp xung đột không đổi (0,996).

**Đọc bảng.**
- Fallback lấy lại toàn bộ success; tính chung còn cao hơn M3, vì lần lập lại có seed khác.
- Ở khe một lối, độ dài vùng chỉ giảm khoảng 20%, vì hai robot buộc phải đi chung khe.
- Giá phải trả là thời gian. Mỗi lần fallback, lần gọi đầu đã tiêu hết 5 s, nên thời gian lập ở flappy_10_gap2 tăng ×9,9, và M5 có 116 lần `time_total` so với 34 của M3. Có thể giảm bằng cách cho lần gọi có trường mềm giới hạn ngắn hơn; việc này để sau.

Từ kết quả này, chạy lại RQ3 trên map_0 với `soft_fallback` (thư mục `~/rrt_results/multi/i1_rq3_fb`). M3 cũng chạy lại trong cùng lượt.

### RQ3 với `soft_fallback` (map_0, 30/11–01/12/2026)

**Thiết lập.** Như RQ3 ở trên, cộng `soft_fallback`. M3 được chạy lại trong cùng lượt. Chạy từ 14:40 30/11 đến 01:07 01/12, có hai lần ngắt:
- narrow_20: canary sau map báo 1,80. Kết quả vẫn được giữ, vì chi phí mỗi vòng lặp của M3 cả map là 7,59 µs, so với 7,13 µs ở lượt RQ3 trước (+6,5%, trong ngưỡng 0,30). Ghi chú ở `ACCEPTED.txt`.
- Trước rooms_10: laptop chạy pin, còn 6%, máy chậm ×2. Lượt chạy tự dừng, rồi chạy tiếp sau khi cắm sạc.

Kiểm tra độc lập: 5559 lần chạy, 0 vi phạm. Bảng: [data/i1_fallback/tables.md](data/i1_fallback/tables.md).

| | RQ3 (không fallback) | RQ3 + `soft_fallback` |
|---|---|---|
| Thành công M3 / M5 (trên 3000) | 2729 / 2370 | 2776 / **2783** |
| Độ dài vùng | 0,478 [0,466; 0,489] | 0,521 [0,509; 0,533] |
| Vùng đối đầu | 0,684 | 0,731 |
| Tổng độ dài | 1,022 | 1,024 |
| Số vùng | 1,197 | 1,203 |
| Cặp xung đột | 0,997 | 0,997 |
| Thời gian lập | 1,375 | 2,093 [2,00; 2,20] |
| Chồng chéo TB M3 → M5 | 0,207 → 0,120 | 0,230 → 0,144 |

Success của M3 giữa hai lượt khác nhau một chút (2729 và 2776), dù cùng seed. Giới hạn 5 s tính theo đồng hồ, nên bài sát giới hạn có lúc thành công, có lúc không.

**Đọc bảng.**
- Fallback lấy lại toàn bộ success: M5 bằng M3 ở mọi môi trường (chênh ≤ 11 ca). narrow_20: M3 97, M5 108. flappy_10_gap2: M3 144, M5 138.
- Độ dài vùng chỉ tăng nhẹ, từ 0,478 lên 0,521. Lý do: tỉ số giờ tính cả những ca khe một lối mà trước đây M5 thất bại. Ở các ca đó, robot buộc đi chung khe (flappy_10_gap2: 0,873; narrow_20: 0,789). 10 môi trường có nhiều lối cho tỉ số gần như giống hệt lượt trước. blobs_40 và flappy_20 tăng (0,485 → 0,594 và 0,560 → 0,588), vì có thêm các ca khó mà lượt trước M5 thất bại.
- Giá phải trả là thời gian ×2,1. Phần lớn đến từ các khe hẹp (flappy_10_gap2 ×5,5; rooms_10_gap2 ×4,8; flappy_10_gap4 ×3,0), vì lần gọi có trường mềm thất bại đã tiêu hết 5 s. Thử cắt phần này bằng `soft_time_limit` 1 s (mục dưới) không được, vì mất luôn tác dụng của I1.

**Trả lời RQ3 (bản có fallback).** I1 + fallback giữ nguyên success của M3, cắt độ dài vùng còn khoảng một nửa và vùng đối đầu còn ×0,73, với đường dài thêm 2,4%. Đổi lại, thời gian lập gấp đôi. Số cặp robot có xung đột vẫn không đổi: I1 rút ngắn đoạn đi chung, nhưng không làm hai robot hết gặp nhau.

### `soft_time_limit` 1 s: kiểm trên map_1 (01/12/2026)

**Mục đích.** Với fallback, phần lớn thời gian tăng thêm là do lần gọi có trường mềm thất bại tiêu hết 5 s. Ý tưởng: cho lần gọi đó 1 s, hết giờ thì fallback ngay.

**Thiết lập.** Như lượt `soft_fallback` trên map_1 (5 môi trường, 880 kịch bản, cấu hình `c10_p2_r0.6`), cộng `soft_time_limit` 1.0. Kiểm tra độc lập: 869 lần chạy, 0 vi phạm. Bảng: [data/i1_fbt_map1/tables.md](data/i1_fbt_map1/tables.md).

| | `soft_fallback` | + `soft_time_limit` 1 s |
|---|---|---|
| Thành công M3 / M5 (trên 880) | 443 / 462 | 439 / 430 |
| Độ dài vùng | 0,596 [0,579; 0,612] | 0,966 [0,937; 0,995] |
| Vùng đối đầu | 0,715 | 0,975 |
| Tổng độ dài | 1,042 | 1,002 |
| Thời gian lập | 1,932 [1,83; 2,06] | 1,451 [1,40; 1,50] |
| Thất bại `time_total` M3 / M5 | 34 / 116 | 34 / 46 |

**Đọc bảng.** Thời gian giảm (×1,93 → ×1,45; flappy_10_gap2 ×9,9 → ×3,5), nhưng độ dài vùng gần như về bằng M3 (0,966), đường cũng gần như giống M3 (1,002). Lý do: với trường mềm, planner thường cần hơn 1 s mới tìm ra đường, nên phần lớn lần gọi có trường mềm hết giờ và rơi về lần lập không có trường mềm. Success của M5 cũng giảm (462 → 430): một số ca trước đây chỉ giải được khi có trường mềm. Kết luận: **không dùng `soft_time_limit`**; map 2–4 chạy với cấu hình `soft_fallback` như map_0. Cờ vẫn giữ trong code (mặc định tắt) để tái lập lượt này.


### Map 2–4: RQ3 + `soft_fallback` trên ba bản đồ khác (01–05/12/2026)

**Thiết lập.** Như map_0: M3 và M5 + `soft_fallback`, cấu hình `c10_p2_r0.6`, chạy xen kẽ, cùng seed, cả hai rút gọn. Không chỉnh tham số sau khi xem map_0. Kết quả ghi vào cùng thư mục `~/rrt_results/multi/i1_rq3_fb/results` (map_0 đã có, bị bỏ qua). flappy_10_gap4/map_4 bị chia cắt, chỉ sinh được 80 kịch bản, nên tổng là 8.880 kịch bản cho map 2–4.

**Máy chậm và chạy lại.** Chạy từ 10:29 01/12 đến 04:19 05/12. Canary đánh dấu chậm 6 kết quả, các bản đồ đó được chạy lại:
- laptop chạy pin (01:03, 01:17 và 10:02 ngày 02/12): flappy_10_gap6/map_3 (hai lần), flappy_20/map_2;
- cắm sạc nhưng máy vẫn chậm (15:40 02/12, 08:20 03/12): flappy_20/map_3 (hai lần). Cả ngày 03/12 máy chậm ×3,5–7,5 dù cắm sạc và đặt Best performance, canary chặn trước khi vào bản đồ; khởi động lại laptop thì về bình thường (canary 1,04);
- đêm 03–04/12 sạc bị tuột, máy hết pin giữa flappy_20/map_4 (canary sau map 2,01; chi phí mỗi vòng của M3 ở phần năm cuối 27,0 µs, so với 12–15 µs ở map_2 và map_3).

Từ lúc khởi động lại, mọi canary nằm trong 0,94–1,04. Các file `*_result.slow.*.json` được giữ để đối chiếu, không dùng. Lần chạy lại tự động bằng `run_i1_rq3fb_loop.ps1` (ngoài repo): chờ cắm sạc ổn định, chạy lại tối đa 8 lần.

Kiểm tra độc lập trên cả map 0, 2, 3, 4: 21.113 lần chạy, 0 vi phạm, đường gần vật cản nhất cách 0,356 m.

**Bảng.** Tỉ số M5 / M3, CI 95% bootstrap theo kịch bản. Bảng đầy đủ: [data/i1_fallback_all](data/i1_fallback_all/tables.md) (gộp map 0, 2, 3, 4), [data/i1_fallback_maps234](data/i1_fallback_maps234/tables.md), từng map ở [map2](data/i1_fallback_map2/tables.md), [map3](data/i1_fallback_map3/tables.md), [map4](data/i1_fallback_map4/tables.md).

| | map_0 | map_2 | map_3 | map_4 | Gộp 0, 2, 3, 4 |
|---|---|---|---|---|---|
| Kịch bản | 3000 | 3000 | 3000 | 2880 | 11.880 |
| Success M3 / M5 | 2776 / 2783 | 2737 / 2765 | 2603 / 2651 | 2378 / 2420 | 10.494 / 10.619 |
| Độ dài vùng | 0,521 | 0,553 | 0,534 | 0,477 | 0,525 [0,518; 0,531] |
| Vùng đối đầu | 0,731 | 0,740 | 0,724 | 0,656 | 0,717 [0,707; 0,728] |
| Tổng độ dài | 1,024 | 1,024 | 1,025 | 1,021 | 1,024 [1,023; 1,025] |
| Số vùng | 1,203 | 1,225 | 1,229 | 1,149 | 1,205 [1,198; 1,212] |
| Cặp xung đột | 0,997 | 1,000 | 1,001 | 0,999 | 0,999 [0,997; 1,001] |
| Thời gian lập | 2,093 | 2,016 | 1,823 | 1,697 | 1,926 [1,885; 1,973] |
| Chồng chéo TB M3 → M5 | 0,230 → 0,144 | 0,238 → 0,150 | 0,241 → 0,148 | 0,206 → 0,124 | 0,230 → 0,142 |

**Đọc bảng.**
- Kết quả map_0 lặp lại trên cả ba bản đồ mới: độ dài vùng 0,48–0,55, đường +2,1–2,5%, cặp xung đột không đổi.
- Success: M5 nhỉnh hơn M3 ở mọi map (gộp 89,4% so với 88,3%). Kiểu thất bại khác nhau: M3 hết 5 s ở một lần lập 1.372 lần (M5 814); M5 vượt 60 s cho cả N robot 447 lần (M3 14), vì lần lập có trường mềm thất bại rồi lập lại.
- Theo môi trường (gộp): độ dài vùng 0,39–0,62 ở 12 môi trường; cao hơn ở narrow_20 (0,691), rooms_10_gap2 (0,707), flappy_10_gap2 (0,908), nơi robot buộc đi chung khe. Thời gian ×1,07–1,62 ở 11 môi trường, ×1,99 ở narrow_20, ×3,3–4,9 ở khe hẹp (flappy_10_gap4, rooms_10_gap2, flappy_10_gap2).
- Theo N: độ dài vùng 0,48 (N = 2) đến 0,53 (N = 16); thời gian ×1,40 đến ×2,06.
- Thời gian gộp ×1,93, thấp hơn map_0 (×2,09); map_0 là map nặng nhất về thời gian.

**Kết luận RQ3 (cuối giai đoạn 1).** Trên 4 bản đồ × 15 môi trường, I1 + fallback giữ success ngang M3, cắt độ dài vùng giao nhau còn khoảng một nửa và vùng đối đầu còn khoảng ba phần tư, đường dài thêm 2,4%, đổi lại thời gian lập ×1,9. Số cặp robot có xung đột không đổi, nên giai đoạn 2 vẫn cần.

**Hình minh hoạ (map_0, vẽ ngày 05/12).** Mỗi hình đặt M3 (trái) cạnh M5 (phải) trên cùng một kịch bản. Đoạn đỏ đậm là đường nằm trong vùng giao nhau. Ví dụ được chọn từ các kịch bản M5 cắt độ dài vùng mạnh nhất (`pick_demo.py`, ngoài repo: N = 4 hoặc 8, cả hai thành công, độ dài vùng M3 ≥ 20 m), nên đây là trường hợp rõ nhất, không phải điển hình (tỉ số trung bình 0,525). Vẽ bằng `plot_multi_paths.py`.
- [blobs_20, kịch bản 100 (parallel), N = 8](figures/m3_vs_m5_blobs_20_100.png): phần đường nằm trong vùng 19,1% → 4,3%; cặp xung đột 13 → 9; đường 1894 → 1730 m. Nên dùng hình này cho slide.
- [flappy_10, kịch bản 95 (parallel), N = 4](figures/m3_vs_m5_flappy_10_95.png): M3 cho các robot đi chung một hành lang dài (46,5%); M5 tách đường ra (8,8%), nhưng vẫn 32 vùng trong 6 cặp vì phải qua cùng các khe. Hình này giải thích vì sao số cặp xung đột không giảm.
- [rooms_10, kịch bản 109 (parallel), N = 8](figures/m3_vs_m5_rooms_10_109.png): 15,1% → 3,1%; đường gần như không đổi (1494 → 1496 m).

## Giai đoạn 2: thứ tự qua vùng và sửa deadlock, thử trên map_0 (06/12/2026)

**Thiết lập.** `coordinate_multi.py` (thiết kế ở HUONG_DAN, mục 5.6), chạy trên đường đã lưu của lượt RQ3 + fallback (`~/rrt_results/multi/i1_rq3_fb`, map_0, 15 môi trường), chỉ các lần chạy thành công: M3 2776, M5 2783. Tham số: `eps` = 0,2 m, v_max = 1 m/s, sửa deadlock bằng đổi thứ tự (tối đa 200 lần lập lịch), kiểm tra độc lập mỗi 0,05 s. Chạy 15 tiến trình song song trong 6 phút 39 giây.

**Deadlock với thứ tự mặc định** (robot tới vùng trước thì đi trước):

| | M3 | M5 |
|---|---|---|
| Kịch bản | 2776 | 2783 |
| Có deadlock | 166 (6,0%) | 44 (1,6%) |
| Theo N = 2 / 4 / 8 / 16 | 0 / 2 / 27 / 137 | 0 / 1 / 6 / 37 |
| Sửa được bằng đổi thứ tự | 159 | 43 |
| Chưa sửa được | 7 | 1 |
| Ràng buộc điểm đầu/đích ngược nhau | 0 | 0 |

- Deadlock nhiều nhất ở flappy (11–30 trên 200 kịch bản với M3) và narrow_10. Ở blobs và rooms chỉ 1–8.
- Đổi thứ tự thường gỡ được sau 3 lần lập lịch (trung vị). Nhiều nhất phải đổi 25 vùng (M3) và 13 vùng (M5).
- 8 kịch bản chưa gỡ được đều có N = 16, ở narrow_20, flappy_10_gap2 và flappy_10_gap4. Những kịch bản này cần lập lại đường (phần còn lại của B2).
- Kiểm tra độc lập trên 5.551 kế hoạch: không có va chạm. Khoảng cách nhỏ nhất giữa hai robot là 0,5993 m, ngưỡng va chạm là 0,5 m. Có 6 kế hoạch xuống dưới D = 0,6 m, nhưng chỉ dưới 1 mm, đúng cỡ sai số do lấy mẫu vùng (khoảng 2 mm, xem `conflict_zones.h`).

**Gợi ý cho RQ5, chưa phải kết quả.** Trung bình trên các kịch bản lập được kế hoạch, theo từng môi trường:
- Tổng thời gian chờ của M5 thấp hơn M3 nhiều lần, ví dụ flappy_10: 199 s so với 1111 s.
- Makespan so với lúc đi không chờ: M5 ×1,00–1,15, M3 ×1,02–1,35.

Các số này chưa ghép cặp: M3 và M5 không thành công trên đúng cùng một tập kịch bản. Thí nghiệm RQ5 (2.4) sẽ so ghép cặp, có CI, trên map 0, 2, 3, 4, và có thêm baseline chạy theo giờ cố định.

## RQ5: giai đoạn 2 trên đường của M3 và M5, map 0, 2, 3, 4 (06/12/2026)

**Thiết lập.** Dùng `coordinate_multi.py` với cấu hình mặc định:
- `eps` = 0,2 m, v_max = 1 m/s;
- sửa deadlock bằng đổi thứ tự, không được thì dùng thứ tự ưu tiên chung (`flip+priority`);
- kiểm tra độc lập mỗi 0,05 s;
- robot bị trễ: mỗi robot dừng một lần với xác suất 0,5, lâu U(0, 20) s.

Đầu vào là mọi lần chạy thành công của lượt RQ3 + fallback trên map 0, 2, 3, 4: M3 10.494, M5 10.619. Map_1 không dùng vì là map chỉnh tham số, giống RQ3. Chạy 10 tiến trình song song, mất 117 s. Bảng đầy đủ: [data/rq5](data/rq5/tables.md). Phân tích bằng `analyze_rq5.py`: ghép cặp theo kịch bản, tỉ số của tổng, CI 95% bootstrap.

Thí nghiệm này chạy trước buổi họp GVHD. Nếu GVHD đổi phạm vi thì chạy lại mất khoảng 2 phút.

**Lập kế hoạch.**
- Mọi lần chạy đều ra kế hoạch: 21.113/21.113. Không gặp trường hợp ràng buộc điểm đầu, điểm đích ngược nhau.
- Deadlock với thứ tự mặc định: M3 560 (5,3%), M5 165 (1,6%). Đổi thứ tự gỡ được 545 và 164. Thứ tự ưu tiên chung gỡ nốt 15 và 1 kịch bản còn lại.
- Kiểm tra độc lập: không có va chạm. Khoảng cách nhỏ nhất giữa hai robot là 0,5986 m. Va chạm là dưới 0,5 m; vùng được tính với D = 0,6 m.

**So M5 với M3** (10.214 cặp, tỉ số M5 / M3):

| | Gộp | N = 2 | N = 4 | N = 8 | N = 16 |
|---|---|---|---|---|---|
| Deadlock M3 / M5 | 509 / 134 | 0 / 0 | 4 / 3 | 93 / 17 | 412 / 114 |
| Tổng thời gian chờ | 0,193 [0,184; 0,202] | 0,375 | 0,259 | 0,196 | 0,189 |
| Makespan | 0,920 [0,915; 0,924] | 0,999 | 0,988 | 0,929 | 0,798 |
| Sum of costs | 0,896 [0,890; 0,902] | 1,000 | 0,991 | 0,947 | 0,836 |
| Thời gian chờ / sum of costs, M3 → M5 | 15,3% → 3,3% | 0,8% → 0,3% | 3,0% → 0,8% | 9,2% → 1,9% | 23,1% → 5,2% |
| Makespan / khi không chờ, M3 → M5 | 1,129 → 1,021 | 1,010 → 1,004 | 1,036 → 1,009 | 1,120 → 1,020 | 1,353 → 1,052 |

- Kết quả giống nhau trên cả 4 bản đồ: thời gian chờ ×0,17–0,23, makespan ×0,91–0,93.
- Theo môi trường, thời gian chờ ×0,13–0,36 ở 14/15 môi trường; makespan giảm mạnh nhất ở flappy (×0,77–0,82).
- Ngoại lệ là flappy_10_gap2, môi trường chỉ có một khe một lối: thời gian chờ ×0,87 [0,75; 1,00], makespan ×0,99. Ở đây robot buộc đi chung khe, nên I1 không tách được (RQ3: độ dài vùng chỉ còn ×0,91 ở môi trường này).
- Đường của M5 dài hơn 2,4%, nhưng sum of costs vẫn giảm 10%, vì thời gian chờ giảm nhiều hơn phần đường dài thêm.

**Đổi thời gian lập lấy thời gian chạy.** Đây là số cho câu hỏi GVHD về thời gian lập ×1,9. Trung bình mỗi kịch bản, ở v_max = 1 m/s:

| | Gộp | N = 2 | N = 4 | N = 8 | N = 16 |
|---|---|---|---|---|---|
| Thời gian lập của M3 | 1,75 s | 0,71 | 1,22 | 2,12 | 3,24 |
| M5 lập lâu hơn | 1,62 s | 0,29 | 1,01 | 2,13 | 3,43 |
| Makespan của M3 | 389 s | 312 | 350 | 403 | 511 |
| M5 rút makespan | 31,3 s | 0,3 | 4,3 | 28,6 | 103,6 |

- Khi N ≥ 8, phần lập lâu thêm nhỏ hơn phần makespan rút được 10–30 lần.
- Khi N = 2, hai phần ngang nhau.
- Số giây rút được tỉ lệ nghịch với v_max: ở 5 m/s, N = 8 vẫn rút được khoảng 5,7 s, so với 2,1 s lập lâu thêm.

**Robot bị trễ** (số kịch bản có hai robot gần nhau dưới 0,5 m, trên 10.214 cặp):

| Cách chạy | M3 | M5 |
|---|---|---|
| Theo kế hoạch, không trễ | 0 | 0 |
| Theo thứ tự, có trễ | 0 | 0 |
| Theo giờ cố định, có trễ | 2452 (24%) | 2336 (23%) |
| Không phối hợp | 4182 (41%) | 3776 (37%) |

- Chạy theo thứ tự không bao giờ va chạm, đúng như thiết kế: robot chỉ vào vùng khi robot trước đã ra, nên trễ chỉ làm chờ lâu hơn. Sum of costs khi có trễ, M5 / M3: 0,898.
- Chạy theo giờ cố định thì va chạm ở khoảng một phần tư số kịch bản. Tỉ lệ tăng theo N: M3 có 46, 215, 680, 1511 kịch bản va chạm ở N = 2, 4, 8, 16. Với M5, cách này cũng gần như hỏng như M3.
- Vậy phần thứ tự (ADG) mới giữ được an toàn; I1 làm cho kế hoạch nhanh hơn.

**Kết luận RQ5.**
- Đường ít chồng chéo hơn (M5) cho kế hoạch tốt hơn:
  - ít deadlock hơn 3,8 lần;
  - thời gian chờ còn 1/5;
  - makespan −8%, ở N = 16 là −20%;
  - sum of costs −10%.
- Lợi ích tăng theo N. Nó lớn hơn nhiều phần thời gian lập tăng thêm, trừ khi N = 2.
- Thực thi phải theo thứ tự; chạy theo giờ cố định không an toàn khi robot bị trễ.
- Giả thuyết RQ5 ở mục 6 của HUONG_DAN ("thời gian chờ và makespan giảm, ít deadlock hơn") đúng.

**Hình động (06/12).** Cùng một kịch bản: flappy_10_gap4/map_0, kịch bản 142, kiểu crossing, 8 robot. Đây là kịch bản có makespan chênh nhiều nhất giữa hai phương pháp, không phải kịch bản điển hình.
- [sim_m3_vs_m5_flappy_10_gap4_142.gif](figures/sim_m3_vs_m5_flappy_10_gap4_142.gif): M3 và M5 chạy cùng đồng hồ. Với M3, các robot đi chung một hành lang và xếp hàng ở các khe: chờ tổng 1194 s, makespan 819 s. Với M5, các robot tách nhiều lối: chờ tổng 5 s, makespan 444 s.
- [sim_delays_m3_flappy_10_gap4_142.gif](figures/sim_delays_m3_flappy_10_gap4_142.gif): cùng các đường M3, 4 robot bị dừng 12–19 s. Chạy theo thứ tự thì không va chạm. Chạy theo giờ cố định thì hai robot va chạm ở khe dưới.

Hai hình vẽ bằng `animate_multi_plan.py`. Xem trên RViz bằng `rviz_multi_plan.py`, cách chạy ở HUONG_DAN mục 7.

## Thứ tự qua vùng tốt hơn: tìm kiếm cục bộ (07/12/2026)

**Thiết lập.** Như mục RQ5, thêm `--improve local`:
- leo đồi trên thứ tự, chỉ thử đổi ở những vùng có robot phải chờ;
- chi phí là sum of costs;
- tối đa 300 lần lập lịch cho mỗi lần chạy.

Thiết kế ở HUONG_DAN, mục 5.6. Chạy trên map 0, 2, 3, 4, 21.113 lần chạy, 10 tiến trình, mất 21 phút; không có tìm kiếm thì mất 2 phút. Bảng: [data/rq5_ls](data/rq5_ls/tables.md). Tham số được đặt trước. Lần thử đầu trên flappy_10_gap4/map_0 chỉ để đo tốc độ, không chỉnh gì theo kết quả.

**Kế hoạch sau tìm kiếm so với thứ tự ban đầu** (thứ tự ban đầu là "ai tới trước đi trước" cộng bước sửa deadlock):

| Sau / trước | M3 | M5 |
|---|---|---|
| Tổng thời gian chờ | 0,723 [0,715; 0,731] | 0,659 [0,647; 0,670] |
| Sum of costs | 0,958 [0,956; 0,959] | 0,989 [0,988; 0,989] |
| Makespan | 0,973 [0,971; 0,974] | 0,994 [0,993; 0,994] |
| Sum of costs khi N = 2 / 4 / 8 / 16 | 0,998 / 0,990 / 0,963 / 0,942 | 0,999 / 0,997 / 0,992 / 0,983 |
| Số lần chạy có đổi thứ tự | 3992 / 10.214 | 2944 / 10.214 |
| Chạm giới hạn 300 lần | 1148 (1045 ở N = 16) | 665 |

- Theo môi trường, sum of costs của M3 giảm nhiều nhất ở flappy (×0,92–0,94) và narrow_10 (×0,95), ít nhất ở rooms và blobs (×0,97–0,98). M5 giảm ít hơn ở mọi môi trường (×0,95–1,00), vì đường M5 vốn đã ít phải chờ.
- Kiểm tra độc lập: không có va chạm, khoảng cách nhỏ nhất 0,5988 m. Khi có trễ, chạy theo thứ tự vẫn không va chạm.

**Giới hạn 300 lần.** Chạy lại map_0 với giới hạn 1000 lần, sum of costs sau / trước:

| | N = 8 | N = 16 | Tất cả N |
|---|---|---|---|
| M3, 300 lần | 0,961 | 0,937 | 0,953 |
| M3, 1000 lần | 0,960 | 0,908 | 0,937 |
| M5, 300 lần | 0,988 | 0,982 | 0,987 |
| M5, 1000 lần | 0,988 | 0,975 | 0,983 |

Với 1000 lần vẫn còn 180 (M3) và 91 (M5) lần chạy chạm giới hạn, đều ở N = 16. Vậy khi N = 16, tìm kiếm còn lợi nữa nếu cho chạy lâu hơn; với N ≤ 8 thì 300 lần là đủ. Số chính vẫn dùng 300 lần như đã đặt trước.

**RQ5 sau tìm kiếm cục bộ** (cả hai phương pháp đều được tìm kiếm, M5 / M3):
- thời gian chờ 0,176 [0,166; 0,185];
- makespan 0,940 [0,935; 0,944], ở N = 16 là 0,832;
- sum of costs 0,925 [0,920; 0,931].

Khoảng cách giữa M5 và M3 hẹp lại so với lúc chưa tìm kiếm (makespan 0,920, sum 0,896), nhưng M5 vẫn tốt hơn rõ.

**Kết luận.**
- Tìm kiếm cục bộ giảm thời gian chờ khoảng 30% cho cả hai phương pháp. Sum of costs giảm 4% với M3, 1% với M5. Lợi nhất khi nhiều robot và ở khe hẹp.
- Đổi thứ tự không thay được việc lập đường tốt. M3 sau tìm kiếm vẫn kém M5 chưa tìm kiếm: makespan của M3 chỉ giảm ×0,973, trong khi M5 so với M3 là ×0,920.
- Hai cải tiến cộng được với nhau: M5 + tìm kiếm là tốt nhất.

## Độ nhạy theo mức trễ (07/12)

Chạy lại `coordinate_multi.py` trên map 0, 2, 3, 4 với ba mức trễ thêm, chỉ đổi `--delay-p` và `--delay-max`; code không đổi. Mức chính (p = 0,5, d_max = 20 s) là kết quả RQ5 ở trên. Số va chạm tính trên mọi lần chạy có kế hoạch (M3 10.494, M5 10.619), nên khác chút với bảng RQ5 (tính trên 10.214 cặp).

| Mức trễ | Chạy theo thứ tự: va chạm | Chạy theo giờ cố định: va chạm M3 / M5 | Sum of costs tăng thêm / tổng thời gian dừng, M3 / M5 | Makespan có trễ / không trễ | M5 / M3 sum of costs có trễ | Bảng |
|---|---|---|---|---|---|---|
| p = 0,5, d_max = 5 s | 0 | 2103 (20,0%) / 2046 (19,3%) | 1,23 / 1,12 | ×1,004 | 0,896 [0,890; 0,902] | [p05_d5](data/rq5_delay_p05_d5/tables.md) |
| p = 0,5, d_max = 20 s | 0 | 2579 (24,6%) / 2489 (23,4%) | 1,37 / 1,34 | ×1,018 | 0,898 | [rq5](data/rq5/tables.md) |
| p = 0,5, d_max = 60 s | 0 | 3175 (30,3%) / 2684 (25,3%) | 1,64 / 1,71 | ×1,07 / ×1,08 | 0,907 [0,901; 0,913] | [p05_d60](data/rq5_delay_p05_d60/tables.md) |
| p = 1, d_max = 20 s | 0 | 3440 (32,8%) / 3313 (31,2%) | 1,34 / 1,27 | ×1,035 | 0,898 | [p10_d20](data/rq5_delay_p10_d20/tables.md) |

**Kết luận.**
- Chạy theo thứ tự không va chạm ở mọi mức; khoảng cách nhỏ nhất vẫn 0,5986 m.
- Chạy theo giờ cố định không an toàn kể cả khi trễ nhỏ: trễ tối đa 5 s đã gây va chạm ở 1/5 số lần chạy.
- Trễ lan sang robot khác nhưng có chừng: mỗi giây một robot dừng làm tổng thời gian tăng 1,1–1,7 s.
- Lợi thế của M5 gần như không đổi theo mức trễ (sum of costs ×0,90–0,91).
