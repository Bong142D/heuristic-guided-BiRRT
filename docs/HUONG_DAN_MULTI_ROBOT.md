# Hoạch định đường đi đa robot trên bản đồ tĩnh dựa trên RRT-FConnect

Tài liệu định hướng cho giai đoạn đa robot của đồ án *Hoạch định đường đi đa robot dựa vào lấy mẫu có định hướng*.

Bản 04/11/2026 thay cho bản 29/10. Phần đa robot được chia thành hai giai đoạn, làm lần lượt:

- **Giai đoạn 1, đang làm: path planning trên bản đồ tĩnh.** Tìm N đường đi hình học và các vùng giao nhau giữa chúng. Chưa có thời gian hay vận tốc. Các đường **được phép đi gần nhau**.
- **Giai đoạn 2, làm sau: phối hợp.** Xếp thứ tự qua vùng giao nhau, đặt thời gian chờ và vận tốc, dựa trên đầu ra của giai đoạn 1.

Tài liệu trả lời:
1. Phạm vi và bài toán là gì (mục 1).
2. Đánh giá bằng tiêu chí nào (mục 2), trên những kịch bản nào (mục 3).
3. Các hướng đã có và hướng đồ án chọn (mục 4–5).
4. Câu hỏi nghiên cứu, thiết kế và thí nghiệm (mục 6–8).
5. **Làm gì tiếp theo, theo thứ tự nào, sửa ở đâu trong code, khi nào coi là xong** (mục 9). Những điểm nhóm cần chốt nằm ở mục 10.

**Bắt đầu từ đâu:** bảng theo dõi của giai đoạn 1 ở mục 9.

**Cách đọc chứng cứ.** Mỗi khẳng định về công trình khác có số tham khảo `[n]`, danh sách ở mục 11:
- ✓: đã đối chiếu với tóm tắt hoặc nội dung bài.
- ~: chỉ xác nhận được thông tin thư mục, hoặc qua nguồn thứ cấp. Cần đọc bản gốc trước khi trích trong báo cáo.

Số liệu single robot của đồ án lấy từ lần 9 trong [KET_QUA_REPRODUCE.md](KET_QUA_REPRODUCE.md). Code single robot: [HUONG_DAN_RRT-FConnect.md](HUONG_DAN_RRT-FConnect.md). Lệnh chạy: mục 7 của [HowToRunCode.md](HowToRunCode.md).

**Mục lục**
0. [Đọc nhanh: phần multi robot từ đầu tới giờ](#0-đọc-nhanh-phần-multi-robot-từ-đầu-tới-giờ)
1. [Bài toán](#1-bài-toán)
2. [Tiêu chí đánh giá](#2-tiêu-chí-đánh-giá)
3. [Kịch bản và phân loại thất bại](#3-kịch-bản-và-phân-loại-thất-bại)
4. [Các hướng đã có](#4-các-hướng-đã-có)
5. [Hướng của đồ án](#5-hướng-của-đồ-án)
6. [Câu hỏi nghiên cứu](#6-câu-hỏi-nghiên-cứu)
7. [Thiết kế kỹ thuật](#7-thiết-kế-kỹ-thuật)
8. [Thiết kế thí nghiệm](#8-thiết-kế-thí-nghiệm)
9. [Hướng dẫn làm tiếp và bảng theo dõi](#9-hướng-dẫn-làm-tiếp-và-bảng-theo-dõi)
10. [Câu hỏi cần chốt](#10-câu-hỏi-cần-chốt)
11. [Tài liệu tham khảo](#11-tài-liệu-tham-khảo)

---

## 0. Đọc nhanh: phần multi robot từ đầu tới giờ

Mục này kể lại toàn bộ phần multi robot theo thứ tự: bài toán, chương trình chạy ra sao, mỗi bước dùng thuật toán gì và nằm ở file nào, đã làm gì và đạt được gì, rồi làm gì tiếp. Các mục 1–11 giữ phần chi tiết và lập luận. Cập nhật 22/11/2026.

### 0.1. Bài toán trong một đoạn

Có một bản đồ 200 × 200 m (lưới ô 0,5 m) và N robot hình tròn, bán kính r = 0,25 m. Mỗi robot có điểm đầu và điểm đích. **Giai đoạn 1** (đang làm) tìm cho mỗi robot một đường đi tránh vật cản, rồi chỉ ra **vùng giao nhau**: những đoạn mà hai đường đi cách nhau dưới D = 2r + lề 0,1 m = **0,6 m**. Ở đó hai robot có thể đụng nhau nếu đi qua cùng lúc. Giai đoạn 1 chưa có thời gian hay vận tốc. **Giai đoạn 2** (làm sau) mới quyết định robot nào qua vùng trước, ai chờ, chờ bao lâu.

Hai đường được phép đi gần nhau. Mục tiêu là lập nhanh, đường ngắn, **ít vùng giao nhau**, vì mỗi vùng là một việc giai đoạn 2 phải xử lý. Planner dùng cho từng robot là RRT-FConnect, phương pháp của paper chính, đã reproduce ở phần single robot.

### 0.2. Chương trình chạy ra sao

```
generate_multi_scenarios.py      sinh kịch bản: điểm đầu/đích cho N robot, kiểm tra có lời giải
        │  scenarios/<env>/map_K.json
        ▼
run_multi_experiments.py         mỗi bản đồ một lần roslaunch; bỏ qua bản đồ đã xong; --canary đo tốc độ máy
        │
        ▼
multi_robot_node (C++)           với mỗi kịch bản, mỗi phương pháp M0–M4, mỗi robot:
        │                          khôi phục bản đồ → chặn ô (tuỳ phương pháp) → BFS → planner → [rút gọn I3]
        │                        rồi tìm vùng giao nhau giữa mọi cặp đường, ghi JSON
        │  results/<env>/map_K_result.json
        ▼
check_multi_paths.py             kiểm tra độc lập bằng hình học riêng: đúng đầu/đích, cách vật cản,
        │                        có vùng ⇔ hai đường gần hơn D, giữ chỗ, M4 tách hẳn
        ▼
report_multi_results.py,         bảng, CI bootstrap, hình
analyze_shortcut.py, plot_multi_paths.py
```

### 0.3. Từng bước: làm gì, thuật toán gì, ở đâu

**(1) Bản đồ cho robot có kích thước.** Planner coi robot là một điểm. Để một điểm đi được mà robot thật không đụng vật cản, ta **nới vật cản** thêm D/2 = 0,3 m.
- `OccMap::inflateXY` ([occ_map.cpp](../src/occ_grid/src/occ_map.cpp)) chặn mọi ô có hình vuông cách hình vuông của một ô vật cản dưới 0,3 m. Như vậy mọi điểm trong ô còn trống đều cách vật cản ít nhất 0,3 m, không cần cộng bù sai số lưới.
- `saveBase` lưu bản đồ đã nới; `restoreBase` khôi phục trước mỗi lần gọi planner.
- `blockDisc` và `blockPath` chặn thêm ô quanh một điểm hoặc một đường. Một ô bị chặn khi khoảng cách chính xác từ đoạn thẳng tới hình vuông của ô nhỏ hơn D (cắt đoạn theo Liang–Barsky, rồi xét đầu mút và góc ô).
- `connectedXY` là BFS 4 hướng trên lưới, dùng để biết còn lối từ đầu tới đích không trước khi gọi planner. RRT không tự biết bài vô nghiệm, nên nếu không có BFS nó sẽ chạy tới hết giới hạn thời gian.
- Mọi hàm này chỉ sửa mảng `occupancy_buffer_`, nên planner hỏi bản đồ (`isStateValid`) như cũ và tự "thấy" phần bị chặn.

**(2) Planner.** Có hai planner:
- RRT-Connect: [brrt.h](../src/path_finder/include/path_finder/brrt.h), baseline.
- RRT-FConnect: [SOF_brrt_simple_case3.h](../src/path_finder/include/path_finder/SOF_brrt_simple_case3.h), cấu hình `paper_table1_final.json`. Thuật toán giữ nguyên, chỉ thêm ba thứ:
  - **seed cố định**, để cùng seed ra cùng đường. Seed của robot k là `1 + 1000003·scenario + 10007·trial + 101·k + 7·lần thử`, giống nhau cho mọi phương pháp;
  - **giới hạn thời gian** 5 s mỗi lần gọi, 60 s cho cả N robot;
  - **giải phóng cây kd** sau mỗi lần gọi, vì code cũ rò bộ nhớ.

**(3) Các phương pháp.** Tất cả nằm trong `runOne` của [multi_robot_node.cpp](../src/path_finder/src/multi_robot_node.cpp). Tên trong dữ liệu là `<planner>+<chế độ>`.

| Mã | Tên | Cách làm |
|---|---|---|
| M0 | `connect+independent` | Mỗi robot tự lập đường bằng RRT-Connect, không biết robot khác |
| M1 | `fconnect+independent` | Như M0, dùng RRT-FConnect |
| M2 | `connect+reserve` | M0 + **giữ chỗ**: khi lập cho robot k, chặn đĩa bán kính D quanh điểm đầu và đích của mọi robot khác, để không đường nào đi qua chỗ robot khác đang đứng. Nếu chặn làm robot k hết lối thì bỏ giữ chỗ cho riêng robot đó (`reserve_dropped`) |
| M3 | `fconnect+reserve` | M1 + giữ chỗ. **Phương pháp chính** |
| M4 | `fconnect+separated` | Giữ chỗ, và đường đã lập của robot trước được chặn như vật cản với bề rộng D, nên các đường **tách hẳn nhau**. Lập robot có đường thẳng ngắn trước. Robot nào bị chặn hết lối thì đưa lên đầu rồi lập lại, tối đa N + 1 lần. Không cần giai đoạn 2, nhưng hay thất bại |
| M5 | `fconnect+aware` | M3 + **I1**: đường của các robot đã lập là "vật cản mềm" cho robot sau (bước 6b). Lập theo thứ tự `--order` |
| M7 | M3 + `--shortcut` | M3 rồi rút gọn đường (I3, bước 6) |

Mọi phương pháp chạy xen kẽ trên cùng kịch bản với cùng seed, để sự thay đổi tốc độ máy ảnh hưởng đều lên tất cả.

**(4) Kịch bản.** [generate_multi_scenarios.py](../generate_multi_scenarios.py) sinh 5 loại kịch bản:
- `random_50`, `random_150`: điểm ngẫu nhiên, đầu và đích cách nhau ≥ 50 hoặc 150 m;
- `parallel`: đi từ dải dưới lên dải trên, cùng thứ tự trái phải;
- `crossing`: như `parallel` nhưng đích đảo thứ tự, nên các đường buộc phải cắt nhau;
- `swap`: như `parallel` nhưng xen kẽ robot đi ngược chiều, nên có vùng đối đầu.

Mỗi kịch bản được kiểm tra khi sinh: điểm nằm trong ô trống, các điểm cách nhau đủ xa, và từng robot vẫn còn lối khi giữ chỗ cho mọi robot khác (BFS). Thí nghiệm dùng N = 2, 4, 8, 16 trên 15 môi trường × 5 bản đồ (mục 3).

**(5) Tìm vùng giao nhau.** `findConflictZones` trong [conflict_zones.h](../src/path_finder/include/path_finder/multi/conflict_zones.h); điểm trên đường đặt bằng `resample` trong [path_utils.h](../src/path_finder/include/path_finder/multi/path_utils.h). Với mỗi cặp đường A, B:
1. **Đặt điểm** dọc mỗi đường cách nhau 0,1 m, **cộng tất cả các đỉnh** của đường (từ 22/11; trước đó bỏ đỉnh, xem mục 8, "Sửa lỗi bỏ sót vùng").
2. Bỏ qua cặp mà hai hình chữ nhật bao cách nhau quá D.
3. Với mỗi điểm của A, tìm các điểm của B cách nó dưới D. Bảng băm theo ô cỡ D nên chỉ phải xét 9 ô quanh điểm.
4. Các điểm liên tiếp của A có "hàng xóm" trên B tạo thành một **đoạn**. Hai đoạn cách nhau dưới D trên cả hai đường thì gộp lại, để một robot đi đan theo mép đường kia chỉ tính một vùng.
5. Mỗi vùng ghi:
   - khoảng `[vào, ra]` (tính bằng độ dài dọc đường) trên A và trên B;
   - khoảng cách nhỏ nhất;
   - điểm đầu hoặc đích nào nằm trong vùng;
   - chiều đi. Chỉ xét chiều khi vùng dài ≥ 5D, tức hai đường đi song song chứ không chỉ cắt qua. Khi đó dùng tương quan giữa vị trí trên A và vị trí tương ứng trên B: > 0,5 là cùng chiều, < −0,5 là đối đầu, còn lại là cắt nhau.
6. **Bước bảo đảm** `vertexGuard` (từ 22/11): lấy từng đỉnh của đường này đo chính xác tới các đoạn thẳng của đường kia. Hai đường không cắt nhau luôn gần nhau nhất tại một đỉnh, nên mọi chỗ gần hơn D đều được tìm ra. Chỗ nào bước 3 bỏ sót thì được thêm thành vùng, hoặc nới vùng bên cạnh.

`summarizeZones` tính số liệu cho từng lần chạy:
- số vùng;
- số cặp robot có vùng;
- tổng độ dài vùng;
- **tỉ lệ chồng chéo**: phần độ dài đường nằm trong ít nhất một vùng, chia cho tổng độ dài. Chỗ nằm trong nhiều vùng chỉ đếm một lần.

Kiểm thử ở [test_multi_zones.cpp](../src/path_finder/test/test_multi_zones.cpp).

**(6) Rút gọn đường (I3, cờ `--shortcut`).** `shortcutPath` trong [shortcut.h](../src/path_finder/include/path_finder/multi/shortcut.h):
- Đứng ở một đỉnh, xét các đỉnh phía sau. Nhớ đỉnh xa nhất mà đoạn thẳng tới nó còn trống, rồi nhảy tới đó. Một đoạn bị chặn chưa làm dừng việc xét ngay: còn xét thêm tới 10 đỉnh, vì đoạn dài hơn có thể đi vòng qua góc mà đoạn ngắn hơn bị cắt.
- Lặp lại cả đường tới khi không bỏ được đỉnh nào nữa, tối đa 10 lượt.

Đoạn thẳng được kiểm tra bằng `segmentFreeXY`: duyệt đúng từng ô mà đoạn đi qua (Amanatides–Woo). Khi đoạn đi qua đúng góc ô thì xét cả hai ô bên cạnh. Không dùng `isSegmentValid` của bản đồ, vì hàm đó sai với đoạn dài (mục 5.5). Rút gọn chạy ngay sau planner, trên đúng bản đồ của robot đó, nên ở M4 robot sau tránh đường đã rút gọn. Kiểm thử ở [test_multi_shortcut.cpp](../src/path_finder/test/test_multi_shortcut.cpp).

**(6b) Planner biết đường của robot khác (I1, mode `aware`).** Lập lần lượt theo `--order` (`index`, `short_first`, `long_first`). Sau mỗi robot, đường của nó (đã rút gọn nếu bật `--shortcut`) được thêm vào `SoftField` ([soft_field.h](../src/path_finder/include/path_finder/multi/soft_field.h)):
- Lưới 0,25 m. Mỗi ô gần đường cũ giữ đoạn thẳng gần tâm ô nhất; truy vấn đo khoảng cách chính xác d tới đoạn đó.
- Trọng số w = 1 khi d < D (hai robot sẽ xung đột), giảm tuyến tính về 0 ở `soft_radius`.

Planner dùng w ở hai chỗ, đều chỉ trong RRT-FConnect (`set_soft_field`, `set_soft_param` trong [SOF_brrt_simple_case3.h](../src/path_finder/include/path_finder/SOF_brrt_simple_case3.h)):
- **Tia LEA:** mỗi bước tia trong vùng mềm chỉ tính 1/(1 + `soft_cost`·w) độ dài. Trọng số sector (tỉ lệ với độ dài tia) và bán kính lấy mẫu trong sector đều nhỏ lại, nên mẫu ít rơi vào đường cũ.
- **APF:** `heuristicSteer` đẩy điểm mới ra xa đường cũ một đoạn `soft_push`·(bước)·w, theo hướng từ điểm gần nhất trên đường cũ.

Đường cũ không phải vật cản: khi chỉ có một lối, robot vẫn đi chung được. Khi bật `--shortcut`, đoạn rút gọn chỉ được nhận nếu độ dài có trọng số ∫(1 + `soft_cost`·w) không lớn hơn đoạn đường nó thay (`shortcutPathIndexed`), để rút gọn không kéo đường quay lại chỗ chung. Tham số `soft_cost`, `soft_push`, `soft_radius` nằm trong JSON config, mặc định 0. Với 0, `aware` cho kết quả giống hệt `reserve` (đã kiểm tra). Kiểm thử ở [test_multi_soft.cpp](../src/path_finder/test/test_multi_soft.cpp).

**(7) Kết quả JSON.** Mỗi lần chạy (kịch bản × phương pháp) ghi:
- `success`, `fail_class` (mục 3.5);
- thời gian: `search_time` (planner), `map_time` (chặn ô và BFS), `zone_time`;
- tổng độ dài, góc quay, số vùng, tỉ lệ chồng chéo;
- danh sách `zones`;
- đường của từng robot (`path`).

Khi bật `--shortcut`, file có thêm `path_raw` và các trường `*_raw` của đường gốc, để so trước/sau trong cùng một lần chạy.

**(8) Kiểm tra độc lập.** [check_multi_paths.py](../check_multi_paths.py) không dùng code của planner. Nó đọc bản đồ gốc và đường đã lưu rồi kiểm tra:
- đường bắt đầu và kết thúc đúng chỗ, độ dài đã lưu khớp;
- cách vật cản ≥ 0,3 m;
- **có vùng khi và chỉ khi** hai đường gấp khúc gần nhau hơn D, đo chính xác;
- giữ chỗ được tôn trọng;
- M4 tách hẳn.

Phần đo khoảng cách có bản C++ tăng tốc ([multi_check_native.cpp](../multi_check_native.cpp)), đã đối chiếu với bản NumPy. [check_multi_map.py](../check_multi_map.py) so các hàm bản đồ ở bước 1 với một bản viết lại bằng Python, theo từng ô.

**(9) Phân tích và lưu trữ.**
- [report_multi_results.py](../report_multi_results.py): bảng M0–M4, CI bootstrap theo kịch bản, năm hình.
- [analyze_shortcut.py](../analyze_shortcut.py): bảng I3.
- [plot_multi_paths.py](../plot_multi_paths.py): vẽ một lần chạy.
- [archive_multi_results.py](../archive_multi_results.py): nén và khôi phục dữ liệu thô 75 map trong Git.
- `recompute_multi_zones` ([recompute_multi_zones.cpp](../src/path_finder/src/recompute_multi_zones.cpp)): tính lại vùng trên đường đã lưu, không chạy lại planner.

### 0.4. Đã làm gì, theo thời gian

| Ngày | Việc | Đạt được |
|---|---|---|
| 04/11 | Chốt hai giai đoạn. Viết toàn bộ hạ tầng ở các bước (1)–(5), (7)–(8) | Kiểm thử đạt; bài thử nhỏ 1.500 lần chạy không vi phạm. Tự tìm và sửa 3 lỗi thiết kế (BFS 8 hướng, giới hạn vòng lặp, tiêu chí đối đầu) |
| 11/11 | Thăm dò 15 môi trường (1,73 giờ), chốt giới hạn 5 s / 60 s, M4 chỉ tới N = 8. Bắt đầu thí nghiệm đầy đủ | |
| 16/11 | Xong 75 map (70.110 lần chạy, khoảng 3,6 ngày máy), chạy lại một map bị nhiễu, kiểm tra toàn bộ, lập bảng | Kết quả ở 0.5. Kiểm tra độc lập tìm ra 24 lần chạy thiếu vùng |
| 21/11 | Tìm nguyên nhân 24 lỗi. Viết I3 và chạy M0–M3 trên map_0 × 15 môi trường | Phát hiện raycaster sai trên đoạn dài |
| 22/11 | Phân tích I3; thêm `--canary`; sửa lỗi vùng (`resample` giữ đỉnh, `vertexGuard`), thêm kiểm thử và `recompute_multi_zones`; tính lại vùng cho 75 + 15 map | I3: đường −17%, số vùng −49%. Kiểm thử vùng: 0 sai trên 6.000 cặp ngẫu nhiên. Kiểm tra độc lập sau khi tính lại: **0 vi phạm**, nên **1.9 xong** |
| 29/11 | Viết I1 (mode `aware`, bước 6b), quét tham số trên map_1 (2 vòng, 51 cấu hình, 4 môi trường), so 3 thứ tự lập; chạy RQ3 (M3 và M5, cả hai rút gọn) trên map_0 × 15 môi trường | Sweep: độ dài vùng còn 0,48 lần, đường +3%, thời gian ×1,3; số cặp xung đột không đổi. Thứ tự lập không ảnh hưởng. Kết quả RQ3: mục 8, "Kết quả I1" |
| 30/11 | RQ3 xong (04:34), phân tích, kiểm tra độc lập (0 vi phạm); viết cờ `soft_fallback` và kiểm trên map_1 | Độ dài vùng ×0,48, đường +2%, thời gian ×1,4, cặp xung đột không đổi; success 91,0% → 79,0%, mất ở các khe một lối |
| 01/12 | RQ3 + fallback trên map_0; thử `soft_time_limit` trên map_1 (không dùng); bắt đầu map 2–4 | map_0: success giữ nguyên, độ dài vùng ×0,52, thời gian ×2,1 |
| 01–05/12 | Map 2–4 (M3 và M5 + fallback), xong 04:19 05/12. Máy chậm nhiều lần (chạy pin, chậm ×4 cả ngày 03/12, khởi động lại thì hết); canary đánh dấu chậm và chạy lại 6 kết quả | Kết quả lặp lại trên từng bản đồ. Gộp map 0, 2, 3, 4: độ dài vùng ×0,525, thời gian ×1,93. Kiểm tra độc lập 21.113 lần chạy, 0 vi phạm |

### 0.5. Kết quả chính đến nay

Số liệu 75 map sau khi sửa lỗi vùng (22/11), lấy từ [KET_QUA_MULTI_ROBOT.md](KET_QUA_MULTI_ROBOT.md) và [bảng mới](data/multi_full_rezoned/tables.md). Success tính trên N = 2–16, sau kiểm tra độc lập (0 vi phạm):

| Mã | Success | Ghi chú |
|---|---|---|
| M0 | 84,2% | Baseline RRT-Connect |
| M1 | 85,4% | |
| M2 | 84,1% | |
| M3 | 85,2% | |
| M4 | 33,5% (chỉ N ≤ 8) | 59% với N = 2, 10% với N = 8 |

- **RQ1: RRT-FConnect so với RRT-Connect** (M1/M0, trên các ca cả hai thành công):
  - lập nhanh hơn 10%, đường ngắn hơn 2%;
  - số vùng giảm 9%, nhưng độ dài nằm trong vùng lại tăng 10%;
  - chậm hơn trên flappy.

  Chỉ đúng một phần giả thuyết.
- **RQ2: giữ chỗ** (M3/M1): số vùng chứa điểm đầu/đích về 0, chỉ tốn thêm khoảng 1,5% thời gian.
- **RQ4: tách hẳn đường** (M4/M3):
  - success giảm rất nhanh theo N;
  - khi thành công thì tốn 5,6 lần thời gian và đường dài hơn 10%.

  Nghĩa là nên cho đường đi gần nhau rồi phối hợp ở giai đoạn 2.
- **I3: rút gọn đường** (M7/M3):
  - đường ngắn hơn 17%, góc quay còn 6%, số vùng giảm một nửa;
  - số cặp robot có xung đột gần như giữ nguyên.

  Rút gọn gộp vùng vụn, không tách được các đường.
- **RQ3: I1, planner biết đường robot trước** (M5/M3, cả hai rút gọn, map_0 × 15 môi trường):
  - độ dài vùng ×0,48, vùng đối đầu ×0,68, chồng chéo 0,21 → 0,12;
  - đường +2%, thời gian lập ×1,4;
  - số cặp robot có xung đột không đổi, số vùng +20%;
  - success 91,0% → 79,0%: mất ở các khe một lối (flappy_10_gap2 122 → 25, narrow_20 100 → 33, rooms_10_gap2 186 → 81).

  I1 làm đường đi chung ít hơn hẳn nhưng không tách được robot; ở chỗ chỉ có một lối, trường mềm gần như bít lối đó.
- **RQ3 với `soft_fallback`** (lập lại không có trường mềm khi lần đầu thất bại; kiểm trên map_1, rồi chạy map 0, 2, 3, 4 × 15 môi trường, 11.880 kịch bản):
  - success M3 88,3%, M5 89,4%: lấy lại hết, nhỉnh hơn M3;
  - độ dài vùng ×0,525, vùng đối đầu ×0,72, đường +2,4%, số cặp xung đột không đổi;
  - thời gian lập ×1,9, chủ yếu ở các khe hẹp (×3,3–4,9);
  - lặp lại trên từng bản đồ: độ dài vùng 0,48–0,55 (KET_QUA, mục "Map 2–4").
- **RQ5: giai đoạn 2 trên đường M3 và M5** (06/12, map 0, 2, 3, 4, 10.214 cặp kịch bản; KET_QUA, mục "RQ5"):
  - mọi lần chạy đều ra kế hoạch, kiểm tra độc lập không thấy va chạm;
  - deadlock M3 5,3%, M5 1,6%;
  - M5 / M3: thời gian chờ ×0,19, makespan ×0,92 (×0,80 khi N = 16), sum of costs ×0,90;
  - M5 lập lâu hơn 1,6 s nhưng makespan ngắn hơn 31 s (ở 1 m/s);
  - khi robot bị trễ: chạy theo thứ tự không va chạm, chạy theo giờ cố định va chạm ở 23–24% số kịch bản.

  Đường ít chồng chéo cho kế hoạch tốt hơn rõ, trừ khe một lối (flappy_10_gap2).
- **Thứ tự tốt hơn bằng tìm kiếm cục bộ** (07/12, KET_QUA, mục "Thứ tự qua vùng tốt hơn"):
  - so với "ai tới trước đi trước": thời gian chờ ×0,72 với M3, ×0,66 với M5; sum of costs ×0,958 và ×0,989;
  - M5 / M3 sau tìm kiếm: makespan ×0,94;
  - M3 sau tìm kiếm vẫn kém M5 chưa tìm kiếm, nên lập đường tốt (I1) quan trọng hơn đổi thứ tự; hai cách cộng được với nhau.

### 0.6. Tiếp theo

1. ~~Thử `soft_time_limit` 1 s trên map_1~~ (01/12): thời gian ×1,45 thay vì ×1,93, nhưng độ dài vùng về 0,97, nên không dùng (KET_QUA, mục "`soft_time_limit` 1 s").
2. ~~Chạy map 2–4~~ (01–05/12): kết quả lặp lại trên từng bản đồ (mục 0.5).
3. Họp GVHD: trình bày I1 + fallback, I3.
4. Giai đoạn 2 (thứ tự qua vùng). I2 đã bỏ (04/12). Bắt đầu 06/12; 2.1–2.4 xong cùng ngày (mục 9, mục 0.5). Mở rộng "thứ tự tốt hơn" (2.5) xong 07/12. Chương giai đoạn 2 trong bản nháp và thử độ nhạy theo mức trễ xong 07/12. Còn lại: GVHD xác nhận phạm vi; robot vi sai, Gazebo, sự cố chỉ làm nếu GVHD yêu cầu.

---

## 1. Bài toán

### 1.1. Phạm vi

| | Giai đoạn 1: path planning | Giai đoạn 2: phối hợp | Ngoài phạm vi |
|---|---|---|---|
| Câu hỏi | Mỗi robot đi theo đường nào? | Ai qua trước, chờ bao lâu, đi nhanh bao nhiêu? | |
| Thời gian, vận tốc | Không có | Có | Quỹ đạo có gia tốc, động học phức tạp |
| Môi trường | Bản đồ tĩnh, biết trước | Như giai đoạn 1 | Vật cản động, vật cản mới, lối đi bị đóng |
| Robot tránh nhau | Chưa xử lý: chỉ tìm ra chỗ cần tránh | Thứ tự qua vùng giao nhau, dừng chờ | Lập kế hoạch không gian–thời gian, tránh phản ứng |
| Sự cố khi chạy | Không xét | Chỉ thử robot dừng trễ một lần, để kiểm kế hoạch còn an toàn không (06/12); không lập lại kế hoạch | Robot hỏng, vật cản mới, lập lại đường khi đang chạy |
| Đầu ra | N đường và các vùng giao nhau | Kế hoạch chạy được | |
| Kiểm tra | Đo hình học | Mô phỏng robot chạy | |

Tĩnh ở đây nghĩa là môi trường tĩnh. Các kịch bản sự cố S1–S8 của bản 29/10 đã được nhóm bỏ khỏi phạm vi.

### 1.2. Phát biểu giai đoạn 1

Cho:
- bản đồ chiếm chỗ tĩnh 2D (200 × 200 m, lưới 0.5 m, như dataset hiện có);
- N robot hình đĩa bán kính r. Robot i có điểm đầu `s_i` và điểm đích `g_i`;
- lề an toàn m. Đặt `D = 2r + m`.

Cần tìm:
- với mỗi robot i, một đường gấp khúc `P_i` nối `s_i` với `g_i`, cách vật cản ít nhất `D/2`;
- tất cả **vùng giao nhau**: mỗi vùng là một đoạn liên tiếp mà hai đường cách nhau dưới `D`, ghi bằng khoảng độ dài cung `[vào, ra]` trên cả hai đường.

Hai đường được phép đi gần nhau hoặc cắt nhau. Mục tiêu là lập nhanh, đường ngắn và **ít chồng chéo**, vì mỗi vùng giao nhau là một việc giai đoạn 2 phải xử lý.

**Giai đoạn 1 chưa đảm bảo robot không va chạm.** Điều đó chỉ có sau giai đoạn 2, trừ khi các đường không có vùng giao nhau nào: khi đó tâm hai robot luôn cách nhau ít nhất `D`, với mọi vận tốc (M4, mục 8).

### 1.3. Giả định mặc định

| Giả định | Đề xuất | Lý do |
|---|---|---|
| Không gian | 2D (x, y) | Tia LEA và APF của RRT-FConnect đều làm trên mặt phẳng |
| Robot | Đĩa r = 0.25 m, m = 0.1 m, nên D = 0.6 m | r = 0.5 m làm nhiều bản đồ vỡ thành mảnh (mục 3.3) |
| Lập kế hoạch | Tập trung: một máy biết mọi robot và bản đồ | Phạm vi đồ án |
| Kiểm tra kết quả | Chương trình hình học riêng, độc lập với planner | Không tin kết quả do planner tự báo |

### 1.4. Giới hạn lý thuyết

- Dời nhiều vật thể độc lập là bài toán PSPACE-hard [2]. Dời nhiều đĩa là NP-hard mạnh [3].
- Tách bài toán thành đường rồi phối hợp là không đầy đủ: phối hợp chỉ đầy đủ so với các đường đã chọn [9]. Đường chọn ở giai đoạn 1 có thể khiến giai đoạn 2 vô nghiệm, ví dụ khi đích của hai robot cùng nằm trong một vùng giao nhau: robot nào tới trước cũng đứng đó chắn robot kia mãi. Vì vậy giai đoạn 1 đo riêng số vùng có điểm đầu, đích, và phương pháp chính tránh chúng từ đầu (giữ chỗ, mục 5.2).
- Mức nghiêm ngặt hơn, các đường tách hẳn nhau, cũng khó: tìm k đường rời nhau là NP-complete kể cả trên đồ thị phẳng [43], tìm K đường dày không cắt nhau là NP-hard khi số lỗ không cố định [41]. Cách làm lần lượt có thể không có thứ tự nào thành công [44].

Vì vậy báo cáo không hứa hẹn tính đầy đủ hay tối ưu. Thay vào đó, đo bằng thí nghiệm và phân loại các ca thất bại.

---

## 2. Tiêu chí đánh giá

### 2.1. Vấn đề và tiêu chí trong paper RRT-FConnect

**Vấn đề paper giải quyết** [6]:
- Mục tiêu: tìm **nhanh một lời giải khả thi** thay vì tối ưu dần, trong môi trường **nhiều vật cản và có lối hẹp**.
- Nhược điểm của RRT lấy mẫu đều mà paper nêu:
  - tốn công khám phá vùng không liên quan, nên hội tụ chậm;
  - ở vùng dày vật cản, đường đi vòng nhiều, chất lượng kém;
  - ở lối hẹp, xác suất lấy được mẫu trong vùng trống thấp.

**Năm tiêu chí của paper.** Dùng nguyên cho mọi lần gọi planner:

| Tiêu chí | Ý nghĩa theo paper | Ghi chú cho đồ án |
|---|---|---|
| Path length | Chất lượng đường | Độ dài hình học thật, đo trên XY |
| Number of nodes | Bộ nhớ, độ phức tạp khám phá | |
| Number of iterations | Tốc độ hội tụ | Không phụ thuộc máy |
| Search time | Hiệu quả tính toán | So bằng tỉ lệ với RRT-Connect chạy xen kẽ, vì số ms phụ thuộc máy |
| Success rate | Độ tin cậy, trong giới hạn vòng lặp | Với đa robot: dùng giới hạn thời gian thay cho giới hạn vòng lặp (mục 8) |

Paper còn đánh giá độ ổn định qua phân bố (trung vị, IQR). Đồ án báo cáo trung vị, IQR và khoảng tin cậy.

**Chỗ cần kiểm chứng.** Ở single robot, RRT-FConnect nhanh hơn RRT-Connect 8–37% ở General, Highly, Narrow, nhưng chậm hơn tới 1.9 lần trên flappy/rooms. Các số đó đo với robot dạng điểm. Robot có bán kính làm bản đồ chật hơn, nên kết quả có thể khác (RQ1).

### 2.2. Tiêu chí của tập đường (giai đoạn 1)

| Tiêu chí | Định nghĩa |
|---|---|
| Success | Mọi robot có đường trong giới hạn, kiểm tra độc lập đạt (5.3) |
| Tổng độ dài, độ dài lớn nhất | `Σ độ dài P_i` và `max độ dài P_i`. Tỉ lệ với sum of costs và makespan của MAPF [1] khi không ai phải chờ, nên là cận dưới của hai đại lượng đó |
| Thời gian lập | Tổng thời gian tìm đường của N robot; thời gian chặn ô và BFS; thời gian tìm vùng giao nhau, ghi riêng |
| Số vùng giao nhau, số cặp xung đột | Số việc giai đoạn 2 phải xử lý |
| Độ dài vùng giao nhau | Tổng độ dài các vùng, lấy trung bình trên hai đường của mỗi vùng |
| Tỉ lệ chồng chéo | Phần tổng độ dài đường nằm trong ít nhất một vùng |
| Số vùng có điểm đầu, đích | Vùng chứa điểm đầu hoặc đích của một trong hai robot. Đây là loại dễ gây bế tắc nhất ở giai đoạn 2 |
| Số vùng đối đầu, cùng chiều | Vùng dài ít nhất `5D` trên cả hai đường, tức hai đường thật sự chạy dọc nhau; ngắn hơn thì coi là cắt nhau. Đối đầu trong khe hẹp là loại khó nhất cho giai đoạn 2 |

Mọi tiêu chí được xem theo số robot N, mật độ vật cản, độ rộng khe và loại kịch bản.

### 2.3. Tiêu chí chất lượng đường

Benchmark planner cho robot di động [5] dùng thêm độ cong và khoảng cách tới vật cản. Với đồ án:
- **Độ trơn:** tổng góc quay và góc quay lớn nhất tại các đỉnh. Nếu có rút gọn đường (I3) thì báo cáo cả trước và sau.
- **Clearance:** khoảng cách nhỏ nhất từ đường tới vật cản, do chương trình kiểm tra độc lập đo.

### 2.4. Tiêu chí của giai đoạn 2 (để sau)

Sum of costs và makespan có tính thời gian chờ, tổng thời gian chờ, số deadlock phải sửa, khoảng cách nhỏ nhất giữa hai robot khi chạy. Hai đại lượng đầu không tối ưu được đồng thời [4].

---

## 3. Kịch bản và phân loại thất bại

### 3.1. Các loại kịch bản

| Loại (`kind`) | Cách sinh | Dùng để đo |
|---|---|---|
| `random_50`, `random_150` | Điểm đầu, đích ngẫu nhiên, khoảng cách s–g ít nhất 50 hoặc 150 m | Trường hợp tổng quát. 150 m là `gen_min_dist` của single robot |
| `parallel` | Điểm đầu ở dải dưới (y từ −95 tới −75 m), đích ở dải trên (y từ 75 tới 95 m), cùng thứ tự trái phải. Đường không buộc phải cắt nhau | Dòng cùng chiều, sức chứa khe |
| `crossing` | Như `parallel`, nhưng đích xếp ngược thứ tự. Đường buộc phải cắt nhau | Vùng giao nhau do cắt |
| `swap` | Như `parallel`, nhưng cứ một robot thì đi ngược chiều | Vùng đối đầu, chỗ khó nhất cho giai đoạn 2 |

Với `random_150`, phần lớn các cặp có đoạn s–g cắt nhau: ước lượng Monte Carlo (đoạn thẳng, chưa tính vật cản) cho 64% số cặp, so với 30% ở `random_50`. Vì vậy số vùng giao nhau sẽ tăng nhanh theo N.

### 3.2. Điều kiện hợp lệ của kịch bản

`generate_multi_scenarios.py` kiểm tra ngay khi sinh:
- mọi điểm đầu, đích nằm trong ô trống của bản đồ đã nới;
- điểm của hai robot khác nhau cách nhau ít nhất `D + √2·res` (khoảng 1.3 m), để ô chứa điểm này không bị đĩa giữ chỗ của robot kia chặn (5.2);
- mỗi robot nối được s với g trên bản đồ đã nới và đã chặn đĩa giữ chỗ của mọi robot khác (BFS).

Ý này lấy từ điều kiện "hạ tầng hợp lệ" của RPP [20].

**BFS phải đi 4 hướng.** Hai ô chỉ chạm nhau ở góc thì không có lối đi. Lần thử đầu dùng 8 hướng, nên trên blobs_40 đã sinh ra kịch bản thực ra vô nghiệm: RRT-Connect chạy hết 100.000 vòng trong 0.05 s mà cây không mọc được nút nào.

### 3.3. Bản đồ dùng được

Nới vật cản theo `D/2`: một ô bị chiếm nếu hình vuông của ô cách vật cản dưới `D/2`. Cách này đảm bảo mọi điểm trong ô trống đều đủ xa, nhưng trên lưới 0.5 m, D/2 = 0.6 m làm mỗi vật cản nở thêm 1 m mỗi phía, và D/2 = 0.3 m thêm 0.5 m. Kết quả đo trên cả 5 bản đồ của mỗi môi trường, lấy trung bình:

| Môi trường | Ô trống, chưa nới | r = 0.5 m (D/2 = 0.6): ô trống | vùng lớn nhất | r = 0.25 m (D/2 = 0.3): ô trống | vùng lớn nhất |
|---|---|---|---|---|---|
| blobs_10 | 91% | 75% | 100% | 83% | 100% |
| blobs_20 | 83% | 54% | 99% | 67% | 100% |
| blobs_40 | 68% | 29% | **12%** | 44% | 91% |
| narrow_10 | 33% | 21% | 89% | 27% | 100% |
| narrow_20 | 29% | 13% | **16%** | 20% | 96% |
| narrow_40 | 22% | 4% | **4%** | 10% | **7%** |
| flappy_10 | 91% | 81% | 100% | 86% | 100% |
| flappy_20 | 81% | 49% | 72% | 64% | 100% |
| flappy_40 | 61% | 15% | **2%** | 32% | **6%** |
| rooms_10 | 91% | 71% | 100% | 81% | 100% |
| rooms_20 | 81% | 43% | 88% | 61% | 100% |
| rooms_40 | 61% | 13% | **2%** | 30% | **7%** |

"Vùng lớn nhất" là tỉ lệ ô trống thuộc vùng liên thông lớn nhất. Khi con số này nhỏ, bản đồ đã vỡ thành mảnh, không còn đường đi xa.

Hệ quả:
- Đồ án dùng r = 0.25 m, m = 0.1 m.
- Dùng 9 môi trường: blobs_10/20/40, narrow_10/20, flappy_10/20, rooms_10/20. **Bỏ narrow_40, flappy_40, rooms_40**: các bản đồ này có lời giải với robot dạng điểm, nhưng không còn lối đi cho robot có kích thước trên lưới 0.5 m.
- Muốn dùng r lớn hơn thì phải có lưới mịn hơn và sinh lại bản đồ (Q5, mục 10).

### 3.4. Sức chứa khe

Số đường đi song song tối đa qua một khe rộng w, với D = 0.6 m. Vượt con số này thì bắt buộc có vùng giao nhau, và phải nhờ giai đoạn 2:

| Khe w (m) | 1 | 2 | 3 | 4 | 6 | 10 | 20 |
|---|---|---|---|---|---|---|---|
| Liên tục: `⌊w / D⌋` | 1 | 3 | 5 | 6 | 10 | 16 | 33 |
| Lưới 0.5 m | 0 | 1 | 2 | 3 | 5 | 9 | 19 |

Hàng lưới là mức tốt nhất, tính cho đường thẳng dọc khe, tường trùng biên ô. Khe 20 m của dataset hiếm khi buộc phải chồng chéo, nên cần thêm biến thể khe hẹp 2, 4, 6 m.

Biến thể khe chỉ dùng cho flappy và rooms. Bản đồ `narrow` có một hành lang dài 140 m, nên vật cản ngẫu nhiên bít mất lối: 13/15 bản đồ thử (khe 2, 4, 6 m, mật độ 10%) không còn đường từ dải dưới lên dải trên. Cùng phép thử, rooms thông 15/15 và flappy 13/15. Trên bản đồ bị bít, script chỉ sinh được kịch bản ngẫu nhiên trong vùng lớn nhất, và báo thiếu các loại còn lại.

### 3.5. Phân loại thất bại

| `fail_class` | Điều kiện | Nghĩa là |
|---|---|---|
| `planner_limit` | BFS xác nhận có đường, nhưng planner không tìm được trong giới hạn | Lỗi của planner. Đây là chỗ so RRT-FConnect với RRT-Connect |
| `no_path` | BFS không nối được s với g trên bản đồ đã nới | Kịch bản sai. Không được xảy ra vì đã kiểm tra khi sinh |
| `blocked` | Chỉ M4: đường đã lập chặn hết lối của robot sau, và đã hết số lần đổi thứ tự | Lỗi của cách tách hẳn. Chưa chắc vô nghiệm |
| `time_total` | Hết tổng thời gian cho cả N robot | |

---

## 4. Các hướng đã có

### 4.1. Tách đường và phối hợp: nền của đồ án

**Ý tưởng.** Bước 1: tìm đường hình học cho từng robot. Bước 2: chỉ phối hợp việc đi dọc các đường đó (chờ, chậm lại, thứ tự) để tránh nhau. Hai giai đoạn của đồ án đi theo đúng cách tách này.

| Công trình | Điểm chính |
|---|---|
| Kant & Zucker 1986 [7] | Đề xuất tách bài toán thành đường đi + vận tốc |
| O'Donnell & Lozano-Pérez 1989 [8] | Phối hợp hai tay máy, không va chạm và không deadlock |
| Leroy, Laumond, Siméon 1999 [9] | Coordination diagram, bao vật cản trong diagram bằng hình hộp. Đầy đủ theo độ phân giải, nhưng chỉ so với các đường đã cho. Có ví dụ với hơn 100 robot |
| Peng & Akella 2005 [10] | Phối hợp nhiều robot dọc đường cho trước, có ràng buộc động học, bằng quy hoạch nguyên hỗn hợp (MILP). Thử với robot kiểu xe, 12 robot |
| MAPF-POST, Hönig và cộng sự 2016 [11] | Hậu xử lý kế hoạch MAPF bằng mạng thời gian đơn, trong thời gian đa thức, để tôn trọng giới hạn vận tốc và khoảng cách an toàn |
| **Pecora và cộng sự 2018** [12] | **Gần nhất với hướng của đồ án.** Tìm các *vùng tới hạn* (critical section): nơi dải quét thân robot dọc đường của hai robot chồng lên nhau. Ràng buộc thứ tự điều phối việc vào và đi qua các vùng này; ngoài vùng thì không cần điều phối. Không rời rạc hoá môi trường hay đường đi. Có code: `coordination_oru` |

**Hệ quả cho đồ án.** Khung "đường đi + vùng tới hạn + thứ tự" đã có [12], và sẽ là cơ sở cho giai đoạn 2. Đóng góp của đồ án không nằm ở khung phối hợp, mà ở planner tạo đường (lấy mẫu có định hướng) và ở cách planner giảm chồng chéo giữa các robot (I1, mục 5.4).

### 4.2. Thực thi theo thứ tự (giai đoạn 2)

| Công trình | Điểm chính |
|---|---|
| MAPF-DP, Ma, Kumar, Koenig 2017 [14] | Hành động di chuyển có xác suất bị trễ. Chính sách thực thi phát lệnh GO/STOP để không va chạm khi robot bị trễ |
| k-robust, Atzmon và cộng sự 2020 [15] | Kế hoạch k-robust vẫn thực thi được khi xảy ra tối đa k lần trễ |
| **ADG**, Hönig và cộng sự 2019 [13] | Action Dependency Graph ghi quan hệ thứ tự giữa hành động của các robot; robot chỉ làm một hành động khi các hành động phải xảy ra trước đã xong. Chịu được robot chậm lại |
| SADG, Berndt và cộng sự 2020 [16] | ADG giữ thứ tự của các xe dọc đường, nên thực thi không deadlock. Bản "switchable" cho phép chọn lại thứ tự trong lúc chạy |
| Mannucci, Pallottino, Pecora 2019 [17] | Phối hợp tập trung khi liên lạc không tin cậy |

Ghi kế hoạch dưới dạng thứ tự thay vì giờ cụ thể thì kế hoạch vẫn đúng khi robot chạy nhanh chậm khác dự tính. Các công trình ADG làm trên lưới; giai đoạn 2 dùng cùng ý đó cho đường liên tục, như Pecora [12].

### 4.3. Thứ tự ưu tiên

Dùng cho I1 (robot nào lập đường trước), M4, và thứ tự qua vùng ở giai đoạn 2. Các công trình này đều lập kế hoạch trong không gian–thời gian, đồ án chỉ mượn heuristic:
- Gán ưu tiên rồi lập kế hoạch lần lượt: Erdmann & Lozano-Pérez [18].
- Một thứ tự cố định có thể thất bại dù lời giải tồn tại; tìm thứ tự bằng leo đồi ngẫu nhiên: Bennewitz và cộng sự [19].
- **RPP** [20] chỉ ra hai kiểu thất bại: robot ưu tiên cao đứng ở đích chắn đường, và robot ưu tiên cao đâm robot đang đứng ở điểm đầu. Luật của RPP: khi lập đường, tránh vùng điểm đầu của các robot ưu tiên thấp hơn. Đồ án mượn ý này cho bước giữ chỗ (5.2) và điều kiện hợp lệ của kịch bản (3.2).
- PBS [21]: tìm kiếm trên các thứ tự ưu tiên từng phần, chỉ thêm quan hệ ưu tiên khi gặp xung đột.
- Ưu tiên trước robot có ít lựa chọn đường (ít lớp đồng luân): Wu và cộng sự [22].
- Phân robot ra các lớp đường khác nhau về mặt tô-pô để giảm tắc nghẽn: Wang và cộng sự [47]. Bài này vẫn dùng không gian–thời gian; đồ án chỉ tham khảo ý chia lối cho I1.

### 4.4. Đường tách nhau và định tuyến dây: cơ sở của baseline M4

Các đường tách hẳn nhau tương đương *đường dày* không chạm nhau. Về lý thuyết: Polishchuk & Mitchell [41] giải trong O(n + K) cho K cặp điểm trên biên đa giác đơn, và chỉ ra bài toán NP-hard khi số lỗ không cố định; Tahmasbi & Mirehi [42] (~) xét K đường không cắt nhau ngắn nhất cho các đĩa đơn vị.

Về cách làm, bài toán giống định tuyến dây trên mạch in và chip:

| Trong định tuyến dây | Trong đồ án | Nguồn |
|---|---|---|
| Nối từng dây một, dây đã nối không sửa. Thường xếp theo độ dài tăng dần | M4: lập lần lượt, ngắn trước | [44] |
| Có thể không tồn tại thứ tự nào nối được hết | Giới hạn của M4 (mục 1.4) | [44] |
| Vòng đầu cho dùng chung tài nguyên, sau đó tăng dần mức phạt tới khi không còn dùng chung (PathFinder) | Gần với I1: cho đi chung nhưng phạt | [46] |
| Mỗi vòng, gỡ và nối lại mọi dây, kể cả dây không ở vùng tắc, để nhường chỗ | Có thể dùng để giảm vùng giao nhau sau khi đã có đường | [45][46] |

Khác biệt cần nhớ: router dò đường ngắn nhất theo chi phí, nên mức phạt có tác dụng ngay. RRT-FConnect chỉ tìm đường khả thi, không tối ưu chi phí, nên cơ chế phạt phải đi qua tia LEA và APF.

### 4.5. Các hướng ngoài phạm vi

| Họ | Ví dụ | Vì sao ngoài phạm vi |
|---|---|---|
| Lập lại đường khi môi trường đổi | ERRT [23], Ferguson [24], RRTX [25] | Bản đồ không đổi; đã bỏ các kịch bản sự cố |
| Không gian–thời gian, robot khác là vật cản động | SIPP [26], ST-RRT\* [27], SI-RRT [28][29] | Đưa thời gian vào planner, trái với cách tách hai giai đoạn. Bản 28/10 chọn hướng này |
| Tránh va chạm phản ứng | ORCA [30] | Cơ chế cục bộ khi chạy |
| Ghép không gian của mọi robot | dRRT [31], dRRT\* [32]; ghép khi cần [33][34] | Tia LEA và lực APF không có nghĩa trong không gian 2N chiều |
| CBS | CBS [35]; K-CBS [36] | Tầng dưới phải nhận ràng buộc theo thời gian |
| Học máy | PRIMAL [37] | Cần huấn luyện, làm trên lưới |

Tổng quan về hoạch định lấy mẫu và đa robot: [38][39].

---

## 5. Hướng của đồ án

### 5.1. Tổng quan

```
Giai đoạn 1 (path planning, không thời gian)
   A0  Nới vật cản theo D/2
   A1  Giữ chỗ: với robot k, chặn đĩa bán kính D quanh điểm đầu, đích của mọi robot khác
       BFS kiểm tra còn đường, rồi gọi RRT-FConnect(s_k, g_k)
   A2  Tìm vùng giao nhau giữa mọi cặp đường
   A3  Kiểm tra độc lập, đo tiêu chí

Giai đoạn 2 (phối hợp, làm sau)
   B1  Chọn thứ tự qua từng vùng → đồ thị phụ thuộc; kiểm tra chu trình (deadlock)
   B2  Có deadlock: đổi thứ tự, hoặc lập lại đường của một robot tránh chỗ gây deadlock
   B3  Đặt thời gian chờ và vận tốc; mô phỏng, kiểm tra va chạm
```

**RRT-FConnect giữ nguyên thuật toán.** Tia LEA (`shootRays`), APF (`heuristicSteer`) và kiểm tra va chạm (`isSegmentValid`) đều hỏi bản đồ qua `isStateValid`, nên chặn ô trong bản đồ thì cả ba tự tính tới phần bị chặn. Riêng heuristic chọn cặp (`computeH`) vẫn dùng khoảng cách đường thẳng (5.5).

### 5.2. Các bước của giai đoạn 1

**A0. Nới vật cản.** Nới theo `D/2` (mục 3.3). Bản đồ này được lưu lại làm bản đồ gốc, mỗi lần gọi planner đều khôi phục từ đây.

**A1. Lập đường.**
- **Giữ chỗ.** Với robot k, chặn đĩa bán kính `D` quanh điểm đầu và đích của mọi robot khác. Nhờ vậy không đường nào đi qua chỗ robot khác đứng, nên không có vùng giao nhau chứa điểm đầu hay đích. Đây là loại vùng dễ làm giai đoạn 2 bế tắc nhất (mục 1.4). Nếu giữ chỗ làm robot k hết đường thì bỏ giữ chỗ cho riêng robot đó và ghi lại (`reserve_dropped`).
- **Cách chặn.** Một ô bị chặn nếu khoảng cách nhỏ nhất từ hình vuông của ô tới hình cần tránh nhỏ hơn `D`. Nhờ vậy mọi điểm trong ô trống đều đủ xa, không cần cộng bù sai số lưới.
- **BFS trước khi gọi planner.** RRT không tự biết bài vô nghiệm, nên sẽ chạy tới hết giới hạn. BFS đi 4 hướng (mục 3.2) đủ rẻ để chạy mỗi lần.
- Giữ chỗ không phụ thuộc thứ tự lập đường, nên các robot lập độc lập với nhau.

**A2. Vùng giao nhau.**
- Lấy điểm trên mỗi đường cách nhau 0.1 m, cộng mọi đỉnh của đường. Với mỗi cặp đường, điểm nào cách điểm của đường kia dưới `D` thì thuộc vùng. So điểm thì khoảng cách bị đo dư, tới khoảng 2 mm. Bản trước 22/11 bỏ đỉnh, nên ở góc nhọn bị dư tới 0,05 m và bỏ sót 24 vùng trong 75 map.
- Bước bảo đảm `vertexGuard` đo chính xác từ mọi đỉnh của đường này tới các đoạn của đường kia. Chỗ nào gần hơn `D` mà bước trên bỏ sót thì thêm thành vùng, hoặc nới vùng bên cạnh. Vì vậy một cặp đường có vùng **đúng khi và chỉ khi** hai đường gấp khúc gần nhau hơn `D`.
- Hai đoạn liền nhau được gộp thành một vùng nếu chúng cách nhau dưới `D` trên cả hai đường, để một robot đi đan theo mép đường kia chỉ tính là một vùng.
- Mỗi vùng ghi: khoảng `[vào, ra]` trên hai đường, khoảng cách nhỏ nhất, chiều (cùng chiều, đối đầu, hoặc chỉ cắt nhau), và điểm đầu, đích nào nằm trong vùng. Giai đoạn 2 lấy dữ liệu trực tiếp từ đây.

### 5.3. Kiểm tra độc lập

`check_multi_paths.py` chỉ dùng hình học của đường gấp khúc và bản đồ gốc chưa nới, không dùng chung code với planner:
- đường bắt đầu đúng ở `s_i`, kết thúc đúng ở `g_i`, độ dài đã lưu là đúng;
- đường cách vật cản gốc ít nhất `D/2`;
- một cặp đường có vùng giao nhau khi và chỉ khi chúng cách nhau dưới `D`, tính bằng khoảng cách chính xác giữa hai đường gấp khúc;
- giữ chỗ (M2, M3, M4): không đường nào cách điểm đầu, đích của robot khác dưới `D`;
- M4: mọi cặp đường cách nhau ít nhất `D`.

`check_multi_map.py` so các hàm nới, chặn, khôi phục và BFS của `OccMap` với một bản viết riêng bằng Python, theo từng ô.

Nếu kiểm tra thấy sai thì đó là lỗi cài đặt phải sửa, không được tính là một ca thất bại thông thường.

### 5.4. Đóng góp có thể của phần "lấy mẫu có định hướng"

Mọi phần thêm đặt sau cờ JSON, mặc định là RRT-FConnect gốc, như ở lần reproduce.

| # | Cải tiến | Ý tưởng | Đo bằng |
|---|---|---|---|
| I1 | **Planner biết đường của robot khác** | Lập lần lượt, coi đường đã có của các robot trước là "vật cản mềm": tia LEA đi gần đường đó coi như ngắn hơn, nên sector đó ít được chọn; APF thêm lực đẩy nhẹ. Nhờ vậy các đường tự tách ra khi có lối khác, nhưng vẫn đi chung được khi chỉ có một khe | Số vùng, tỉ lệ chồng chéo, độ dài tăng thêm, thời gian lập |
| I2 | Heuristic biết tường | Trong `computeH`, thay khoảng cách đường thẳng tới start, goal bằng khoảng cách trên lưới (BFS, tính lại cho mỗi robot) | Thời gian lập trên flappy/rooms, nơi RRT-FConnect đang chậm hơn RRT-Connect |
| I3 | Rút gọn đường (**đã làm 22/11**, mục 8, "Kết quả I3") | Đường RRT gấp khúc, dài hơn và dễ chồng chéo hơn mức cần. Sau khi planner trả đường, nối thẳng các đỉnh nhìn thấy nhau trên bản đồ của chính robot đó. Kiểm tra đoạn bằng duyệt ô chính xác (`segmentFreeXY`), **không** dùng `isSegmentValid`: raycaster gốc sai trên đoạn dài | Tổng độ dài, độ trơn, số vùng |

I1 là cải tiến đúng trọng tâm đề tài nhất: nó dùng chính cơ chế lấy mẫu có định hướng (LEA, APF) để giảm chồng chéo, mà vẫn không có thời gian trong cây. Có I1 thì thứ tự lập đường mới có ý nghĩa ở giai đoạn 1, và cần so các cách chọn thứ tự (mục 4.3).

### 5.5. Điểm yếu đã biết

- **Giai đoạn 1 đứng một mình chưa an toàn** (mục 1.2). Phải nêu rõ trong báo cáo nếu đồ án dừng ở giai đoạn này.
- **Không có I1 thì M1 gần như N lần single robot.** Phần nghiên cứu của giai đoạn 1 nằm ở việc đo chồng chéo và giảm nó.
- **Đường RRT gấp khúc làm số vùng tăng mạnh.** Khi đi chung hành lang, hai đường chạm rồi rời nhau liên tục: trong bài thử nhỏ, flappy_10 có trung bình khoảng 12 vùng mỗi cặp xung đột, narrow_10 khoảng 8, blobs_10 chưa tới 2. Một ca narrow_10 với 8 robot có 196 vùng trong 27 cặp. Nhiều vùng ngắn như vậy làm giai đoạn 2 phức tạp không cần thiết, nên I3 có thể có ích hơn dự tính. *22/11: I3 giảm một nửa số vùng, nhưng gần như không giảm số cặp robot có xung đột; tách các đường ra là việc của I1.*
- **Raycaster của bản đồ sai trên đoạn dài** (phát hiện 21/11). `OccMap::isSegmentValid` đi theo hiệu chỉ số ô đầu/cuối chứ không theo đúng hướng đoạn thẳng ([raycast.cpp](../src/occ_grid/src/raycast.cpp), dòng 281), nên trên đoạn dài hàng chục mét có thể bỏ qua ô vật cản. Cạnh của planner chỉ dài 0,5–1 m nên chưa gây lỗi (khoảng cách tới vật cản nhỏ nhất trong 75 map là 0,465 m ≥ 0,30 m). Không sửa raycaster để planner giữ đúng hành vi đã reproduce; code mới cần kiểm tra đoạn dài thì dùng `segmentFreeXY` trong `multi/shortcut.h`.
- **Tốc độ laptop thay đổi mạnh trong lúc chạy dài.** Lượt I3 (21/11) chậm khoảng 2,5 lần trong gần cả ngày dù máy được giữ thức; planner dừng theo giới hạn 5 s nên cả success cũng sai theo. Từ 22/11, `run_multi_experiments.py --canary` đo tốc độ trước và sau mỗi bản đồ và dừng khi máy chậm (mục 9, "Quy ước làm việc").
- **Heuristic chọn cặp không biết tường.** Heuristic dùng khoảng cách đường thẳng. Ở single robot, trên flappy/rooms số vòng lặp chỉ giảm 18–45% so với RRT-Connect, trong khi mỗi vòng tốn khoảng gấp đôi, nên RRT-FConnect chậm hơn tới 1.9 lần (riêng rooms_20 ngang). I2 nhắm vào điểm này.
- **Lưới thô tốn chỗ** (mục 3.3, 3.4). Lưới 0.5 m buộc phải dùng robot nhỏ và bỏ các bản đồ 40% trừ blobs. Lưới mịn hơn phải sinh lại bản đồ, vì `.pcd` hiện có điểm cách nhau 0.5 m.
- **Khác với số liệu single robot.** Nới vật cản làm bản đồ khác đi, nên số liệu giai đoạn 1 không so trực tiếp được với lần reproduce (robot dạng điểm).
- **Tách đường rồi phối hợp không đầy đủ** (mục 1.4). Cần đếm các ca đường chọn ở giai đoạn 1 làm giai đoạn 2 thất bại.

### 5.6. Giai đoạn 2 (phác thảo, chi tiết hoá khi tới)

**B1. Thứ tự.**
- Mặc định: robot tới vùng sớm hơn (đi liên tục với vận tốc tối đa) thì đi trước.
- Ràng buộc bắt buộc: điểm đầu của j nằm trong vùng thì j phải rời vùng trước khi i vào; điểm đích của j nằm trong vùng thì i phải qua vùng trước khi j tới đích.
- Đồ thị phụ thuộc: nút là cặp (robot, vùng). Cạnh nối các vùng theo thứ tự đi trên cùng một đường, và cạnh thứ tự giữa hai robot ở cùng một vùng. Đồ thị có chu trình nghĩa là có deadlock.

**B2. Sửa deadlock.** Thử đổi thứ tự ở các vùng trong chu trình. Không được thì lập lại đường cho một robot trong chu trình, coi vùng gây chu trình là vật cản. Giới hạn số lần thử.

**B3. Thực thi.** Robot đi dọc đường; trước một vùng, chờ ở mép vùng cho tới khi các robot phải đi trước đã ra khỏi vùng. Bộ mô phỏng 2D kiểm tra va chạm độc lập ở mỗi bước. Baseline: thực thi theo giờ cố định.

**Chi tiết đã làm (06/12, `coordinate_multi.py`).**
- *Vì sao chỉ cần xét vùng.* Vùng của cặp (a, b) là các đoạn trên hai đường mà điểm của đường này cách điểm của đường kia dưới D. Ngoài mọi vùng của cặp, hai robot luôn cách nhau ít nhất D. Nên điều kiện an toàn duy nhất là: a và b không cùng lúc nằm trong một vùng của chúng.
- *Nới đoạn.* Mỗi đoạn [in, out] được nới thêm `eps` = 0,2 m về hai phía, để bù việc đầu vùng chỉ được lấy mẫu với bước 0,1 m.
- *Sự kiện.* Mỗi robot có các sự kiện vào(z) tại in − eps và ra(z) tại out + eps, sắp theo vị trí dọc đường. Nếu hai sự kiện trùng vị trí thì sự kiện ra đứng trước.
- *Đồ thị.* Nút là sự kiện. Có hai loại cạnh:
  - nối các sự kiện liên tiếp của cùng một robot;
  - với mỗi vùng, cạnh ra(robot đi trước) → vào(robot đi sau).
  Đây là Action Dependency Graph [13] trên đường liên tục. Đồ thị có chu trình thì có deadlock. Phát hiện bằng sắp xếp tô-pô, và lấy ra một chu trình để sửa.
- *Thứ tự mặc định.* Robot tới vùng trước (so `a_in` với `b_in`, vì mọi robot cùng vận tốc) thì đi trước. Ràng buộc điểm đầu, điểm đích như ở B1 được ưu tiên hơn. Nếu hai ràng buộc ngược nhau thì báo là không lập được kế hoạch.
- *Thời gian.* Đi một lượt theo thứ tự tô-pô:
  - sự kiện vào xảy ra khi robot tới nơi và mọi robot nó phải chờ đã ra khỏi vùng;
  - sự kiện ra xảy ra ngay khi robot tới nơi.
  Robot chỉ có hai trạng thái, đi v_max hoặc đứng yên (Q7). Từ đó có thời gian tới đích của từng robot, makespan, sum of costs và tổng thời gian chờ.
- *Sửa deadlock, giai đoạn đầu của B2 (`--repair flip`).* Lấy một chu trình, thử đổi thứ tự ở từng vùng tự do trong chu trình (vùng không bị ràng buộc điểm đầu, điểm đích).
  - Nếu có lần đổi làm hết chu trình: giữ lần đổi cho sum of costs thấp nhất.
  - Nếu không: giữ một lần đổi ngẫu nhiên, không đảo lại lần vừa đổi, rồi lặp tiếp.
  - Tối đa 200 lần lập lịch cho mỗi kịch bản.
- *Sửa deadlock, tầng thứ hai (`--repair flip+priority`, mặc định, 06/12).* Nếu đổi thứ tự hết 200 lần mà vẫn còn chu trình, mọi vùng đi theo **một thứ tự ưu tiên chung** giữa các robot: robot ưu tiên cao hơn luôn đi trước. Ràng buộc điểm đầu, điểm đích vẫn giữ.
  - Vì sao không còn deadlock khi không có ràng buộc điểm đầu, điểm đích: robot ưu tiên cao nhất không chờ ai nên tới đích. Robot kế tiếp chỉ chờ các robot ưu tiên cao hơn, mà các robot này đều tới đích, nên nó cũng tới đích. Cứ thế cho tới robot cuối cùng.
  - Thử 10 thứ tự ưu tiên rồi giữ thứ tự có sum of costs thấp nhất: thứ tự lập đường, thứ tự ngược lại, đường dài nhất trước, đường ngắn nhất trước, và 6 thứ tự ngẫu nhiên.
  - Tầng này **thay cho bước lập lại đường** ghi ở B2. Nó không phải chạy lại planner, và luôn có lời giải khi không có ràng buộc điểm đầu, điểm đích. Lập lại đường chỉ còn cần khi hai ràng buộc điểm đầu, điểm đích ngược nhau; trường hợp này chưa gặp.
- *Kiểm tra độc lập.* Tính vị trí mọi robot từ kế hoạch có thời gian, mỗi 0,05 s, rồi lấy khoảng cách nhỏ nhất giữa hai robot. Phần này không dùng vùng. Va chạm khi khoảng cách dưới 2r = 0,5 m. Tính bằng NumPy trên cả lưới thời gian.
- *Robot bị trễ (B3, `--delay-p`, `--delay-max`).* Mỗi robot, với xác suất 0,5, dừng một lần U(0, 20) s ở một điểm ngẫu nhiên trên đường mà kế hoạch không biết trước. Seed theo kịch bản. So ba cách chạy:
  - **theo thứ tự**: robot chỉ vào vùng khi robot đi trước đã thực sự ra. Thời gian tính lại từ chuyển động thật, như ADG [13];
  - **theo giờ cố định** (baseline): mỗi robot giữ lịch của mình; lần dừng đẩy phần còn lại trong lịch của nó lùi lại, nhưng nó không nhìn robot khác;
  - **không phối hợp**: mọi robot xuất phát cùng lúc và không chờ. Cách này chỉ để thấy mức xung đột nếu bỏ giai đoạn 2.
- *Thứ tự tốt hơn bằng tìm kiếm cục bộ (`--improve local`, 07/12; mặc định tắt).* Luật "ai tới trước đi trước" chỉ nhìn từng vùng riêng lẻ. Tìm kiếm cục bộ xét cả kế hoạch.
  - *Bắt đầu* từ thứ tự sau bước sửa deadlock, nên luôn có một kế hoạch không deadlock để so.
  - *Phép đổi* chỉ thử ở chỗ có robot thực sự phải chờ, vì đổi thứ tự ở vùng không ai chờ thì không giảm được gì:
    - đổi thứ tự ở một vùng mà robot đi sau phải chờ;
    - với hai robot của vùng đó, cho robot đã phải chờ đi trước ở mọi vùng chung của hai robot.
  - *Mỗi vòng* thử mọi phép đổi, giữ phép làm giảm chi phí nhiều nhất mà không tạo chu trình. Dừng khi không phép nào giảm được, hoặc khi đã lập lịch 300 lần.
  - *Chi phí* mặc định là sum of costs (`--objective sum`), vì nó tính cả thời gian chờ của mọi robot; có thể đổi sang makespan.
  - Ràng buộc điểm đầu, điểm đích không bị đổi.
  - Kế hoạch vẫn không có chu trình, nên chạy theo thứ tự khi có trễ vẫn an toàn như trước.
  - Đây là leo đồi, không phải tối ưu toàn cục. Bài toán chọn thứ tự tối ưu thuộc loại khó tổ hợp, nên không tìm lời giải tối ưu.

---

## 6. Câu hỏi nghiên cứu

| # | Câu hỏi | Giả thuyết kiểm chứng được | Thí nghiệm |
|---|---|---|---|
| RQ1 | Với robot có kích thước, RRT-FConnect có lập N đường tốt hơn RRT-Connect không? | Thời gian lập thấp hơn và tổng độ dài ngắn hơn trên bản đồ dày vật cản và có lối hẹp. Có thể thua trên flappy/rooms | M1 so với M0 |
| RQ2 | Giữ chỗ được và mất gì? | Số vùng có điểm đầu, đích về 0. Độ dài và thời gian tăng không đáng kể | M3 so với M1 |
| RQ3 | Cho planner biết đường của robot khác (I1) có giảm chồng chéo không? | Ít vùng giao nhau hơn, đường dài thêm không quá vài phần trăm, nhất là khi còn nhiều lối | M5 so với M3 |
| RQ4 | Chồng chéo tăng thế nào theo N và độ rộng khe? Tách hẳn đường thì mất bao nhiêu? | Số vùng tăng khoảng theo N². M4 dài hơn và success giảm nhanh khi N tăng, nên phối hợp ở giai đoạn 2 là cần thiết | M3 và M4; N = 2–16; khe 2, 4, 6, 20 m |
| RQ5 (giai đoạn 2) | Đường ít chồng chéo hơn có cho kế hoạch tốt hơn không? | Thời gian chờ và makespan giảm, ít deadlock hơn | M3 và M5 đưa qua giai đoạn 2 |

---

## 7. Thiết kế kỹ thuật

**Đã có sẵn:**
- `occ_grid`, `kdtree`, `sampler`;
- RRT-FConnect (`SOF_brrt_simple_case3.h`) với cấu hình [paper_table1_final.json](../src/path_finder/config/paper_table1_final.json), RRT-Connect (`brrt.h`). Cả hai cùng có `plan(s, g)` và `getPath()`.

**Thêm cho giai đoạn 1:**

| Thành phần | File | Ghi chú |
|---|---|---|
| Seed cố định | `sampler.h`, các planner, `testcase.h`, `test_planner.cpp` | Khoá `seed` trong JSON tham số. Mặc định −1 là ngẫu nhiên như cũ |
| Giới hạn thời gian | `brrt.h`, `SOF_brrt_simple_case3.h` | `set_time_limit`. Mặc định tắt. Trước đây `search_time_` được đọc nhưng vòng lặp không dùng |
| Giải phóng cây kd | `brrt.h`, `SOF_brrt_simple_case3.h` | `kd_free` sau khi đã đo xong thời gian. Trước đây mỗi lần `plan` đều rò bộ nhớ |
| Nới, chặn, khôi phục, BFS | `occ_map.h`, `occ_map.cpp` | Chỉ ghi vào `occupancy_buffer_`, giữ nguyên `isStateValid`, nên không thêm chi phí cho planner |
| Đường và vùng giao nhau | `multi/path_utils.h`, `multi/conflict_zones.h` | Không phụ thuộc ROS. Kiểm thử: `test/test_multi_zones.cpp` |
| Node, launch | `multi_robot_node.cpp`, `multi_robot.launch` | Chạy mọi phương pháp xen kẽ trên cùng kịch bản, cùng seed |
| Script | `multi_common.py`, `generate_multi_scenarios.py`, `run_multi_experiments.py`, `check_multi_paths.py`, `check_multi_map.py`, `analyze_multi.py`, `plot_multi_paths.py` | |
| Báo cáo, lưu trữ (16/11) | `report_multi_results.py`, `archive_multi_results.py`, `multi_check_native.cpp`, `validate_multi_check_native.py` | Bảng và CI; nén dữ liệu thô vào Git; bộ đo khoảng cách C++ cho bộ kiểm tra, đã đối chiếu với NumPy |
| Sửa lỗi vùng (22/11) | `multi/path_utils.h` (`resample` giữ đỉnh), `multi/conflict_zones.h` (`vertexGuard`), `src/recompute_multi_zones.cpp` | Tính lại vùng trên đường đã lưu, ghi ra file mới |
| I3: rút gọn đường (22/11) | `multi/shortcut.h` (`shortcutPath`, `segmentFreeXY`), cờ `shortcut` trong node và launch, `--shortcut` trong `run_multi_experiments.py`, `analyze_shortcut.py` | Mặc định tắt. Kiểm thử: `test/test_multi_shortcut.cpp` |
| I1: planner biết đường robot khác (29/11) | `multi/soft_field.h`, `set_soft_field`/`set_soft_param` và tia, APF trong `SOF_brrt_simple_case3.h`, mode `aware` và param `order` trong node và launch, `shortcutPathIndexed` trong `multi/shortcut.h`, khoá `soft_cost`/`soft_push`/`soft_radius` trong `testcase.h`, `--order` trong `run_multi_experiments.py` | Mặc định tắt. Kiểm thử: `test/test_multi_soft.cpp` |
| I1: `soft_push_safe` (29/11), `soft_fallback` (30/11) | `SOF_brrt_simple_case3.h` (`softPush`), `multi_robot_node.cpp` (`plan`, vòng lập), `testcase.h` | Chi tiết ở mục 7.1 |
| Chọn map khi chạy (29/11) | `--map-ids` trong `run_multi_experiments.py` | Để bỏ map_1 (map chỉnh tham số) khỏi lượt đánh giá |
| Đo tốc độ máy (22/11) | `--canary` trong `run_multi_experiments.py`, `config/multi_canary.json` | 15 kịch bản cố định chạy trước và sau mỗi bản đồ |

**Thêm cho giai đoạn 2:**

| Thành phần | File | Ghi chú |
|---|---|---|
| Thứ tự qua vùng, đồ thị phụ thuộc, phát hiện và sửa deadlock, lập lịch, kiểm tra va chạm (06/12) | `coordinate_multi.py` (mới) | File Python mới, chỉ đọc JSON kết quả của giai đoạn 1, không đụng code gốc hay planner. Thiết kế ở mục 5.6 |
| Thứ tự ưu tiên chung, robot bị trễ, chạy theo giờ cố định, không phối hợp (06/12) | `coordinate_multi.py` (`repair_priority`, `draw_delays`, `shift_profile`, `min_separation`) | Mục 5.6 |
| Bảng RQ5 (06/12) | `analyze_rq5.py` (mới) | Ghép cặp M3 và M5 theo kịch bản, CI bootstrap; ghi `docs/data/rq5` |
| Tìm kiếm cục bộ trên thứ tự (07/12) | `coordinate_multi.py` (`improve_local`, `zone_waits`, `plan_cost`; cờ `--improve`, `--objective`, `--max-evals`), `analyze_rq5.py` (bảng so với thứ tự ban đầu) | Mặc định tắt. Mục 5.6 |
| Hình động kế hoạch (06/12) | `animate_multi_plan.py` (mới) | GIF hai khung cùng đồng hồ: M3 và M5, hoặc `--delays` (chạy theo thứ tự và theo giờ cố định, đánh dấu va chạm). Dùng đúng các bước và số ngẫu nhiên của `coordinate_multi.py` |
| Phát lại trên RViz (06/12) | `rviz_multi_plan.py` (mới), `rviz/multi_plan.rviz` (mới) | Robot đúng kích thước thật, có quầng 4 m để nhìn từ xa; các phương án đặt cạnh nhau theo x. Cách chạy dưới bảng này |

**Xem mô phỏng trên RViz** (Ubuntu-20.04; cửa sổ hiện trên Windows nhờ WSLg)

Lần đầu, mở hai terminal Ubuntu-20.04.

Terminal 1, để chạy suốt:
```
source /opt/ros/noetic/setup.bash
roscore
```
Terminal 2, mở RViz một lần rồi để đó:
```
source /opt/ros/noetic/setup.bash
export DISABLE_ROS1_EOL_WARNINGS=1      # tắt hộp thoại "ROS 1 hết hạn" che mất RViz
cd /mnt/c/Users/Bong/heuristic-guided-BiRRT
rviz -d rviz/multi_plan.rviz &
```
Mỗi lần xem một kịch bản, chạy ở terminal 2. Bấm Ctrl+C rồi chạy lệnh khác để đổi kịch bản; RViz tự cập nhật, không cần mở lại.
```
R=~/rrt_results/multi/i1_rq3_fb/results
python3 rviz_multi_plan.py $R/<môi trường>/map_<m>_result.json --scenario <số> --speed 10 --loop
```
- `<môi trường>`: một trong 15 tên ở bảng dưới.
- `<m>`: 0, 2, 3 hoặc 4. Map_1 là map chỉnh tham số, không có lượt M3 và M5 + fallback, nên không xem được. flappy_10_gap4/map_4 chỉ có 80 kịch bản.
- `--speed 10`: 1 giây thật bằng 10 giây mô phỏng. Đặt `--speed 30` để xem nhanh hơn.
- Thêm `--delays` để xem đường M3 khi robot bị trễ: bên trái chạy theo thứ tự, bên phải chạy theo giờ cố định. Vòng tròn đỏ là chỗ hai robot gần nhau dưới 0,5 m. Thêm `--methods fconnect+aware` để xem đường M5 thay vì M3.
- Nếu một trong hai phương pháp không lập được đường cho kịch bản đó, lệnh báo lỗi. Khi đó chọn số khác; các số trong bảng dưới đều chạy được.

Cách đọc màn hình:
- Bên trái là M3, bên phải là M5, chạy cùng đồng hồ. Dòng chữ trên mỗi bản đồ cho thời gian, số robot đang chờ và số robot đã tới đích.
- Đường đỏ là vùng giao nhau.
- Robot đúng kích thước thật (đĩa 0,5 m). Quầng màu 4 m quanh robot chỉ để nhìn thấy từ xa.
- Robot có nền đen là đang đứng chờ.
- Lăn chuột để phóng to, giữ chuột giữa để kéo.

**Số kịch bản.** Mỗi loại kịch bản chiếm 40 số, mỗi mức N chiếm 10 số:

| Loại | N = 2 | N = 4 | N = 8 | N = 16 |
|---|---|---|---|---|
| random_50 (đầu, đích ngẫu nhiên, cách nhau khoảng 50 m) | 0–9 | 10–19 | 20–29 | 30–39 |
| random_150 (cách nhau khoảng 150 m) | 40–49 | 50–59 | 60–69 | 70–79 |
| parallel (đi cùng chiều) | 80–89 | 90–99 | 100–109 | 110–119 |
| crossing (cắt ngang nhau) | 120–129 | 130–139 | 140–149 | 150–159 |
| swap (đổi chỗ, đi ngược chiều) | 160–169 | 170–179 | 180–189 | 190–199 |

**Một kịch bản đại diện cho mỗi môi trường × loại** (map_0, N = 8). Cách chọn: trong 10 kịch bản của ô, lấy kịch bản mà cả M3 và M5 đều lập được kế hoạch, và có tỉ số makespan M5/M3 gần trung vị nhất. Vì vậy đây là kịch bản điển hình, không phải kịch bản đẹp nhất. Ghi chú trong ngoặc là tổng thời gian chờ M3 / M5 (giây).

| Môi trường | random_50 | random_150 | parallel | crossing | swap |
|---|---|---|---|---|---|
| blobs_10 | 22 (0 / 0) | 61 (42 / 8) | 100 (3 / 0) | 147 (58 / 22) | 180 (0 / 0) |
| blobs_20 | 20 (0 / 2) | 64 (9 / 0) | 100 (79 / 1) | 144 (110 / 8) | 183 (0 / 0) |
| blobs_40 | 23 (12 / 0) | 68 (55 / 20) | 109 (743 / 766) | 143 (308 / 51) | 183 (74 / 35) |
| flappy_10 | 24 (5 / 6) | 65 (243 / 0) | 107 (1667 / 116) | 140 (1120 / 77) | 183 (931 / 9) |
| flappy_10_gap2 | 29 (41 / 0) | 63 (340 / 382) | 108 (1758 / 1507) | 140 (1167 / 441) | 180 (1147 / 739) |
| flappy_10_gap4 | 24 (125 / 1) | 61 (53 / 0) | 103 (1351 / 89) | 144 (1322 / 292) | 182 (502 / 15) |
| flappy_10_gap6 | 22 (9 / 0) | 68 (168 / 122) | 103 (665 / 47) | 148 (943 / 33) | 183 (480 / 105) |
| flappy_20 | 26 (7 / 0) | 62 (22 / 82) | 107 (268 / 12) | 148 (287 / 140) | 189 (115 / 24) |
| narrow_10 | 20 (38 / 0) | 68 (47 / 12) | 100 (285 / 16) | 141 (148 / 91) | 186 (145 / 0) |
| narrow_20 | 27 (85 / 32) | 61 (332 / 402) | 104 (818 / 929) | 143 (246 / 630) | 172, N = 4 (30 / 3) |
| rooms_10 | 23 (0 / 0) | 67 (0 / 0) | 108 (44 / 5) | 140 (2 / 7) | 181 (0 / 0) |
| rooms_10_gap2 | 29 (1 / 3) | 61 (7 / 10) | 105 (162 / 63) | 142 (171 / 30) | 180 (15 / 1) |
| rooms_10_gap4 | 25 (27 / 0) | 69 (2 / 0) | 103 (216 / 18) | 149 (39 / 5) | 183 (0 / 0) |
| rooms_10_gap6 | 27 (0 / 0) | 63 (0 / 0) | 103 (5 / 2) | 141 (30 / 1) | 182 (0 / 0) |
| rooms_20 | 23 (8 / 0) | 61 (14 / 0) | 106 (30 / 6) | 145 (49 / 0) | 184 (7 / 0) |

Ở narrow_20 × swap, không có kịch bản N = 8 nào mà cả hai phương pháp đều lập được, nên ô đó dùng N = 4. Muốn xem N khác trong cùng loại thì cộng hoặc trừ 10 vào số kịch bản, ví dụ 144 → 154 là crossing với N = 16. Cùng số kịch bản dùng được trên map 2, 3, 4, nhưng đó là kịch bản khác và có thể một phương pháp thất bại.

**Nên xem trước** (map_0):

| Lệnh (sau `$R/`) | Thấy gì |
|---|---|
| `flappy_10/map_0_result.json --scenario 107` | Khác biệt điển hình ở flappy: M3 xếp hàng ở khe, chờ 1667 s; M5 chờ 116 s, xong sớm hơn 245 s |
| `rooms_10/map_0_result.json --scenario 108` | Bản đồ nhiều lối: cả hai gần như không phải chờ |
| `flappy_10_gap2/map_0_result.json --scenario 108` | Ngoại lệ, khe một lối: M5 không tách được đường, cả hai đều chờ lâu |
| `narrow_20/map_0_result.json --scenario 143` | Trường hợp M5 kém hơn: M5 chờ 630 s, M3 chờ 246 s |
| `flappy_10_gap4/map_0_result.json --scenario 142 --delays` | Robot bị trễ: chạy theo thứ tự thì an toàn, chạy theo giờ cố định thì có va chạm (vòng đỏ) |

Tắt hết: Ctrl+C ở cả hai terminal và đóng cửa sổ RViz.

### 7.1. Danh sách sửa đổi so với code gốc (chi tiết)

Code gốc ở đây là nhánh `main`: code GVHD đưa (tag `code-goc`) cộng các sửa để reproduce (mục 6 của HUONG_DAN_RRT-FConnect.md). Mọi thay đổi dưới đây nằm trên nhánh `multi-path-planning`. Xem toàn bộ bằng `git diff main..multi-path-planning -- src`.

**Nguyên tắc.**
- Mọi thay đổi vào thuật toán đều nằm sau một cờ hoặc khoá JSON, mặc định giữ hành vi gốc.
- Sửa không đổi thuật toán (seed, giới hạn thời gian, giải phóng bộ nhớ) cũng mặc định giữ như cũ.
- Mỗi lần thêm hoặc sửa đều ghi vào bảng này, kèm lý do và cách kiểm.

**A. Sửa trong file của code gốc**

| File | Sửa gì | Vì sao | Mặc định | Kiểm tra | Ngày, người quyết |
|---|---|---|---|---|---|
| `sampler.h` | Thêm `setSeed(seed)`: đặt lại bộ sinh số ngẫu nhiên | Chạy lại được đúng một lần chạy; các phương pháp dùng cùng dãy số khi so sánh | Không gọi thì vẫn lấy `std::random_device` như cũ | Cùng seed cho cùng đường | 04/11, nhóm (thiết kế giai đoạn 1) |
| `brrt.h` (RRT-Connect) | `set_seed`, `set_time_limit`; trong vòng lặp, cứ 64 vòng xem đồng hồ, quá giới hạn thì dừng; `kd_free` hai cây cuối `brrt()`; bỏ qua vẽ khi `vis_ptr_` rỗng | Seed: như trên. Giới hạn thời gian: trước đây `search_time_` được đọc nhưng vòng lặp không dùng, một bài khó có thể chạy rất lâu. `kd_free`: mỗi lần `plan` rò bộ nhớ, chạy hàng nghìn lần thì hết RAM. `vis_ptr_`: node đa robot không vẽ | Giới hạn 0 = không giới hạn; không seed = ngẫu nhiên | Đồng hồ đơn điệu `ros::SteadyTime`; `kd_free` sau khi đã đo thời gian | 04/11, nhóm |
| `SOF_brrt_simple_case3.h` (RRT-FConnect) | (1) `set_seed`: `mt19937` lấy seed + số lần gọi thay cho `random_device`. (2) `set_time_limit` như RRT-Connect. (3) `kd_free` hai cây | Như `brrt.h` | Như `brrt.h` | Như trên | 04/11, nhóm |
| `SOF_brrt_simple_case3.h` | (4) I1, tia: `shootRays` cộng thêm `soft_len`, mỗi bước tia chỉ tính `1/(1 + soft_cost·w)`, trả `soft_len` thay `len` | Tia LEA quyết định trọng số các hướng lấy mẫu. Tia đi dọc đường robot trước bị tính ngắn đi, nên planner ít lấy mẫu theo hướng đó | Chỉ khi có trường mềm (`set_soft_field`, mode `aware`) và `soft_cost` > 0 | `aware` với mọi tham số 0 cho đường giống hệt `reserve` (15/15) | 29/11, người dùng giao làm I1 |
| `SOF_brrt_simple_case3.h` | (5) I1, APF: `heuristicSteer` gọi `softPush`, đẩy điểm mới ra xa đường robot trước một đoạn `soft_push`·(bước)·w | Kéo cây ra khỏi đường đã có, kể cả khi tia không đủ | Chỉ khi có trường mềm và `soft_push` > 0 | Như trên | 29/11, người dùng giao làm I1 |
| `SOF_brrt_simple_case3.h` | (6) `soft_push_safe`: nếu điểm sau khi đẩy nằm trong vật cản, hoặc đoạn nối tới nó bị chặn, giữ điểm chưa đẩy | Sweep vòng 1: lực đẩy hay đẩy điểm vào tường, vòng lặp đó bị bỏ, thời gian lập ×1,5–3,2. Có `safe`: cùng mức giảm vùng, ×1,30 thay vì ×1,55 | Bật, nhưng chỉ có tác dụng khi I1 bật | Sweep vòng 2 (KET_QUA, mục "I1") | 29/11, Claude tự quyết khi được giao làm liên tục |
| `testcase.h` | Đọc và ghi lại các khoá `seed`, `soft_cost`, `soft_push`, `soft_radius`, `soft_push_safe`, `soft_fallback`, `soft_time_limit` | Để chỉnh bằng file JSON tham số, và để file kết quả ghi lại cấu hình đã dùng | `seed` −1, `soft_*` 0, `soft_push_safe` true, `soft_fallback` false, `soft_time_limit` 0: tức là tắt | `paper_table1_final.json` không có các khoá này, nên đọc ra đúng mặc định | 04/11, 29/11, 30/11 |
| `brrt_simple_case1.h`, `goal_bias_brrt.h` | `set_seed` như RRT-FConnect | Để `test_planner` đặt seed cho mọi planner | Không seed = ngẫu nhiên | | 04/11, nhóm |
| `test_planner.cpp` | Nếu JSON có `seed` ≥ 0 thì đặt seed cho sampler và mọi planner | Chạy lại được thí nghiệm single robot | Không có khoá `seed` thì như cũ | | 04/11, nhóm |
| `occ_map.h`, `occ_map.cpp` | Thêm `inflateXY`, `saveBase`/`restoreBase`, `blockDisc`, `blockPath`, `connectedXY` | Nới vật cản theo bán kính robot, giữ chỗ điểm đầu/đích, chặn đường đã lập (M4), BFS kiểm tra còn lối | Hàm mới, code cũ không gọi. Chỉ ghi `occupancy_buffer_`, `isStateValid` giữ nguyên | `check_multi_paths.py`: khoảng cách tới vật cản ≥ 0,30 m | 04/11, nhóm |
| `CMakeLists.txt` | Thêm các chương trình `multi_robot_node`, `recompute_multi_zones`, `test_multi_zones`, `test_multi_shortcut`, `test_multi_soft` | Build code mới | Không đổi chương trình cũ | | 04/11–29/11 |
| `generate_dataset.py`, `dataset_map_generator.py` | Tham số `--gap-width` (độ rộng khe ở narrow, flappy, rooms), thay cho hằng số 20 | Sinh bản đồ khe hẹp `*_gap2/4/6` | 20, như cũ; thư mục chỉ thêm hậu tố khi khác 20 | | 04/11, nhóm |

**B. Code mới, không sửa vào code cũ**

| File | Làm gì | Bật bằng |
|---|---|---|
| `multi_robot_node.cpp`, `multi_robot.launch` | Node đa robot: lập đường lần lượt cho N robot, các mode `independent`, `reserve`, `separated`, `aware` | Chạy node này; `test_planner` không đổi |
| `multi/path_utils.h`, `multi/conflict_zones.h` | Độ dài, góc quay, tìm vùng giao nhau | Luôn dùng trong node đa robot |
| `multi/shortcut.h` | I3: rút gọn đường (`shortcutPath`, `segmentFreeXY`); `shortcutPathIndexed` cho I1 | Cờ `shortcut` |
| `multi/soft_field.h` | I1: lưới 0,25 m, mỗi ô giữ đoạn gần nhất của đường đã lập; trả khoảng cách chính xác, trọng số w, hướng đẩy, độ dài có trọng số | Mode `aware` |
| Trong `multi_robot_node.cpp`: I1 | Sau mỗi robot lập xong, thêm đường vào trường mềm; ở mode `aware`, rút gọn chỉ nhận đoạn không làm tăng độ dài có trọng số; param `order` (index, short_first, long_first) | Mode `aware`; `order` mặc định `index` |
| Trong `multi_robot_node.cpp`: `soft_fallback` | Nếu một robot lập có trường mềm thất bại, lập lại robot đó một lần không có trường mềm (seed khác), cộng cả hai lần vào thời gian; ghi `soft_fallbacks` cho mỗi lần chạy | Khoá JSON `soft_fallback`, mặc định tắt |
| Trong `multi_robot_node.cpp`: `soft_time_limit` (01/12, Claude đề xuất, người dùng đồng ý làm) | Khi `soft_fallback` bật, lần gọi có trường mềm dùng giới hạn thời gian ngắn hơn (`soft_time_limit` giây) thay cho 5 s, rồi đặt lại 5 s cho lần gọi sau. Vì sao: trên map_1, M5 + fallback tốn thời gian ×1,9 (×9,9 ở flappy_10_gap2), vì lần gọi có trường mềm thất bại đã tiêu hết 5 s trước khi lập lại | Khoá JSON `soft_time_limit` > 0 và `soft_fallback` bật; mặc định 0 = không đổi. Kết quả trên map_1 (01/12): thời gian giảm nhưng mất tác dụng của I1 (độ dài vùng 0,97), nên không dùng trong các lượt sau; giữ cờ để tái lập |
| `recompute_multi_zones.cpp` | Tính lại vùng trên đường đã lưu (sau sửa lỗi 22/11) | Chạy tay |
| `test/test_multi_*.cpp` | Kiểm thử vùng, rút gọn, trường mềm | Chạy tay |
| Script Python | Sinh kịch bản, chạy thí nghiệm (`--shortcut`, `--order`, `--map-ids`, `--canary`), kiểm tra độc lập, phân tích, vẽ, lưu trữ | Chạy tay |
| `build_results_xlsx.py` (09/12, người dùng yêu cầu, Claude viết; viết lại 10/12 khi người dùng thấy file khó đọc) | Đọc mọi thư mục kết quả trong `~/rrt_results/multi` (E1–E15). Từ 10/12 ghi hai file: `docs/data/KET_QUA_TONG_HOP.xlsx` (bản đọc: mỗi sheet một câu hỏi, ứng với một mục báo cáo, vài bảng nhỏ gộp rồi tách theo bản đồ, N, môi trường, loại kịch bản; thêm sheet bản đồ) và `docs/data/KET_QUA_LAN_CHAY.xlsx` (mỗi dòng một lần chạy). Vì sao tách: bản 09/12 dồn mọi thí nghiệm và mọi cách nhóm vào vài bảng 20–40 cột cùng 190 nghìn dòng lần chạy trong một file 26 MB, khó đọc. Cách tính tỉ số, CI giữ nguyên. `--runs-out` không bắt buộc (bỏ thì chỉ tạo file tổng hợp, nhanh hơn); sheet thí nghiệm không còn cột ngày vì báo cáo bỏ mọi mốc ngày | Chạy tay; chỉ đọc dữ liệu, không đổi kết quả nào |
| `plot_map_figures.py` (10/12, người dùng yêu cầu thêm ảnh bản đồ, Claude viết) | Vẽ 5 ảnh vào `docs/figures/maps/`: 12 môi trường của dataset gốc, biến thể khe hẹp có ô phóng to, 5 loại kịch bản, đường M3 trên 4 loại bản đồ, đường trước/sau rút gọn. Vì sao: báo cáo cần minh hoạ bản đồ nào dùng ở đâu | Chạy tay; chỉ đọc dataset, kịch bản và kết quả E9 |
| `plot_concept_figures.py` (10/12, người dùng yêu cầu bổ sung hình minh hoạ, Claude viết) | Vẽ 2 sơ đồ vào `docs/figures/concept/`: trường mềm I1 (Hình 5.1 của doc) và vùng, đồ thị phụ thuộc, deadlock, sửa tầng 1 (Hình 7.1). Hình vẽ tay theo mô tả thuật toán, không đọc dữ liệu | Chạy tay |

**Vì sao có `soft_fallback`.** RQ3 cho thấy ở khe chỉ có một lối, trường mềm từ robot đầu phủ kín khe, robot sau hết 5 s mà không qua được: success 91,0% → 79,0%. `soft_fallback` giữ I1 ở chỗ có nhiều lối, còn ở chỗ một lối thì chấp nhận đi chung như M3. Đã kiểm trên map_1 trước khi chạy map_0 (KET_QUA, mục "`soft_fallback`"). Đây là thay đổi Claude tự quyết khi được giao làm liên tục (30/11); người dùng đồng ý giữ, với điều kiện ghi rõ (30/11).

**Trục z.** Planner không giữ z cố định: mẫu ở chế độ khám phá có z ngẫu nhiên (`uniformSamplingOnce` lấy cả z), nên đỉnh của đường có thể nằm ở các lớp z khác nhau. Hai lớp trên sàn của bản đồ giống hệt nhau (đã kiểm tra trên một bản đồ mỗi loại). Vì vậy việc chặn làm trên mọi lớp z, và mọi khoảng cách, độ dài của phần đa robot đều đo trên XY.

---

## 8. Thiết kế thí nghiệm

| Hạng mục | Lựa chọn |
|---|---|
| Bản đồ | blobs_10/20/40, narrow_10/20, flappy_10/20, rooms_10/20 (có sẵn), cộng flappy_10 và rooms_10 với khe 2, 4, 6 m |
| Số robot N | 2, 4, 8, 16 |
| Kịch bản | `random_50`, `random_150`, `parallel`, `crossing`, `swap`. Mỗi (bản đồ, loại, N): 10 kịch bản × 1 lần chạy (ban đầu định 5 lần; giảm ngày 11/11, xem nhật ký quyết định) |
| Giới hạn (chốt sau thăm dò 11/11) | Mỗi lần gọi planner: 5 s. Cả N robot: 60 s. M4 chỉ chạy khi N ≤ 8 (`--separated-max-n 8`). Không dùng giới hạn 100.000 vòng của single robot: với nó chỉ 5–18% số robot tìm được đường trên blobs_40, với 5 s là 90–100% (thử 10 robot mỗi loại) |
| Báo cáo | Trung vị và IQR; tỉ lệ kèm khoảng tin cậy bootstrap theo kịch bản |

**Phương pháp so sánh:**

| Mã | Phương pháp | Tên trong code | Dùng để |
|---|---|---|---|
| M0 | RRT-Connect [40], từng robot độc lập | `connect+independent` | Baseline |
| M1 | RRT-FConnect, từng robot độc lập | `fconnect+independent` | RQ1 |
| M2 | RRT-Connect + giữ chỗ | `connect+reserve` | Baseline của M3 |
| **M3** | **RRT-FConnect + giữ chỗ** | `fconnect+reserve` | Phương pháp chính |
| M4 | Tách hẳn: RRT-FConnect lập lần lượt, ngắn trước; đường đã lập thành vật cản; bị chặn thì đưa robot đó lên đầu rồi lập lại, tối đa N lần | `fconnect+separated` | Mức nghiêm ngặt nhất, không cần giai đoạn 2. RQ4 |
| M5 | M3 + I1 | `fconnect+aware` (đã làm 29/11) | RQ3 |
| M6 | M3 + I2 | bỏ (04/12) | Bản đồ có tường |
| M7 | M3 + I3 | cờ `--shortcut` (đã làm 22/11) | Độ dài, độ trơn, số vùng |

**Tiêu chí:** như mục 2.
- Bảng chính: success, tổng độ dài, số vùng giao nhau, tỉ lệ chồng chéo, thời gian lập.
- Bảng phụ: số vùng có điểm đầu, đích; vùng đối đầu; các loại thất bại.

**Bài học từ lần reproduce, áp dụng ngay:**
- Mọi thay đổi đặt sau cờ, mặc định là hành vi cũ.
- **Đo thời gian bằng đồng hồ đơn điệu** (`ros::SteadyTime`, `std::chrono::steady_clock`), và kiểm tra đồng hồ WSL trước khi chạy (mục 2b của [HowToRunCode.md](HowToRunCode.md)).
- Chạy baseline xen kẽ và so tỉ lệ thời gian, vì tốc độ CPU của laptop thay đổi theo điện năng và nhiệt.
- Tỉ lệ thời gian có sai số ngẫu nhiên lớn: ±8–15% với 1000 lần chạy, tới ±47% với 300 lần. Phải chạy đủ số lần và kèm khoảng tin cậy.
- Kiểm tra kịch bản có lời giải (BFS) ngay khi sinh.
- Cố định seed và ghi seed vào JSON kết quả.

### Kết quả thăm dò (11/11/2026)

Mục đích: chốt giới hạn và ước lượng thời gian trước khi chạy đủ bảng. 15 môi trường (9 môi trường ở trên và các biến thể khe), mỗi môi trường 1 bản đồ (map_0), 20 kịch bản (5 loại × N = 2, 4, 8, 16), 1 lần chạy, M0–M4, giới hạn như bảng trên. Kết quả ở `~/rrt_results/multi/probe/` trong WSL.

**Thời gian chạy** (một tiến trình, 95 lần chạy mỗi bản đồ): bản đồ thưa 1–2 phút (blobs_10/20, flappy_10, narrow_10, rooms_10, flappy_10_gap4); 2–11 phút (flappy_10_gap6, rooms_10_gap4/gap6, rooms_20, flappy_20, rooms_10_gap2); 15–25 phút (flappy_10_gap2, blobs_40, narrow_20). Tổng 1,73 giờ. Ở bản đồ thưa, gần hết thời gian là của M4 với N = 8; ở bản đồ khó thì cả 5 phương pháp đều chậm, nặng nhất là N = 16.

**Số lần thành công** (cột M4 tính trên N = 2, 4, 8):

| Môi trường | M0 `connect+independent` | M1 `fconnect+independent` | M2 `connect+reserve` | M3 `fconnect+reserve` | M4 `fconnect+separated` |
|---|---|---|---|---|---|
| blobs_10 | 20/20 | 20/20 | 20/20 | 20/20 | 13/15 |
| blobs_20 | 20/20 | 20/20 | 20/20 | 20/20 | 10/15 |
| blobs_40 | 18/20 | 15/20 | 16/20 | 15/20 | 4/15 |
| narrow_10 | 20/20 | 20/20 | 20/20 | 20/20 | 5/15 |
| narrow_20 | 6/20 | 12/20 | 5/20 | 11/20 | 0/15 |
| flappy_10 | 20/20 | 20/20 | 20/20 | 20/20 | 3/15 |
| flappy_10_gap2 | 6/20 | 9/20 | 6/20 | 8/20 | 1/15 |
| flappy_10_gap4 | 20/20 | 20/20 | 20/20 | 20/20 | 2/15 |
| flappy_10_gap6 | 20/20 | 20/20 | 20/20 | 20/20 | 3/15 |
| flappy_20 | 20/20 | 19/20 | 20/20 | 20/20 | 0/15 |
| rooms_10 | 20/20 | 20/20 | 20/20 | 20/20 | 11/15 |
| rooms_10_gap2 | 17/20 | 17/20 | 16/20 | 18/20 | 4/15 |
| rooms_10_gap4 | 20/20 | 20/20 | 20/20 | 20/20 | 8/15 |
| rooms_10_gap6 | 20/20 | 20/20 | 20/20 | 20/20 | 8/15 |
| rooms_20 | 20/20 | 20/20 | 20/20 | 20/20 | 9/15 |
| **Tổng** | 89.0% | 90.7% | 87.7% | 90.7% | 36.0% |

Nhận xét (mỗi ô chỉ có 1 bản đồ và 1 lần chạy, nên đây là dấu hiệu, chưa phải kết luận):
- **Thất bại của M0–M3 dồn vào 4 bản đồ**: narrow_20, flappy_10_gap2, blobs_40, rooms_10_gap2. Ở 11 bản đồ còn lại gần như 100%. Mọi thất bại của M0–M3 đều là `planner_limit` (BFS xác nhận có đường), không có `no_path`.
- **RRT-FConnect thành công nhiều hơn RRT-Connect ở hai bản đồ khó nhất**: narrow_20 12/20 so với 6/20 (độc lập), 11/20 so với 5/20 (giữ chỗ); flappy_10_gap2 9/20 so với 6/20. Ở blobs_40 thì ngược lại (15 so với 18). Cần bảng đầy đủ để biết chênh lệch có thật không.
- **Giữ chỗ không làm giảm success rõ rệt** (M3 90.7% bằng M1), và đưa số vùng có điểm đầu, đích về 0 như thiết kế. Không lần nào phải bỏ giữ chỗ vì chặn lối robot khác.
- **Tách hẳn (M4) thất bại nhanh theo N**: 67% với N = 2, 33% với N = 4, 8% với N = 8. Phần lớn là `blocked` (132 lần), tức đường đã lập chặn hết lối của robot sau. Đây là lý do cần cho phép đường đi gần nhau và để giai đoạn 2 lo phần thứ tự.
- **Thời gian**: RRT-FConnect so với RRT-Connect (bảng gộp mọi môi trường của `analyze_multi.py --merge-envs`) dao động 0.4–1.35 lần, khoảng tin cậy rộng vì mỗi ô chỉ có 15 lần chạy.

**Quyết định từ thăm dò:**
- Giữ giới hạn 5 s / 60 s. Thất bại chỉ tập trung ở 4 bản đồ khó; tăng giới hạn sẽ kéo dài chủ yếu ở chính các bản đồ đó (đã chiếm phần lớn thời gian chạy).
- Giữ M4 chỉ đến N = 8: với N = 8 nó đã gần như luôn `blocked`, và là phương pháp tốn thời gian nhất.
- Thiết kế ban đầu (5 bản đồ × 10 kịch bản × 5 lần chạy) gấp 250 lần thăm dò, tức khoảng 16–31 ngày máy với một tiến trình. Giảm còn 1 lần chạy mỗi kịch bản (gấp 50 lần, khoảng 3,6 ngày). Độ biến thiên vẫn đến từ 50 kịch bản khác nhau mỗi ô (môi trường, loại, N).
- Kiểm tra độc lập (`check_multi_paths.py --every 10`, 1/10 số lần chạy thành công, chạy `nice` song song với thí nghiệm đầy đủ): 122 lần chạy, 0 vi phạm; đường gần vật cản nhất cách 0,50 m (yêu cầu ≥ 0,30 m). Bản kiểm tra đủ (mất hơn 10 phút) chạy sau khi thí nghiệm đầy đủ xong.
- Khi sinh kịch bản đầy đủ, 240/15.000 kịch bản không sinh được: flappy_10_gap2/map_1 và flappy_10_gap4/map_4 bị bít (vùng lớn nhất chỉ 60% ô trống), nên chỉ có `random_50`, `random_150`. Đúng như đã biết ở mục 3.4.

### Kết quả đầy đủ (16/11/2026)

Đã chạy 75/75 map và chạy lại `blobs_20/map_0` trong 21 phút, giữ máy thức, cùng cấu hình và seed. Lượt cũ bị nhiễu cả thời gian lẫn success; không thể chỉ sửa cột thời gian. Kiểm tra độc lập đủ 53.727 bản ghi planner báo thành công phát hiện **24 bản ghi thiếu vùng xung đột**, không bỏ qua bản ghi nào; clearance nhỏ nhất 0,465 m, đạt yêu cầu 0,30 m. Chưa đạt điều kiện không có vi phạm của mục 1.9.

Bảng M0–M4, CI, năm hình, đối chiếu lượt cũ/mới và định danh toàn bộ vi phạm: [KET_QUA_MULTI_ROBOT.md](KET_QUA_MULTI_ROBOT.md). Bảng chính dùng cùng N = 2,4,8; bản ghi vi phạm được tính là thất bại và loại khỏi thống kê chi phí thành công. Nguyên nhân đã xác minh trên một ca: lấy mẫu đường theo bước 0,1 m cho khoảng cách 0,6023 m trong khi khoảng cách đoạn–đoạn thật là 0,5743 m, làm bỏ sót vùng ở ngưỡng D = 0,6 m.

### Sửa lỗi bỏ sót vùng (22/11/2026)

**Lỗi là gì.** Để biết hai đường có đi gần nhau dưới D = 0,6 m hay không, `findConflictZones` đặt điểm cách nhau 0,1 m dọc mỗi đường rồi so khoảng cách giữa các điểm. Hàm đặt điểm (`resample`) **bỏ mất các đỉnh gốc** của đường. Ở chỗ đường gấp khúc, đỉnh nhô ra nằm giữa hai điểm, nên bị "cắt góc". Ở scenario 187 của `blobs_20/map_0`, hai góc nhọn của robot 2 và 5 thực ra cách nhau 0,574 m, nhưng các điểm gần nhất lại cách nhau 0,602 m > D, nên vùng bị bỏ sót. Mô phỏng lại cho thấy cả 24 vi phạm đều do cùng nguyên nhân này.

**Đã sửa** (commit `9ddc01f`):
1. `resample` ([path_utils.h](../src/path_finder/include/path_finder/multi/path_utils.h)) giữ lại mọi đỉnh của đường.
2. Thêm `vertexGuard` ([conflict_zones.h](../src/path_finder/include/path_finder/multi/conflict_zones.h)). Hàm này lấy từng đỉnh của đường này đo **chính xác** tới các đoạn thẳng của đường kia. Hai đường không cắt nhau luôn gần nhau nhất tại một đỉnh của một trong hai đường, nên cách này không bỏ sót chỗ nào gần hơn D. Chỗ nào việc so điểm bỏ sót thì được thêm thành vùng, hoặc nới vùng bên cạnh.
3. Kiểm thử mới trong `test_multi_zones`:
   - đúng ca hai góc nhọn của scenario 187;
   - một góc cách giữa cạnh 0,599 m;
   - 6.000 cặp đường ngẫu nhiên, một nửa được đẩy tới sát D (±3 mm), so với khoảng cách thật.

   Kết quả: không bỏ sót, không thừa. Khi tắt bước 2, kiểm thử báo 133 cặp bị bỏ sót, tức kiểm thử đủ nhạy.
4. Công cụ `recompute_multi_zones` tính lại vùng từ các đường đã lưu và ghi ra file mới, không ghi đè file gốc. Planner không bị ảnh hưởng, nên **không phải chạy lại 3,6 ngày**.

**Kết quả (22/11).** Tính lại vùng cho 75 map vào `~/rrt_results/multi/full/analysis/results_rezoned`. `check_multi_paths.py` cho **0 vi phạm trên 53.727 bản ghi**. Số liệu vùng đổi rất ít: tổng số vùng +0,5%, độ dài vùng +0,2–0,3%, chồng chéo +0,0005, nên kết luận RQ1, RQ2, RQ4 giữ nguyên. Bảng mới: [data/multi_full_rezoned](data/multi_full_rezoned/tables.md); chi tiết ở KET_QUA_MULTI_ROBOT.md, mục "Sửa lỗi bỏ sót vùng".

### Kết quả I3: rút gọn đường (21–22/11/2026)

**Làm gì.** Bật `--shortcut`. Sau khi planner trả đường cho một robot, từ mỗi đỉnh nhảy thẳng tới đỉnh xa nhất còn nối được mà không đụng vật cản, trên đúng bản đồ của robot đó (đã nới vật cản, đã giữ chỗ điểm đầu/đích). Kết quả tất định, mỗi lần chạy tốn trung vị 2,8 ms. Đường gốc vẫn được lưu (`path_raw`), nên mỗi lần chạy cho cả số liệu trước và sau trên **cùng một đường**.

**Chạy:** M0–M3, map_0 của 15 môi trường, đủ 200 kịch bản (khoảng 2.400 lần chạy thành công mỗi phương pháp). Bộ kiểm tra độc lập: khoảng cách tới vật cản nhỏ nhất 0,481 m, đạt yêu cầu 0,30 m. Có 2 lần thiếu vùng, do lỗi cũ ở trên.

**Kết quả (M3; M0–M2 gần như giống hệt).** Tỉ số là sau/trước, kèm CI 95%:

| Chỉ số | Sau / trước | Ý nghĩa |
|---|---|---|
| Tổng độ dài | 0,834 [0,833; 0,836] | Đường ngắn hơn 17% |
| Tổng góc quay | 0,062 | Gần như hết gấp khúc |
| Số vùng | 0,506 [0,497; 0,515] | **Giảm một nửa**, giai đoạn 2 phải xếp ít vùng hơn hẳn |
| Độ dài nằm trong vùng | 0,696 [0,678; 0,714] | Giảm 30% |
| Số cặp robot có xung đột | 0,985 | Gần như không đổi: rút gọn gộp các vùng vụn, không tách được các đường |
| Tỉ lệ chồng chéo (trung bình) | 0,223 → 0,212 | Giảm ít. Ở flappy giảm mạnh (flappy_10: 0,43 → 0,34); ở blobs và rooms tăng nhẹ (blobs_40: 0,19 → 0,23), vì đường thẳng hơn dồn vào cùng một lối |

**Kết luận:** I3 có ích và rẻ: đường ngắn hơn, trơn hơn, số vùng giảm một nửa. Nhưng I3 không giải quyết việc các đường đi chung lối; đó là mục tiêu của I1.

**Lưu ý về số liệu:**
- Laptop chạy chậm khoảng 2,5 lần trong gần cả lượt chạy. Cùng số vòng lặp, tốn 22,0 s thay vì 8,8 s; đo lại sau đó thì bình thường. Planner dừng theo giới hạn 5 s nên nhiều bài khó thất bại hơn lượt 75 map. Vì vậy **không dùng success và thời gian của lượt này**.
- Các tỉ số hình học trên vẫn đúng, vì chúng so trước/sau trên cùng đường. Ở narrow_20, blobs_40 và flappy_10_gap2 còn ít ca thành công (29, 75, 86), nghiêng về bài dễ.
- Vùng đã tính lại bằng code đã sửa. Kiểm tra độc lập: 9.708 bản ghi, 0 vi phạm. Bảng: [docs/data/i3](data/i3/tables.md), tạo bằng `analyze_shortcut.py`.

### Kết quả I1: planner biết đường robot khác (29–30/11/2026)

**Làm gì.** M5 (`fconnect+aware`) so với M3, cả hai bật rút gọn, chạy chung một lượt, xen kẽ từng kịch bản. Cấu hình chọn trên map_1 (cost 10, push 2, radius 0,6, safe, thứ tự `index`). map_0 × 15 môi trường × 200 kịch bản. Kiểm tra độc lập: 5099 lần chạy, 0 vi phạm.

| Chỉ số (M5/M3, 2351 ca cả hai thành công) | Tỉ số [CI 95%] |
|---|---|
| Độ dài vùng | **0,478** [0,466; 0,489] |
| Vùng đối đầu | 0,684 [0,661; 0,705] |
| Tổng độ dài | 1,022 [1,020; 1,024] |
| Số vùng | 1,197 [1,183; 1,211] |
| Số cặp robot có xung đột | 0,997 [0,992; 1,002] |
| Thời gian lập | 1,375 [1,329; 1,425] (vòng lặp ×1,24, mỗi vòng ×1,11) |

Success: M3 2729/3000, M5 2370/3000. Gần như toàn bộ phần mất nằm ở khe một lối và bản đồ dày (flappy_10_gap2, rooms_10_gap2, narrow_20, blobs_40). Robot đầu đi qua khe, trường mềm phủ kín khe, robot sau hết 5 s. 8 môi trường có nhiều lối không mất ca nào (1599 → 1600).

**Kết luận RQ3:** giả thuyết đúng ở phần chồng chéo (giảm hơn một nửa, đường chỉ dài thêm 2%) và sai ở phần "tách robot": số cặp xung đột không đổi. Ở chỗ hẹp, I1 làm giảm success, cần `soft_fallback` hoặc trường mềm yếu hơn ở khe. Chi tiết, bảng theo môi trường/N/loại: [KET_QUA_MULTI_ROBOT.md](KET_QUA_MULTI_ROBOT.md), mục "Thí nghiệm RQ3"; [data/i1](data/i1/tables.md).

**Bản có `soft_fallback` (30/11–01/12).** Lần lập có trường mềm thất bại thì lập lại robot đó không có trường mềm. Chạy lại cả M3 và M5 trên map_0: success M3 2776, M5 2783; độ dài vùng 0,521 [0,509; 0,533]; vùng đối đầu 0,731; đường 1,024; cặp xung đột 0,997; thời gian ×2,09. Chi tiết: KET_QUA_MULTI_ROBOT.md, mục "RQ3 với `soft_fallback`"; [data/i1_fallback](data/i1_fallback/tables.md).

**Map 2–4 (01–05/12).** Cùng cấu hình, không chỉnh gì thêm. Gộp map 0, 2, 3, 4 (11.880 kịch bản): success M3 10.494, M5 10.619; độ dài vùng 0,525 [0,518; 0,531]; vùng đối đầu 0,717; đường 1,024; cặp xung đột 0,999; thời gian ×1,93. Từng map: độ dài vùng 0,521 / 0,553 / 0,534 / 0,477, thời gian ×2,09 / 2,02 / 1,82 / 1,70. Kết luận RQ3 giữ nguyên trên nhiều bản đồ. Chi tiết: KET_QUA_MULTI_ROBOT.md, mục "Map 2–4"; [data/i1_fallback_all](data/i1_fallback_all/tables.md), từng map ở `data/i1_fallback_map{2,3,4}`.

**Lưu ý về đo:** laptop nóng lên sau mỗi map dài, canary sau map vượt 1,15. flappy_10_gap2 giữ lần chạy thứ hai (chi phí mỗi vòng hai lần chạy khớp 1,5%); từ 23:27 29/11 ngưỡng canary 0,30. Tỉ số thời gian không bị ảnh hưởng vì hai phương pháp xen kẽ.

---

## 9. Hướng dẫn làm tiếp và bảng theo dõi

Mục này nói **làm gì tiếp theo, theo thứ tự nào, sửa ở đâu trong code, và khi nào coi là xong**. Ước lượng tính cho một người làm toàn thời gian.

### Quy ước làm việc
- Mỗi giai đoạn làm trên một branch tách từ `main`. Giai đoạn 1: `multi-path-planning`. Xong và kiểm thử rồi mới gộp vào `main`.
- Thay đổi trong planner đặt sau cờ JSON, mặc định là hành vi cũ. Trước khi gộp, chạy kiểm thử hồi quy: cùng seed phải cho cùng kết quả.
- Đo thời gian bằng đồng hồ đơn điệu. Trước thí nghiệm dài, kiểm tra đồng hồ WSL (mục 2b của [HowToRunCode.md](HowToRunCode.md)).
- **Thí nghiệm dài thì bật `--canary src/path_finder/config/multi_canary.json`** trong `run_multi_experiments.py`. Trước và sau mỗi bản đồ, script chạy lại 15 kịch bản cố định (khoảng 13 s) và so thời gian mỗi vòng lặp với lần đo đầu:
  - Máy chậm hơn 15% trước khi vào bản đồ: chờ 5 phút rồi đo lại; sau 6 lần vẫn chậm thì dừng.
  - Máy chậm sau khi xong bản đồ: kết quả bản đồ đó được để riêng (`*_result.slow.*.json`) và sẽ chạy lại ở lần sau.

  Nhật ký ghi ở `<out>/_canary/canary_history.txt`.
- Xong một việc: đánh dấu `[x]` và ghi ngày vào bảng, ghi kết quả hoặc vấn đề vào nhật ký tiến độ. Quyết định mới thì ghi vào nhật ký quyết định.

### Chia việc cho hai người (đề xuất)
| Người | Phụ trách |
|---|---|
| A: planner | Các cải tiến I1, I2 (1.10, 1.11), thí nghiệm RQ1, RQ3 |
| B: thí nghiệm | Chạy hàng loạt và phân tích, cải tiến I3 (1.12), thí nghiệm RQ2, RQ4 |
| Cả hai | Chốt câu hỏi và đọc tài liệu, viết báo cáo |

*04/12: người dùng giao cho thành viên còn lại chuẩn bị buổi báo cáo giai đoạn 1 với GVHD: slide từ tài liệu họp, trình bày, ghi biên bản và các quyết định. Người dùng (cùng Claude) cung cấp số liệu, hình kết quả, rồi làm code giai đoạn 2.*

### Chuẩn bị (song song, không chặn việc code)

**Chốt câu hỏi.** Họp với GVHD, trả lời mục 10. Câu quan trọng nhất là Q1: chia hai giai đoạn và bỏ các kịch bản sự cố.

**Đọc tài liệu.** Mỗi bài trả lời câu hỏi dưới đây, rồi ghi 3–5 dòng ngay dưới mục tham khảo đó ở mục 11:
- [12]: vùng tới hạn được tính thế nào, robot dừng chờ ở đâu, thứ tự được chọn và sửa ra sao?
- [13]: ADG được xây từ kế hoạch thế nào, khi nào một robot được đi tiếp?
- [20]: luật RPP và điều kiện "hạ tầng hợp lệ" áp dụng cho bản đồ rooms thế nào?
- [46]: cơ chế phạt của PathFinder có thể chuyển sang tia LEA và APF thế nào (cho I1)?

| # | Việc | Ước lượng | Trạng thái | Ghi chú |
|---|---|---|---|---|
| C.1 | Reproduce, có cấu hình khớp paper | – | [x] | `paper_table1_final.json`; lần 9 của KET_QUA_REPRODUCE.md |
| C.2 | Giải thích phần số vòng lặp còn lệch | 1–2 ngày | [x] | 28/10: do code bỏ mẫu nằm trong vật cản (H9) |
| C.3 | Chốt câu hỏi mục 10 với GVHD | 0.5 ngày | [ ] | |
| C.4 | Đọc [12], [13], [20], [46], ghi tóm tắt | 2–3 ngày | [ ] | Ưu tiên [12] |

### Giai đoạn 1: path planning trên bản đồ tĩnh (khoảng 3 tuần)

**Mục tiêu:** có N đường và các vùng giao nhau, đo được và tự kiểm tra được đúng sai. Trả lời RQ1–RQ4.

**Đã chạy đủ 75 bản đồ, kiểm tra và lập báo cáo (16/11).** Lệnh chạy: mục 7 của [HowToRunCode.md](HowToRunCode.md). Kết quả đầy đủ, lượt chạy lại `blobs_20/map_0` và lỗi thiếu vùng xung đột được ghi ở [KET_QUA_MULTI_ROBOT.md](KET_QUA_MULTI_ROBOT.md). Cần xử lý lỗi bộ phát hiện vùng trước khi coi điều kiện kiểm tra độc lập của 1.9 đã đạt, rồi làm I3 (1.12).

**Tình hình 22/11 và việc tiếp theo, theo thứ tự:**
1. ~~Đóng 1.9~~ **xong 22/11**: kiểm tra lại cho 0 vi phạm; bảng mới ở `docs/data/multi_full_rezoned`, bảng 16/11 giữ nguyên.
2. ~~Chốt bảng I3~~ **xong 22/11**: KET_QUA_MULTI_ROBOT.md, mục "I3".
3. **Họp GVHD (C.3):** báo kết quả 75 map và I3, chốt mục 10, và hỏi có cần dòng M7 trong bảng chính 75 map không. Nếu cần, viết thêm chế độ rút gọn trên đường đã lưu (vài giờ); không chạy lại 3 ngày.
4. **I1 (1.10), đóng góp chính.** I3 đã cho thấy rút gọn gộp được vùng vụn nhưng không tách được các đường (số cặp xung đột gần như giữ nguyên). Muốn các đường tách ra thì planner phải biết đường của robot khác. Nên làm I1 trên nền M3 + I3.
5. Song song: đọc tài liệu (C.4), viết chương reproduce (R.2).

**Xong khi:**
- không nới, không chặn thì single robot chạy như trước: cùng seed cho cùng kết quả, chi phí mỗi vòng không đổi quá mức nhiễu;
- `check_multi_map.py` và `check_multi_paths.py` không báo sai;
- có bảng ở mục 8 cho M0–M4 trên đủ 9 môi trường và các biến thể khe;
- mỗi cải tiến có bảng so với M3 và một kết luận có ích hay không. Kết luận "không có ích" cũng ghi lại.

| # | Việc | Ước lượng | Trạng thái | Ghi chú |
|---|---|---|---|---|
| 1.1 | Seed cố định | 0.5 ngày | [x] 04/11 | Cùng seed: 40/40 bản ghi giống hệt trên 4 planner. Không seed: 0/40 |
| 1.2 | Bản đồ: nới, chặn, khôi phục, BFS | 1–2 ngày | [x] 04/11 | So từng ô với bản Python trên 5 bản đồ: không lệch |
| 1.3 | Giới hạn thời gian, giải phóng cây kd | 0.5 ngày | [x] 04/11 | Chi phí mỗi vòng so với build cũ: −1% tới +5.5%, trong mức nhiễu đã biết |
| 1.4 | Tìm vùng giao nhau kèm kiểm thử; node, launch, JSON kết quả | 3–4 ngày | [x] 04/11 | `test_multi_zones` đạt |
| 1.5 | Sinh kịch bản N robot | 1 ngày | [x] 04/11 | |
| 1.6 | Kiểm tra độc lập, phân tích, vẽ hình | 2 ngày | [x] 04/11 | Vẽ bằng `plot_multi_paths.py` thay cho RViz, để dùng được trong báo cáo |
| 1.7 | Bản đồ khe 2, 4, 6 m | 0.5–1 ngày | [x] 04/11 | Chỉ flappy, rooms (mục 3.4). Lưu ở `dataset_maps_gap.tar.gz` |
| 1.8 | Chạy thăm dò, chốt giới hạn | 1 ngày | [x] 11/11 | 15/15 môi trường, 1,73 giờ. Giữ 5 s / 60 s, M4 đến N = 8. Kết quả: mục 8, "Kết quả thăm dò" |
| 1.9 | Thí nghiệm RQ1, RQ2, RQ4 (M0–M4) | khoảng 3,6 ngày máy | [x] 22/11 | 16/11: đã chạy 75/75 map, chạy lại `blobs_20/map_0`; bảng và hình ở [KET_QUA_MULTI_ROBOT.md](KET_QUA_MULTI_ROBOT.md). Kiểm tra độc lập phát hiện 24 bản ghi thiếu vùng. 22/11: sửa lỗi (`9ddc01f`), tính lại vùng trên đường đã lưu: 0 vi phạm. Bảng mới `docs/data/multi_full_rezoned` |
| 1.10 | I1: planner biết đường của robot khác, kèm so các cách chọn thứ tự | 3–4 ngày | [x] 29/11 | Mode `fconnect+aware`, `soft_*` trong JSON, `--order`. Sweep trên map_1: [data/i1_sweep](data/i1_sweep/round2.md). Thứ tự lập không ảnh hưởng |
| 1.11 | ~~I2: heuristic biết tường~~ | 2 ngày | bỏ | 04/12: người dùng quyết bỏ, xem nhật ký quyết định |
| 1.12 | I3: rút gọn đường | 1 ngày | [x] 22/11 | Cờ `--shortcut`. M0–M3 trên map_0 × 15 môi trường: độ dài −17%, số vùng −49%, số cặp xung đột gần như không đổi. Vùng đã tính lại bằng code đã sửa. Mục 8, "Kết quả I3" |
| 1.13 | Thí nghiệm RQ3 | 2 ngày | [x] 30/11 | M5 vs M3, map_0 × 15 môi trường: độ dài vùng ×0,48, đường +2%, success 91,0% → 79,0% (khe một lối). Với `soft_fallback`: success M3 2776, M5 2783, độ dài vùng ×0,52, thời gian ×2,1. Mục 8, "Kết quả I1" |

### Giai đoạn 2: phối hợp (khoảng 3 tuần, chi tiết hoá khi tới)

**Mục tiêu:** từ N đường và các vùng giao nhau của giai đoạn 1, ra kế hoạch chạy được không va chạm. Trả lời RQ5. Thiết kế ở mục 5.6.

| # | Việc | Ước lượng | Trạng thái | Ghi chú |
|---|---|---|---|---|
| 2.1 | Thứ tự qua vùng, đồ thị phụ thuộc, phát hiện deadlock (B1) | 3–4 ngày | [x] 06/12 | `coordinate_multi.py`. Thử trên map_0: M3 deadlock 166/2776, M5 44/2783 |
| 2.2 | Sửa deadlock (B2) | 2–3 ngày | [x] 06/12 | Đổi thứ tự, rồi thứ tự ưu tiên chung, thay cho lập lại đường (mục 5.6). Map 0, 2, 3, 4: gỡ hết 725 kịch bản deadlock |
| 2.3 | Thời gian chờ, vận tốc, mô phỏng, kiểm tra va chạm (B3) | 4–5 ngày | [x] 06/12 | Lập lịch, kiểm tra độc lập, robot bị trễ; baseline chạy theo giờ cố định và không phối hợp |
| 2.4 | Thí nghiệm RQ5 | 2 ngày | [x] 06/12 | `analyze_rq5.py`, [data/rq5](data/rq5/tables.md). Chạy trước buổi họp; nếu GVHD đổi phạm vi thì chạy lại mất 2 phút |
| 2.5 | Thứ tự tốt hơn: tìm kiếm cục bộ (mở rộng) | 2–3 ngày | [x] 07/12 | `--improve local`, [data/rq5_ls](data/rq5_ls/tables.md). KET_QUA, mục "Thứ tự qua vùng tốt hơn" |
| 2.6 | Độ nhạy theo mức trễ | 1 giờ | [x] 07/12 | Thêm 3 mức trễ, không sửa code: [p05_d5](data/rq5_delay_p05_d5/tables.md), [p05_d60](data/rq5_delay_p05_d60/tables.md), [p10_d20](data/rq5_delay_p10_d20/tables.md). KET_QUA, mục "Độ nhạy theo mức trễ" |

### Báo cáo
| # | Việc | Trạng thái |
|---|---|---|
| R.1 | Chương tổng quan: mục 1–4 | [ ] |
| R.2 | Chương reproduce single robot | [ ] |
| R.3 | Chương phương pháp: mục 5, 7 | [~] Báo cáo tổng hợp phần đa robot nằm trên Claude Doc [https://claude.ai/artifact/SvhDY8ktwkH11VB6rHLuvE](https://claude.ai/artifact/SvhDY8ktwkH11VB6rHLuvE) (từ 10/12; trước đó là `docs/BAO_CAO_NHAP.md`, đã xoá): kiến thức nền, kiến trúc code nền, quy ước, giai đoạn 1 (chương 5), giai đoạn 2 (chương 7), toàn bộ code thêm/sửa (chương 9), quy trình chạy (chương 10) |
| R.4 | Chương thí nghiệm | [~] chương 6 (giai đoạn 1) và 8 (giai đoạn 2) của báo cáo trên Claude Doc, trình bày bao quát; thống kê chi tiết mọi thí nghiệm ở [data/KET_QUA_TONG_HOP.xlsx](data/KET_QUA_TONG_HOP.xlsx), cũng đính kèm trong doc (chương 12) |

### Nhật ký quyết định
| Ngày | Quyết định | Căn cứ | Người |
|---|---|---|---|
| 28/10/2026 | ~~Hướng chính: prioritized + RPP + SI-RRT-FConnect (lập kế hoạch không gian–thời gian)~~. Thay bằng quyết định ngày 29/10 | Bản 28/10 của tài liệu | |
| 28/10/2026 | Đo thời gian bằng đồng hồ đơn điệu; trên máy chạy WSL thì mask `systemd-timesyncd` | Lần 7 của KET_QUA_REPRODUCE.md | |
| 29/10/2026 | ~~Hướng chính: lập kế hoạch tĩnh (đường RRT-FConnect + thứ tự qua vùng giao nhau, xong trước khi chạy) và xử lý sự cố khi chạy~~. Thay bằng quyết định ngày 04/11 | Yêu cầu của nhóm | |
| 04/11/2026 | Chia hai giai đoạn: trước mắt path planning trên bản đồ tĩnh, đường được đi gần nhau; thứ tự qua vùng giao nhau, chờ và vận tốc là giai đoạn sau. Bỏ các kịch bản sự cố S1–S8. Đường tách hẳn nhau chỉ là baseline | Yêu cầu của nhóm; mục 1 | |
| 04/11/2026 | r = 0.25 m, m = 0.1 m; bỏ narrow_40, flappy_40, rooms_40 | Đo trên 60 bản đồ; mục 3.3 | |
| 11/11/2026 | Giữ giới hạn 5 s mỗi lần gọi planner, 60 s cho cả N robot; M4 chỉ chạy khi N ≤ 8 | Thăm dò; mục 8, "Kết quả thăm dò" | |
| 11/11/2026 | Thí nghiệm đầy đủ: 1 lần chạy mỗi kịch bản thay vì 5, giữ 5 bản đồ × 10 kịch bản; chạy một tiến trình, không sửa code để chạy song song | Bản 5 lần chạy cần 16–31 ngày máy; bản này khoảng 3,6 ngày | |
| 16/11/2026 | Bảng đầy đủ dùng lượt chạy lại `blobs_20/map_0`; giữ nguyên dữ liệu gốc. Các bản ghi vi phạm kiểm tra độc lập tính là thất bại, không đưa vào chi phí thành công | Kiểm tra 53.727 bản ghi phát hiện 24 bản ghi thiếu vùng; [báo cáo](KET_QUA_MULTI_ROBOT.md) | |
| 22/11/2026 | Sửa lỗi bỏ sót vùng bằng cách tính lại vùng trên đường đã lưu, không chạy lại planner. Kết quả mới ghi vào thư mục mới, không ghi đè dữ liệu và bảng ngày 16/11 | Planner không đổi; chỉ bước tìm vùng sai | |
| 22/11/2026 | I3 kiểm tra đoạn bằng duyệt ô chính xác (`segmentFreeXY`), không dùng `isSegmentValid` | Lượt thử đầu với `isSegmentValid` có 43/138 lần chạy đi gần vật cản 0,168–0,296 m (< 0,30 m) | |
| 22/11/2026 | Đánh giá I3 trên map_0 × 15 môi trường, M0–M3, so trước/sau trên cùng đường; không chạy đủ 75 map | Tỉ số có CI hẹp (±1%); chạy thêm 60 map tốn gần 3 ngày máy | Claude đề xuất, chờ nhóm xác nhận |
| 22/11/2026 | I3 làm trên `multi-path-planning` (gộp từ branch `i3-shortcut`) | I3 thuộc giai đoạn 1 | |
| 22/11/2026 | Không dùng success và thời gian của lượt I3 ngày 21/11; thí nghiệm dài từ nay bật `--canary` | Máy chậm khoảng 2,5 lần trong lượt đó (mục 5.5) | |
| 29/11/2026 | I1 chỉ có trong RRT-FConnect (mode `aware`); RRT-Connect không có tia LEA và APF nên không có bản aware | I1 dùng chính cơ chế lấy mẫu có định hướng (mục 5.4) | Claude |
| 29/11/2026 | Chỉnh tham số I1 trên map_1, đánh giá trên map_0. Luật chọn đặt trước: độ dài vùng nhỏ nhất, đường dài thêm ≤ 3%, success không giảm. Chọn `soft_cost` 10, `soft_push` 2, `soft_radius` 0,6, `soft_push_safe`, thứ tự `index` | [data/i1_sweep](data/i1_sweep/round2.md); KET_QUA_MULTI_ROBOT.md, mục "I1" | Claude, người dùng giao làm liên tục |
| 29/11/2026 | Thêm `soft_push_safe` (mặc định bật): bỏ lực đẩy nếu nó đẩy điểm vào vật cản | Vòng 1: phần lớn thời gian tăng thêm là vòng lặp bị phí do đẩy vào tường. Cùng mức giảm vùng, thời gian ×1,30 thay vì ×1,55 | Claude |
| 29/11/2026 | RQ3: giữ lần chạy thứ hai của flappy_10_gap2 dù canary sau map 1,27; từ 23:27 dùng `--canary-tolerance 0.30` | Máy nóng lên cuối mỗi map dài, chạy lại không đỡ; chi phí mỗi vòng hai lần chạy khớp 1,5%; hai phương pháp xen kẽ nên tỉ số không lệch | Claude |
| 30/11/2026 | Thêm cờ `soft_fallback` (mặc định tắt): lần lập có trường mềm thất bại thì lập lại robot đó không có trường mềm, tính cả hai lần vào thời gian. Kiểm trên map_1 trước, không chỉnh trên map_0 | RQ3: M5 mất 359 ca ở khe một lối | Claude |
| 01/12/2026 | Không dùng `soft_time_limit`; map 2–4 chạy M3 và M5 + `soft_fallback`, cấu hình `c10_p2_r0.6`, giống map_0 | Trên map_1, `soft_time_limit` 1 s đưa độ dài vùng từ 0,60 về 0,97 và success M5 từ 462 xuống 430 | Claude |
| 04/12/2026 | Giai đoạn 2: robot là đĩa đa hướng, mô phỏng 2D; vận tốc chỉ v_max hoặc dừng (không gia tốc); RQ5 chạy trên toàn bộ map 0–4 của M3 và M5. Phạm vi (hai giai đoạn, bỏ kịch bản sự cố) tạm chốt, chờ GVHD xác nhận (Q1) | Khớp với giai đoạn 1 và kế hoạch 3 tuần; giai đoạn 2 không chạy lại planner nên dùng hết dữ liệu được | Người dùng |
| 04/12/2026 | Bỏ I2 (heuristic biết tường). Gộp nhánh `multi-path-planning` vào `main` sau khi xong giai đoạn 2 | I1 đã là đóng góp chính của giai đoạn 1; giữ lịch 3 tuần cho giai đoạn 2. Gộp một lần khi code đa robot đã đủ | Người dùng |
| 06/12/2026 | Bắt đầu giai đoạn 2 trước buổi họp GVHD | 2.1–2.3 cần cho mọi phương án phạm vi; chỉ thí nghiệm RQ5 (2.4) mới chờ GVHD xác nhận | Người dùng |
| 06/12/2026 | Giai đoạn 2 viết bằng Python (`coordinate_multi.py`), đọc đường và vùng đã lưu; `eps` = 0,2 m; v_max = 1 m/s (thời gian tính theo mét); thứ tự mặc định theo ai tới vùng trước; sửa deadlock bằng đổi thứ tự trong chu trình, tối đa 200 lần lập lịch | Không phải chạy lại planner; `eps` gấp đôi bước lấy mẫu vùng (0,1 m); v_max chỉ đổi đơn vị vì mọi robot cùng vận tốc; đổi thứ tự rẻ hơn lập lại đường, nên thử trước | Claude |
| 06/12/2026 | Tầng thứ hai của B2 là thứ tự ưu tiên chung giữa các robot, thay cho lập lại đường; mặc định `--repair flip+priority` | Không có ràng buộc điểm đầu, điểm đích thì chứng minh được là không deadlock, và không phải chạy lại planner (C++, ROS); ràng buộc đó chưa gặp lần nào | Claude |
| 06/12/2026 | Mô hình trễ: mỗi robot dừng một lần với xác suất 0,5, lâu U(0, 20) s, ở điểm ngẫu nhiên. Baseline "theo giờ cố định": robot giữ lịch của mình, lần dừng đẩy phần sau của lịch lùi lại | Mức trễ chọn trước khi chạy, không chỉnh theo kết quả; 20 s cỡ 5% thời gian đi một đường (300–500 s). Chưa thử độ nhạy theo mức trễ | Claude |
| 06/12/2026 | Chạy RQ5 trên map 0, 2, 3, 4 (không dùng map_1), trước buổi họp GVHD | Map_1 là map chỉnh tham số, giống RQ3. Thí nghiệm chỉ mất 2 phút, nên nếu GVHD đổi phạm vi thì chạy lại được | Claude |
| 07/12/2026 | Thêm tìm kiếm cục bộ trên thứ tự qua vùng (`--improve local`, mặc định tắt): chi phí sum of costs, tối đa 300 lần lập lịch | Người dùng chọn hướng mở rộng này (07/12). Sum of costs tính thời gian chờ của mọi robot; 300 lần giữ thời gian chạy khoảng 20 phút. Mặc định tắt để kết quả RQ5 đã có không đổi | Người dùng chọn hướng; Claude chọn tham số |
| 07/12/2026 | Chưa làm kịch bản sự cố. Phép thử robot bị trễ là phần độ bền của đồ án; robot hỏng giữa đường (phải lập lại đường khi đang chạy, khoảng 1 tuần) chỉ làm nếu GVHD yêu cầu | Đề xuất của Claude khi người dùng hỏi có nên làm sự cố không; chờ người dùng hoặc GVHD chốt | Claude đề xuất |
| 07/12/2026 | Độ nhạy theo mức trễ: thêm ba mức (p = 0,5 với d_max = 5 s và 60 s; p = 1 với d_max = 20 s) quanh mức chính p = 0,5, d_max = 20 s. Chỉ đổi cờ `--delay-p`, `--delay-max`, không sửa code | Một mức trễ chưa đủ để nói chạy theo thứ tự an toàn khi trễ lớn. Ba mức này phủ trễ nhỏ, trễ rất lớn và mọi robot đều trễ | Claude chọn mức |
| 09/12/2026 | BAO_CAO_NHAP là báo cáo tổng hợp xuyên suốt phần đa robot, có đủ phương pháp, kết quả chính và kết luận. Thống kê đầy đủ mọi thí nghiệm (E1–E15) đưa vào một file Excel tạo tự động từ dữ liệu thô (`build_results_xlsx.py`), không gõ tay | Không thể trình bày hết mọi lát cắt của mọi thí nghiệm trong báo cáo | Người dùng; Claude chọn cấu trúc sheet |
| 10/12/2026 | Báo cáo chỉ giữ một bản là Claude Doc (gộp tài liệu họp GVHD và báo cáo tổng hợp, 12 chương, không có chương tài liệu tham khảo, trích dẫn dạng [Tác giả năm], file Excel đính kèm). Xoá `docs/BAO_CAO_NHAP.md` | Người dùng báo cáo GVHD trên một doc; giữ hai bản dễ lệch nhau | Người dùng |
| 10/12/2026 | Tách Excel thành bản đọc (sheet theo câu hỏi, có sheet bản đồ) và bản dữ liệu từng lần chạy; doc thêm phần bản đồ có ảnh ở cuối mục 4.2 (không đổi số mục để giữ các tham chiếu) | Người dùng thấy Excel quá nhiều, khó đọc, và doc thiếu phần bản đồ | Người dùng yêu cầu; Claude chọn cấu trúc |

### Nhật ký tiến độ
| Ngày | Đã làm | Kết quả / vấn đề | Việc tiếp theo |
|---|---|---|---|
| 28/10/2026 | Reproduce: cấu hình cuối (H9: không bỏ mẫu nằm trong vật cản); tìm ra và sửa lỗi đồng hồ WSL | Số vòng lặp và tỉ lệ thời gian gần paper; số liệu thời gian cũ bị nhiễu | Chạy lại sạch (lần 9) |
| 28/10/2026 | Chạy lại sạch (lần 9): 10 môi trường, EBi-RRT trên flappy/rooms, các vòng quét | 4 môi trường của paper: tái hiện mọi kết luận của Table 2. Flappy/rooms: RRT-FConnect chậm hơn RRT-Connect tới 1.9 lần, nhưng giải được nhiều bài nhất ở mật độ 40% | Chốt hướng đa robot |
| 29/10/2026 | Soạn tài liệu theo hướng lập kế hoạch tĩnh có thứ tự và sự cố | Chờ nhóm chốt | Chốt phạm vi |
| 04/11/2026 | Chia hai giai đoạn. Làm hạ tầng giai đoạn 1: seed, giới hạn thời gian, giải phóng cây kd, nới và chặn ô, BFS, vùng giao nhau, node, kịch bản, kiểm tra độc lập, phân tích, vẽ, bản đồ khe | Bài thử nhỏ 1500 lần chạy (5 bản đồ, N = 2–8): kiểm tra độc lập 1068 lần thành công, không vi phạm; giữ chỗ đưa số vùng có điểm đầu, đích về 0. Tìm và sửa ba lỗi của chính thiết kế này: BFS 8 hướng, giới hạn 100.000 vòng, tiêu chí đối đầu quá lỏng. Thăm dò mới xong 2/15 môi trường, chưa có kết luận | Chạy nốt thăm dò (1.8) |
| 11/11/2026 | Chạy nốt thăm dò (1.8); sinh kịch bản đầy đủ; bắt đầu thí nghiệm đầy đủ (1.9) lúc 12:06 | Thăm dò: M0–M3 thành công 88–91%, thất bại dồn vào narrow_20, flappy_10_gap2, blobs_40, rooms_10_gap2; M4 36%, giảm nhanh theo N. Laptop vào Modern Standby nhiều lần trong 12:27–15:07 vì chưa giữ thức (khi đó tưởng chỉ chậm; đính chính 16/11: lượt chạy lại cho thấy cả thời gian lẫn success bị nhiễu); giữ thức từ 15:25. blobs_20/map_1 chạy cùng lúc với một lần kiểm tra khác (15:10–15:22), thời gian của bản đồ này có thể hơi nhiễu | Chờ 1.9 xong (khoảng 15/11); chạy `check_multi_paths.py`, `analyze_multi.py`; cân nhắc chạy lại blobs_20/map_1 |
| 16/11/2026 | Đọc log 75/75 map; chạy lại `blobs_20/map_0` trong 21 phút; kiểm tra toàn bộ, lập bảng M0–M4 và năm hình | 53.727 bản ghi được kiểm tra, 24 bản ghi thiếu vùng, không thiếu đường; clearance nhỏ nhất 0,465 m. Bảng tính success sau kiểm tra. [Kết quả và chẩn đoán](KET_QUA_MULTI_ROBOT.md) | Sửa bỏ sót vùng do lấy mẫu, kiểm thử hồi quy và tái tính vùng trên đường đã lưu; sau đó I3 |
| 21/11/2026 | Xác định nguyên nhân 24 vi phạm (bỏ đỉnh khi lấy mẫu). Viết I3 (`--shortcut`) và chạy M0–M3 trên map_0 × 15 môi trường | Phát hiện raycaster sai trên đoạn dài, nên chuyển sang `segmentFreeXY`. Lượt I3 mất 23,6 giờ thay vì khoảng 14 giờ vì máy chậm khoảng 2,5 lần | Phân tích I3 |
| 22/11/2026 | Phân tích I3 (`analyze_shortcut.py`); thêm `--canary`; sửa lỗi bỏ sót vùng (`resample` giữ đỉnh, `vertexGuard`), kiểm thử, `recompute_multi_zones`; tính lại vùng cho 75 + 15 map; tạo lại bảng | I3: độ dài −17%, số vùng −49%, số cặp xung đột −1,5%, chồng chéo giảm ít và tăng ở blobs/rooms. Kiểm thử vùng: 0 bỏ sót trên 6.000 cặp ngẫu nhiên. Kiểm tra lại: 0 vi phạm (75 map và I3); số vùng +0,5%, kết luận không đổi. Canary: tỉ số 0,96–0,99 khi máy bình thường, dừng đúng khi ép chậm | Họp GVHD; I1 |
| 29/11/2026 | Viết I1, sweep 2 vòng trên map_1, so thứ tự lập; chạy RQ3 trên map_0 | Chọn c10_p2_r0.6 safe; thứ tự không ảnh hưởng. RQ3 dừng 3 lần do canary (máy nóng) | Phân tích RQ3 |
| 30/11/2026 | RQ3 xong; phân tích, ghi kết quả; viết `soft_fallback`, kiểm trên map_1 | Độ dài vùng ×0,48, success 91,0% → 79,0% ở khe một lối | Nếu `soft_fallback` tốt: chạy lại M5 trên map_0 |
| 30/11–01/12/2026 | Fallback trên map_1 (success 443 → 462/880), rồi RQ3 + fallback trên map_0; ghi bảng 7.1 mọi sửa đổi; viết `soft_time_limit` | map_0: success M3 2776, M5 2783; độ dài vùng ×0,52; thời gian ×2,1. Một lần dừng do laptop chạy pin | Thử `soft_time_limit` 1 s trên map_1, rồi map 2–4 |
| 01/12/2026 | Thử `soft_time_limit` 1 s trên map_1 (869 lần chạy, 0 vi phạm); bắt đầu map 2–4 lúc 10:29 | Thời gian ×1,45 thay vì ×1,93, nhưng độ dài vùng 0,97, success M5 430 so với 462: không dùng | Chờ map 2–4; viết nháp chương R.3, R.4 |
| 01–05/12/2026 | Map 2–4 xong (04:19 05/12), phân tích từng map và gộp; điền BAO_CAO_NHAP, cập nhật tài liệu họp | Gộp map 0, 2, 3, 4: success M3 10.494, M5 10.619 / 11.880; độ dài vùng ×0,525; thời gian ×1,93; 0 vi phạm. Máy chậm ×4 cả ngày 03/12 dù cắm sạc, khởi động lại thì hết; map_4 flappy_20 chạy lại vì máy hết pin giữa chừng | Họp GVHD, rồi giai đoạn 2 |
| 05/12/2026 | Vẽ hình minh hoạ M3 và M5 cho buổi họp (`docs/figures/m3_vs_m5_*.png`, chọn bằng `pick_demo.py`) | Ba hình trên map_0 (blobs_20, flappy_10, rooms_10), là các trường hợp rõ nhất, không phải điển hình. Không sửa code | Họp GVHD, rồi giai đoạn 2 |
| 06/12/2026 | Bắt đầu giai đoạn 2: viết `coordinate_multi.py` (2.1 và phần đổi thứ tự của 2.2), thử trên map_0 | Deadlock với thứ tự mặc định: M3 166/2776, M5 44/2783, gần hết ở N = 16. Đổi thứ tự sửa được 202/210. Kiểm tra độc lập 5.551 kế hoạch: không va chạm, khoảng cách nhỏ nhất 0,599 m | Lập lại đường cho 8 kịch bản còn lại (2.2); 2.3 |
| 06/12/2026 | Thêm thứ tự ưu tiên chung (B2), robot bị trễ và hai baseline (B3); chạy RQ5 trên map 0, 2, 3, 4; viết `analyze_rq5.py` | Xem mục 0.5, RQ5. 21.113/21.113 lần chạy ra kế hoạch, 0 va chạm; M5 / M3: thời gian chờ ×0,19, makespan ×0,92; theo giờ cố định va chạm 23–24% khi có trễ | Họp GVHD; viết chương giai đoạn 2 trong báo cáo |
| 06/12/2026 | Vẽ hai hình động (`animate_multi_plan.py`), viết `rviz_multi_plan.py` và hướng dẫn xem trên RViz: cách đánh số kịch bản, một kịch bản đại diện cho mỗi môi trường × loại | 75 kịch bản đại diện đều phát được cho cả M3 và M5 | |
| 07/12/2026 | Tìm kiếm cục bộ trên thứ tự (`--improve local`), chạy trên map 0, 2, 3, 4; thử giới hạn 1000 lần trên map_0 | So với thứ tự ban đầu: thời gian chờ ×0,72 (M3), ×0,66 (M5); sum of costs ×0,958 / ×0,989. M5 / M3 sau tìm kiếm: makespan ×0,94. 0 va chạm | Viết chương giai đoạn 2; thử độ nhạy theo mức trễ |
| 07/12/2026 | Độ nhạy theo mức trễ (3 mức thêm). Viết chương 5–6 (giai đoạn 2) trong BAO_CAO_NHAP | Chạy theo thứ tự: 0 va chạm ở mọi mức. Chạy theo giờ cố định: va chạm 19–33% số lần chạy, tăng theo mức trễ. M5 / M3 sum of costs có trễ: ×0,896–0,907 | Họp GVHD; sau đó gộp vào main |
| 09/12/2026 | Viết lại BAO_CAO_NHAP thành báo cáo tổng hợp (13 chương); viết `build_results_xlsx.py`, tạo `docs/data/KET_QUA_TONG_HOP.xlsx` | Đặt mã thí nghiệm E1–E15 dùng chung cho báo cáo và Excel. Không sửa code thuật toán | Họp GVHD; sau đó gộp vào main |
| 10/12/2026 | Gộp báo cáo tổng hợp vào Claude Doc họp GVHD, đổi tên doc, đính kèm Excel, bỏ chương tài liệu tham khảo; xoá `docs/BAO_CAO_NHAP.md` | Báo cáo chỉ còn một bản trên doc | Họp GVHD; sau đó gộp vào main |
| 10/12/2026 | Viết lại `build_results_xlsx.py` (hai file Excel); viết `plot_map_figures.py`, thêm 5 ảnh bản đồ vào doc (mục 4.2) | Không sửa code thuật toán, không chạy lại thí nghiệm | Họp GVHD; sau đó gộp vào main |
| 10/12/2026 | Doc bỏ mọi mốc ngày, tiến độ và thời gian máy chạy (giữ các chỉ số kết quả); mục 6.3 thành bảng thí nghiệm nào dẫn tới quyết định nào; thêm Hình 5.1, 7.1 (`plot_concept_figures.py`) và nhúng hai hình động vào mục 8.3, 8.5 | Không sửa code thuật toán, không chạy lại thí nghiệm | Họp GVHD; sau đó gộp vào main |

---

## 10. Câu hỏi cần chốt

| # | Câu hỏi | Đề xuất |
|---|---|---|
| Q1 | GVHD có đồng ý chia hai giai đoạn và bỏ các kịch bản sự cố không? | Đồng ý. Nếu vẫn cần sự cố thì thêm vào sau giai đoạn 2. *04/12: người dùng tạm chốt như đề xuất, cần GVHD xác nhận ở buổi họp* |
| Q2 | Kích thước robot? | r = 0.25 m, m = 0.1 m (mục 3.3) |
| Q3 | Có bỏ các bản đồ 40% trừ blobs không? | Bỏ. Chúng không còn lối đi cho robot có kích thước |
| Q4 | Khoảng cách s–g trong kịch bản? | Dùng cả 50 m và 150 m; 150 m để so được với single robot |
| Q5 | Có cần lưới mịn hơn 0.5 m không? | Giữ 0.5 m. Chỉ đổi nếu cần robot lớn hơn hoặc các bản đồ 40% |
| Q6 | Giai đoạn 2 dùng mô hình robot nào, chạy trên đâu? | Đĩa holonomic, mô phỏng 2D. Vi sai và Gazebo là mở rộng. *04/12: người dùng chốt* |
| Q7 | Vận tốc ở giai đoạn 2? | Chỉ v_max hoặc dừng chờ ở mép vùng, không mô hình gia tốc. *04/12: người dùng chốt* |
| Q8 | RQ5 chạy trên bao nhiêu dữ liệu? | Toàn bộ map 0–4 của M3 và M5 (cùng dữ liệu RQ3). *04/12: người dùng chốt* |

---

## 11. Tài liệu tham khảo

Tra cứu ngày 28/10/2026, riêng [5], [10], [12]–[17], [23]–[25] tra ngày 29/10/2026, [41]–[47] tra ngày 04/11/2026. ✓ = đã đối chiếu nội dung; ~ = chỉ xác nhận thư mục hoặc qua nguồn thứ cấp. Số thứ tự cũ được giữ nguyên.

**Bài toán, độ phức tạp, tiêu chí**
1. ✓ R. Stern et al., *Multi-Agent Pathfinding: Definitions, Variants, and Benchmarks*, SoCS 2019. [arXiv:1906.08291](https://arxiv.org/abs/1906.08291)
2. ~ J. Hopcroft, J. Schwartz, M. Sharir, *On the Complexity of Motion Planning for Multiple Independent Objects; PSPACE-Hardness of the "Warehouseman's Problem"*, 1984. [bản scan](https://usercontent.one/wp/sokoban.dk/wp-content/uploads/2016/02/Hopcroft-et-Al-On-the-compelxity-of-motion-planning.pdf)
3. ~ P. Spirakis, C. Yap, *Strong NP-hardness of moving many discs*, Information Processing Letters 19(1):55–59, 1984. [DOI](https://doi.org/10.1016/0020-0190(84)90130-3)
4. ✓ J. Yu, S. LaValle, *Structure and Intractability of Optimal Multi-Robot Path Planning on Graphs*, AAAI 2013. [AAAI](https://ojs.aaai.org/index.php/AAAI/article/view/8541)
5. ✓ E. Heiden, L. Palmieri, K. O. Arras, G. S. Sukhatme, S. Koenig, *Experimental Comparison of Global Motion Planning Algorithms for Wheeled Mobile Robots*, arXiv 2020. [arXiv:2003.03543](https://arxiv.org/abs/2003.03543). Benchmark phát triển tiếp: Bench-MR, IEEE RA-L 6(3):4536–4543, 2021. [DOI](https://doi.org/10.1109/LRA.2021.3068913)
6. ✓ T. Q. Chi, V. Q. Huy, L. H. Trang, *RRT-FConnect: Fast Bidirectional Path Planning in Cluttered and Narrow-Passage Environments*, PRICAI 2026. Paper chính của đồ án.

**Tách đường và phối hợp (giai đoạn 2)**

7. ~ K. Kant, S. Zucker, *Toward efficient trajectory planning: the path-velocity decomposition*, IJRR, 1986 (chưa đối chiếu số trang).
8. ~ P. O'Donnell, T. Lozano-Pérez, *Deadlock-free and collision-free coordination of two robot manipulators*, ICRA 1989, pp. 484–489.
9. ✓ S. Leroy, J.-P. Laumond, T. Siméon, *Multiple Path Coordination for Mobile Robots: A Geometric Algorithm*, IJCAI 1999. [mlanthology](https://mlanthology.org/ijcai/1999/leroy1999ijcai-multiple). Bản tạp chí: *Path coordination for multiple mobile robots: a resolution-complete algorithm*. [HAL](https://hal.laas.fr/hal-01987712)
10. ✓ J. Peng, S. Akella, *Coordinating Multiple Robots with Kinodynamic Constraints Along Specified Paths*, IJRR 24(4):295–310, 2005. [PDF](https://webpages.charlotte.edu/sakella/papers/PengAkellaIJRR05.pdf)
11. ✓ W. Hönig et al., *Multi-Agent Path Finding with Kinematic Constraints*, ICAPS 2016. [AAAI](https://ojs.aaai.org/index.php/ICAPS/article/view/13796)
12. ✓ F. Pecora, H. Andreasson, M. Mansouri, V. Petkov, *A Loosely-Coupled Approach for Multi-Robot Coordination, Motion Planning and Control*, ICAPS 2018, pp. 485–493. [AAAI](https://ojs.aaai.org/index.php/ICAPS/article/view/13923). Code: [coordination_oru](https://github.com/FedericoPecora/coordination_oru)

**Thực thi theo thứ tự (giai đoạn 2)**

13. ✓ W. Hönig, S. Kiesel, A. Tinka, J. Durham, N. Ayanian, *Persistent and Robust Execution of MAPF Schedules in Warehouses*, IEEE RA-L 4(2), 2019. [PDF](https://act.usc.edu/publications/Hoenig_RAL2019.pdf)
14. ✓ H. Ma, T. K. S. Kumar, S. Koenig, *Multi-Agent Path Finding with Delay Probabilities*, AAAI 2017, pp. 3605–3612. [arXiv:1612.05309](https://arxiv.org/abs/1612.05309)
15. ✓ D. Atzmon, R. Stern, A. Felner, G. Wagner, R. Barták, N.-F. Zhou, *Robust Multi-Agent Path Finding and Executing*, JAIR 67:549–579, 2020. [JAIR](https://jair.org/index.php/jair/article/view/11734)
16. ✓ A. Berndt, N. van Duijkeren, L. Palmieri, T. Keviczky, *A Feedback Scheme to Reorder a Multi-Agent Execution Schedule by Persistently Optimizing a Switchable Action Dependency Graph*, arXiv 2020. [arXiv:2010.05254](https://arxiv.org/abs/2010.05254)
17. ✓ A. Mannucci, L. Pallottino, F. Pecora, *Provably Safe Multi-Robot Coordination With Unreliable Communication*, IEEE RA-L, 2019. [PDF](https://www.centropiaggio.unipi.it/sites/default/files/provably_safe_multi_robot_coordination_with_unreliable_communication.pdf)

**Thứ tự ưu tiên**

18. ✓ M. Erdmann, T. Lozano-Pérez, *On Multiple Moving Objects*, Algorithmica 2:477–521, 1987. [CMU](https://www.ri.cmu.edu/publications/on-multiple-moving-objects)
19. ~ M. Bennewitz, W. Burgard, S. Thrun, *Finding and optimizing solvable priority schemes for decoupled path planning techniques for teams of mobile robots*, Robotics and Autonomous Systems, 2002. [PDF](https://www.hrl.uni-bonn.de/papers/bennewitz02ras.pdf)
20. ✓ M. Čáp, P. Novák, A. Kleiner, M. Selecký, *Prioritized Planning Algorithms for Trajectory Coordination of Multiple Mobile Robots*, IEEE T-ASE 12(3):835–849, 2015. [arXiv:1409.2399](https://arxiv.org/abs/1409.2399)
21. ✓ H. Ma, D. Harabor, P. Stuckey, J. Li, S. Koenig, *Searching with Consistent Prioritization for Multi-Agent Path Finding*, AAAI 2019. [AAAI](https://ojs.aaai.org/index.php/AAAI/article/view/4758)
22. ✓ W. Wu, S. Bhattacharya, A. Prorok, *Multi-Robot Path Deconfliction through Prioritization by Path Prospects*, ICRA 2020. [arXiv:1908.02361](https://arxiv.org/abs/1908.02361)

**Ngoài phạm vi: lập lại đường khi môi trường thay đổi**

23. ✓ J. Bruce, M. Veloso, *Real-Time Randomized Path Planning for Robot Navigation*, IROS 2002, pp. 2383–2388. [CMU](https://www.ri.cmu.edu/publications/real-time-randomized-path-planning-for-robot-navigation)
24. ✓ D. Ferguson, N. Kalra, A. Stentz, *Replanning with RRTs*, ICRA 2006, pp. 1243–1248. [CMU](https://www.ri.cmu.edu/publications/replanning-with-rrts)
25. ✓ M. Otte, E. Frazzoli, *RRTX: Asymptotically Optimal Single-Query Sampling-Based Motion Planning with Quick Replanning*, IJRR 35(7):797–822, 2016. [PDF](https://www.ottelab.com/html_stuff/pdf_files/Otte.Frazzoli.IJRR15.pdf)

**Ngoài phạm vi: không gian–thời gian, ghép, CBS, học máy**

26. ✓ M. Phillips, M. Likhachev, *SIPP: Safe Interval Path Planning for Dynamic Environments*, ICRA 2011. [CMU](https://www.ri.cmu.edu/publications/sipp-safe-interval-path-planning-for-dynamic-environments)
27. ✓ F. Grothe, V. Hartmann, A. Orthey, M. Toussaint, *ST-RRT\*: Asymptotically-Optimal Bidirectional Motion Planning through Space-Time*, ICRA 2022. [arXiv:2203.02176](https://arxiv.org/abs/2203.02176)
28. ✓ N. Kerimov, A. Onegin, K. Yakovlev, *Safe Interval Randomized Path Planning For Manipulators*, ICAPS 2025. [arXiv:2412.19567](https://arxiv.org/abs/2412.19567)
29. ✓ N. Kerimov, A. Onegin, K. Yakovlev, *SI-RRT and ST-RRT\* For Prioritized Multi-Manipulator Planning: Empirical Evaluation*, ICR 2025. [trang bài](https://ia.spcras.ru/index.php/icr2026/article/view/17212)
30. ✓ J. van den Berg, S. Guy, M. Lin, D. Manocha, *Reciprocal n-Body Collision Avoidance*, ISRR 2009 (xuất bản 2011). [DOI](https://doi.org/10.1007/978-3-642-19457-3_1)
31. ✓ K. Solovey, O. Salzman, D. Halperin, *Finding a needle in an exponential haystack: Discrete RRT for exploration of implicit roadmaps in multi-robot motion planning*, IJRR 35(5):501–513, 2016. [arXiv:1305.2889](https://arxiv.org/abs/1305.2889)
32. ✓ R. Shome, K. Solovey, A. Dobson, D. Halperin, K. Bekris, *dRRT\*: Scalable and Informed Asymptotically-Optimal Multi-Robot Motion Planning*, Autonomous Robots 44:443–467, 2020. [arXiv:1903.00994](https://arxiv.org/abs/1903.00994)
33. ✓ G. Wagner, M. Kang, H. Choset, *Probabilistic path planning for multiple robots with subdimensional expansion*, ICRA 2012. [CMU](https://www.ri.cmu.edu/publications/probabilistic-path-planning-for-multiple-robots-with-subdimensional-expansion)
34. ✓ K. Okumura, X. Défago, *Quick Multi-Robot Motion Planning by Combining Sampling and Search*, IJCAI 2023. [arXiv:2203.00315](https://arxiv.org/abs/2203.00315)
35. ✓ G. Sharon, R. Stern, A. Felner, N. Sturtevant, *Conflict-based search for optimal multi-agent pathfinding*, Artificial Intelligence 219:40–66, 2015. [PDF](https://people.engr.tamu.edu/guni/pistar/Papers/CBS-AIJ15.pdf)
36. ✓ J. Kottinger, S. Almagor, M. Lahijanian, *Conflict-Based Search for Multi-Robot Motion Planning with Kinodynamic Constraints*, IROS 2022. [arXiv:2207.00576](https://arxiv.org/abs/2207.00576)
37. ✓ G. Sartoretti et al., *PRIMAL: Pathfinding via Reinforcement and Imitation Multi-Agent Learning*, RA-L 4(3):2378–2385, 2019. [arXiv:1809.03531](https://arxiv.org/abs/1809.03531)

**Tổng quan và nền tảng single robot**

38. ✓ A. Orthey, C. Chamzas, L. Kavraki, *Sampling-Based Motion Planning: A Comparative Review*, Annual Review of Control, Robotics, and Autonomous Systems 7:285–310, 2024. [arXiv:2309.13119](https://arxiv.org/abs/2309.13119)
39. ✓ H.-D. Bui, *A Survey of Multi-Robot Motion Planning*, arXiv 2023 (báo cáo kỳ thi tiến sĩ). [arXiv:2310.08599](https://arxiv.org/abs/2310.08599)
40. J. Kuffner, S. LaValle, *RRT-Connect: An efficient approach to single-query path planning*, ICRA 2000.

**Đường tách nhau và định tuyến dây (baseline M4)**

41. ✓ V. Polishchuk, J. S. B. Mitchell, *Thick non-crossing paths and minimum-cost flows in polygonal domains*, SoCG 2007, pp. 56–65. [DOI](https://doi.org/10.1145/1247069.1247079)
42. ~ M. Tahmasbi, N. Mirehi, *Thick non-crossing paths in a polygonal domain*, Optimization Letters 9:743–753, 2015. [DOI](https://doi.org/10.1007/s11590-014-0776-0) (chưa đọc được nội dung)
43. ✓ S. A. Amiri, A. Golshani, S. Kreutzer, S. Siebertz, *Vertex Disjoint Paths in Upward Planar Graphs*, arXiv 2013. [arXiv:1312.1526](https://arxiv.org/abs/1312.1526). Dùng phần mở đầu để tổng hợp độ phức tạp; bài này dẫn lại từ Garey & Johnson 1979 và Robertson & Seymour 1995.
44. ✓ E. Rosenberg, *A New Iterative Supply/Demand Router with Rip-Up Capability for Printed Circuit Boards*, DAC 1987 (chưa đối chiếu số trang). [PDF](https://cdn.hackaday.io/files/1666717130852064/DAC87_721.PDF)
45. ✓ R. Nair, *A Simple Yet Effective Technique for Global Wiring*, IEEE TCAD, 1987. [DOI](https://doi.org/10.1109/TCAD.1987.1270260)
46. ✓ L. McMurchie, C. Ebeling, *PathFinder: A Negotiation-Based Performance-Driven Router for FPGAs*, FPGA 1995. [DOI](https://doi.org/10.1145/201310.201328)
47. ✓ X. Wang, A. Sahin, S. Bhattacharya, *Coordination-free Multi-robot Path Planning for Congestion Reduction Using Topological Reasoning*, arXiv 2022. [arXiv:2205.00955](https://arxiv.org/abs/2205.00955)
