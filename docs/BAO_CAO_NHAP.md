# Bản nháp báo cáo: chương Phương pháp và chương Thí nghiệm (giai đoạn 1 và 2)

Bản nháp cho R.3 và R.4 (bảng "Báo cáo", mục 9 của [HUONG_DAN_MULTI_ROBOT.md](HUONG_DAN_MULTI_ROBOT.md)). Viết theo văn báo cáo; số liệu lấy từ [KET_QUA_MULTI_ROBOT.md](KET_QUA_MULTI_ROBOT.md). Số liệu map 2–4 đã điền ngày 05/12/2026. Chương 5 và 6 (giai đoạn 2) viết ngày 07/12/2026. Chỗ còn đánh dấu **[CHỜ]** điền sau khi họp GVHD. Đánh số hình, bảng, tài liệu theo HUONG_DAN, mục 11; sẽ đánh lại khi ghép báo cáo.

---

## Chương 3. Phương pháp

### 3.1. Phát biểu bài toán

Cho bản đồ chiếm chỗ 2D tĩnh kích thước 200 × 200 m, độ phân giải 0,5 m, và N robot hình đĩa bán kính r. Robot i có điểm đầu `s_i` và điểm đích `g_i`. Với lề an toàn m, đặt `D = 2r + m`; đồ án dùng r = 0,25 m, m = 0,1 m, nên D = 0,6 m.

Giai đoạn 1 cần tìm, cho mỗi robot, một đường gấp khúc `P_i` nối `s_i` với `g_i` và cách vật cản ít nhất `D/2`. Đầu ra kèm theo là tập **vùng giao nhau**: mỗi vùng là một đoạn liên tiếp mà hai đường cách nhau dưới D, ghi bằng khoảng độ dài cung `[vào, ra]` trên cả hai đường. Các đường được phép đi gần hoặc cắt nhau; giai đoạn 2 sẽ xếp thứ tự qua từng vùng.

Cách tách "đường trước, phối hợp sau" có từ Kant và Zucker [7]; khung "vùng tới hạn + thứ tự" của Pecora và cộng sự [12] là gần nhất với đồ án. Cách tách này không đầy đủ: phối hợp chỉ đầy đủ so với các đường đã chọn [9], và đường chọn sai (ví dụ đích của hai robot cùng nằm trong một vùng) có thể làm giai đoạn 2 vô nghiệm. Vì vậy mục tiêu của giai đoạn 1 không chỉ là lập nhanh và đường ngắn, mà còn là **ít chồng chéo** và **không có vùng chứa điểm đầu, đích**.

Giai đoạn 1 đứng một mình chưa bảo đảm robot không va chạm, trừ khi không có vùng giao nhau nào (khi đó tâm hai robot luôn cách nhau ít nhất D, với mọi vận tốc).

### 3.2. Planner nền: RRT-FConnect

RRT-FConnect [6] là RRT hai cây với lấy mẫu có định hướng. Hai cơ chế được dùng lại ở I1:
- **Tia LEA** (`shootRays`): từ nút mới, bắn tia theo nhiều sector; sector có tia đi xa (ít vật cản) được ưu tiên lấy mẫu.
- **APF** (`heuristicSteer`): điểm mẫu được kéo về phía cây kia và đẩy khỏi vật cản.

Cả hai, cùng với kiểm tra va chạm, chỉ hỏi bản đồ qua `isStateValid`. Do đó mọi thay đổi trên bản đồ (nới vật cản, chặn ô) được planner tự tính tới mà không phải sửa thuật toán. Bản RRT-FConnect dùng ở đây là bản đã reproduce (chương 2), cấu hình `paper_table1_final.json`.

### 3.3. Quy trình lập đường (A0–A3)

**A0. Nới vật cản.** Một ô bị coi là chiếm nếu hình vuông của ô cách vật cản dưới `D/2`. Như vậy mọi điểm trong ô trống đều đủ xa vật cản. Trên lưới 0,5 m, phép nới này làm ba môi trường mật độ 40% (narrow_40, flappy_40, rooms_40) vỡ thành mảnh (vùng liên thông lớn nhất chỉ 2–7% ô trống), nên bị loại; đây cũng là lý do chọn r = 0,25 m thay vì 0,5 m.

**A1. Giữ chỗ và lập đường.** Với robot k, chặn đĩa bán kính D quanh điểm đầu và đích của mọi robot khác, rồi kiểm tra bằng BFS 4 hướng rằng vẫn còn đường từ `s_k` tới `g_k`, sau đó gọi planner. Giữ chỗ loại hẳn các vùng chứa điểm đầu, đích, loại dễ gây bế tắc nhất ở giai đoạn 2. Ý này mượn từ RPP [20]. BFS cần đi 4 hướng: hai ô chỉ chạm góc không cho robot đi qua. Mỗi lần gọi planner bị giới hạn 5 s, cả N robot 60 s.

**A2. Tìm vùng giao nhau.** Với mỗi cặp đường:
1. lấy điểm cách nhau 0,1 m trên mỗi đường, **giữ mọi đỉnh**; điểm cách đường kia dưới D thuộc vùng;
2. bước bảo đảm `vertexGuard` đo chính xác từ mọi đỉnh của đường này tới các đoạn của đường kia, thêm hoặc nới vùng ở chỗ bước 1 bỏ sót. Vì hai đường gấp khúc không cắt nhau luôn gần nhau nhất tại một đỉnh, một cặp có vùng **khi và chỉ khi** hai đường cách nhau dưới D;
3. gộp hai đoạn liền nhau nếu chúng gần nhau dưới D trên cả hai đường.

Mỗi vùng ghi khoảng `[vào, ra]`, khoảng cách nhỏ nhất, chiều (cùng chiều, đối đầu, hoặc cắt nhau; vùng dài ít nhất 5D mới xét chiều) và điểm đầu, đích nằm trong vùng.

**A3. Kiểm tra độc lập.** Một chương trình riêng, không dùng code của planner, kiểm tra trên bản đồ gốc chưa nới: đường đúng điểm đầu, đích; cách vật cản ít nhất `D/2`; một cặp có vùng khi và chỉ khi cách nhau dưới D (khoảng cách chính xác giữa hai đường gấp khúc); giữ chỗ được tôn trọng. Kết quả không qua kiểm tra được coi là lỗi cài đặt, không phải thất bại thông thường.

### 3.4. I3: rút gọn đường

Đường RRT gấp khúc làm hai đường đi chung hành lang chạm rồi rời nhau liên tục, sinh nhiều vùng vụn. Sau khi planner trả đường cho một robot, I3 đi từ mỗi đỉnh tới đỉnh xa nhất còn nối thẳng được trên đúng bản đồ của robot đó (đã nới, đã giữ chỗ). Phép kiểm tra đoạn duyệt ô chính xác (`segmentFreeXY`) vì raycaster gốc `isSegmentValid` sai trên đoạn dài hàng chục mét (đi theo hiệu chỉ số ô, không theo hướng đoạn). I3 tất định, tốn trung vị 2,8 ms mỗi lần chạy.

### 3.5. I1: planner biết đường của robot khác

**Ý tưởng.** Robot được lập lần lượt. Đường của các robot đã lập tạo thành một **trường mềm** w(x) ∈ [0, 1]: w = 1 khi x cách một đường cũ dưới D, giảm tuyến tính về 0 ở bán kính ảnh hưởng R ≥ D. Bán kính chọn được là R = 0,6 m = D, nên thực tế trường là hàm bậc: w = 1 trong dải rộng D quanh đường cũ, 0 ngoài dải (trên map_1, R = 1,2 m cho độ dài vùng gần như bằng, 0,500 so với 0,481, nhưng tốn thời gian ×1,45 thay vì ×1,30). Trường mềm không chặn ô nào, nên robot sau vẫn đi chung được khi chỉ có một lối, nhưng các cơ chế lấy mẫu có định hướng bị lái ra xa đường cũ:
- **Tia LEA:** mỗi bước tia trong vùng mềm chỉ được tính độ dài `1/(1 + c·w)` (c = 10). Sector chạy dọc đường cũ trông "ngắn", nên ít được chọn.
- **APF:** điểm mới bị đẩy ra xa đường cũ một đoạn `p·ℓ·w` (p = 2, ℓ là độ dài bước mở rộng) theo hướng từ điểm gần nhất trên đường cũ tới điểm mới. Nếu lực đẩy đưa điểm vào vật cản thì bỏ lực đẩy (`soft_push_safe`); thiếu bước này, phần lớn vòng lặp thêm là vòng bị phí do đẩy vào tường.

So với cách phạt tài nguyên dùng chung trong định tuyến dây (PathFinder [46]), khác biệt là RRT-FConnect không tối ưu chi phí, nên phạt phải đi qua chính cơ chế lấy mẫu chứ không thể cộng vào hàm chi phí.

**Fallback.** Ở khe chỉ có một lối, robot đầu đi qua khe và trường mềm phủ kín nó, nên robot sau thường hết 5 s. Với `soft_fallback`, nếu lần lập có trường mềm thất bại thì lập lại robot đó một lần không có trường mềm (seed khác), thời gian và vòng lặp của cả hai lần cộng vào kết quả. Một biến thể giới hạn lần lập có trường mềm ở 1 s (`soft_time_limit`) đã được thử và loại bỏ (mục 4.5).

**Chọn tham số.** c, p, ρ và thứ tự lập được chọn trên map_1 bằng một luật đặt trước khi quét: độ dài vùng nhỏ nhất, với đường dài thêm ≤ 3% và success không giảm. Đánh giá trên map_0 và map 2–4, không chỉnh lại. Thứ tự lập (theo chỉ số, ngắn trước, dài trước) gần như không ảnh hưởng, nên dùng thứ tự chỉ số.

### 3.6. Các phương pháp so sánh

| Mã | Phương pháp | Vai trò |
|---|---|---|
| M0 | RRT-Connect [40], từng robot độc lập | Baseline |
| M1 | RRT-FConnect, từng robot độc lập | RQ1 |
| M2 | RRT-Connect + giữ chỗ | Baseline của M3 |
| M3 | RRT-FConnect + giữ chỗ | Phương pháp chuẩn |
| M4 | Tách hẳn: lập lần lượt, ngắn trước, đường đã lập thành vật cản; bị chặn thì đưa robot lên đầu, tối đa N lần | RQ4, mức nghiêm ngặt nhất |
| M5 | M3 + I1 (+ fallback) | RQ3 |
| M7 | M3 + I3 | Độ dài, số vùng |

M4 là dạng lập lần lượt của bài toán đường dày không chạm nhau, gần với định tuyến dây nối từng dây một [44]; bài toán này NP-hard khi số lỗ không cố định [41], và có thể không có thứ tự nào thành công.

### 3.7. Cài đặt

Mọi thay đổi trên code gốc đặt sau cờ hoặc khoá JSON, mặc định giữ hành vi gốc; bản reproduce single robot trên nhánh `main` không bị đụng. Các thay đổi trong file gốc: seed cố định, giới hạn thời gian mỗi lần gọi (`search_time_` có đọc nhưng vòng lặp gốc không dùng), giải phóng cây kd sau mỗi lần gọi (bản gốc rò bộ nhớ), các hàm nới, chặn, BFS trong bản đồ, và phần trường mềm trong RRT-FConnect. Phần mới nằm trong file riêng: node đa robot, tìm vùng, I3, trường mềm, script thí nghiệm và kiểm tra. Danh sách đầy đủ kèm lý do và cách kiểm: HUONG_DAN, mục 7.1 (đưa vào phụ lục).

Kiểm thử: mode `aware` với mọi tham số I1 bằng 0 cho đường giống hệt M3 (15/15 kịch bản); unit test cho vùng giao nhau (6.000 cặp ngẫu nhiên sát ngưỡng D ± 3 mm, 0 sai; tắt `vertexGuard` thì kiểm thử báo 133 cặp bỏ sót), rút gọn đường và trường mềm.

---

## Chương 4. Thí nghiệm và kết quả

### 4.1. Câu hỏi nghiên cứu

| # | Câu hỏi | So sánh |
|---|---|---|
| RQ1 | Với robot có kích thước, RRT-FConnect có lập N đường tốt hơn RRT-Connect không? | M1 / M0 |
| RQ2 | Giữ chỗ điểm đầu, đích được gì và mất gì? | M3 / M1 |
| RQ3 | Cho planner biết đường của robot khác (I1) có giảm chồng chéo không? | M5 / M3 |
| RQ4 | Chồng chéo tăng thế nào theo N và độ rộng khe? Tách hẳn đường mất bao nhiêu? | M4 / M3 |

RQ5 (đường ít chồng chéo có cho kế hoạch phối hợp tốt hơn không) thuộc giai đoạn 2, trình bày ở chương 6.

### 4.2. Thiết lập

**Môi trường.** 15 môi trường từ dataset của paper: blobs_10/20/40, narrow_10/20, flappy_10/20, rooms_10/20, và các biến thể khe hẹp 2, 4, 6 m của flappy_10 và rooms_10. Khe 20 m của dataset gốc cho tới 19 đường song song trên lưới 0,5 m, hiếm khi buộc chồng chéo, nên cần các khe hẹp. Mỗi môi trường 5 bản đồ.

**Kịch bản.** Mỗi bản đồ 200 kịch bản: 5 loại × 4 mức N (2, 4, 8, 16) × 10. Các loại: `random_50`, `random_150` (s–g ngẫu nhiên, cách nhau ít nhất 50 hoặc 150 m), `parallel` (đi từ dải dưới lên dải trên, cùng thứ tự), `crossing` (đích xếp ngược, đường buộc cắt nhau), `swap` (cứ một robot đi ngược chiều, tạo vùng đối đầu). Mọi kịch bản được kiểm tra có lời giải (BFS, có giữ chỗ) khi sinh; 240/15.000 không sinh được ở hai bản đồ bị bít, nên tổng là 14.760.

**Giới hạn.** 5 s mỗi lần gọi planner, 60 s cho cả N robot. Không dùng giới hạn 100.000 vòng của single robot: trên blobs_40 nó chỉ cho 5–18% robot tìm được đường, so với 90–100% với 5 s. M4 chỉ chạy tới N = 8 (với N = 8 đã gần như luôn bị chặn).

**Tiêu chí.** Success (mọi robot có đường và qua kiểm tra độc lập); tổng độ dài; số vùng; độ dài nằm trong vùng (trung bình trên hai đường mỗi vùng); vùng đối đầu; số cặp robot có xung đột; số vùng chứa điểm đầu, đích; thời gian lập; tổng góc quay. Thất bại được phân loại: `planner_limit` (BFS có đường nhưng planner hết giờ), `blocked` (M4), `time_total`.

**Cách so.** Các phương pháp chạy xen kẽ từng kịch bản, cùng seed. Khi so hai phương pháp, dùng tỉ số tổng trên các kịch bản cả hai cùng thành công, kèm CI 95% bootstrap theo kịch bản (2.000 lần). Thời gian đo bằng đồng hồ đơn điệu.

**Phần cứng và độ tin cậy đo.** Một tiến trình trên laptop, WSL2. Mỗi kịch bản 1 lần chạy (thiết kế ban đầu 5 lần, gấp 16–31 ngày máy). Để phát hiện máy chậm (nhiệt, nguồn điện), một bài đo tốc độ cố định 15 kịch bản chạy trước và sau mỗi bản đồ; bản đồ chạy khi máy chậm quá ngưỡng thì chạy lại, hoặc được giữ khi chi phí mỗi vòng lặp khớp với lượt chuẩn. Tỉ số thời gian giữa hai phương pháp ít bị ảnh hưởng vì chúng chạy xen kẽ.

### 4.3. Baseline: RQ1, RQ2, RQ4

75 bản đồ, 70.110 lần chạy, khoảng 3,6 ngày máy. Kiểm tra độc lập ban đầu phát hiện 24 bản ghi thiếu vùng (trên 53.727), do bước lấy điểm bỏ mất đỉnh ở góc nhọn; sau khi sửa (mục 3.3, A2) và tính lại vùng trên các đường đã lưu: **0 vi phạm**, khoảng cách tới vật cản nhỏ nhất 0,465 m (yêu cầu 0,30 m).

**Bảng 4.1.** Success sau kiểm tra độc lập, N = 2–16 (M4: N ≤ 8).

| Mã | Success |
|---|---|
| M0 | 84,2% |
| M1 | 85,4% |
| M2 | 84,1% |
| M3 | 85,2% |
| M4 | 33,5% (59,4% với N = 2; 30,7% với N = 4; 10,5% với N = 8) |

**Bảng 4.2.** So sánh ghép cặp (tỉ số, CI 95%).

| So sánh | Ca chung | Thời gian lập | Độ dài | Số vùng | Độ dài trong vùng |
|---|---|---|---|---|---|
| M1 / M0 | 11.949 | 0,897 [0,884; 0,910] | 0,979 [0,978; 0,981] | 0,911 [0,905; 0,916] | 1,101 |
| M3 / M1 | 12.260 | 1,013 [1,004; 1,022] | 1,001 | 0,999 | 0,994 |
| M4 / M3 | 3.663 | 5,625 [5,118; 6,159] | 1,099 [1,092; 1,106] | 0 | 0 |

**RQ1.** RRT-FConnect lập nhanh hơn RRT-Connect 10% và cho đường ngắn hơn 2%, nhưng lợi ích phụ thuộc môi trường: nhanh hơn rõ ở narrow, blobs_20, các khe 2/4 m; chậm hơn ở flappy_10 (×1,14) và flappy_20 (×1,05), giống xu hướng ở single robot. Số vùng giảm 9% nhưng độ dài nằm trong vùng tăng 10%: ít vùng hơn không có nghĩa ít chồng chéo hơn. Giả thuyết chỉ đúng một phần.

**RQ2.** Giữ chỗ đưa số ca có vùng chứa điểm đầu, đích từ 5.013 (M1) về 0, không lần nào phải bỏ giữ chỗ, với thời gian lập +1,5% [0,6%; 2,5%] và độ dài gần như không đổi. M3 được chọn làm phương pháp chuẩn.

**RQ4.** Tách hẳn đường không khả thi khi N tăng: success giảm từ 59% (N = 2) xuống 10% (N = 8), phần lớn do `blocked` (6.422, so với 937 `planner_limit`). Khi thành công, M4 tốn ×5,6 thời gian và đường dài hơn 10%. Với M3, success giảm từ 92,0% (N = 2) xuống 77,9% (N = 16). Kết quả ủng hộ việc cho phép các đường gần nhau rồi xử lý bằng phối hợp.

[Hình: success theo môi trường; chỉ số theo N; tỉ số ghép cặp theo môi trường; ảnh hưởng độ rộng khe. Có sẵn trong `docs/data/multi_full/figures/`.]

### 4.4. Rút gọn đường (I3)

map_0 của 15 môi trường, M0–M3, mỗi lần chạy ghi cả đường trước và sau rút gọn, nên tỉ số so trên **cùng một đường**. Số liệu của M3 (M0–M2 gần như giống hệt):

| Chỉ số | Sau / trước |
|---|---|
| Tổng độ dài | 0,834 [0,833; 0,836] |
| Tổng góc quay | 0,062 |
| Số vùng | 0,506 [0,497; 0,515] |
| Độ dài trong vùng | 0,696 [0,678; 0,714] |
| Số cặp robot có xung đột | 0,985 |

I3 rẻ và có ích: đường ngắn hơn 17%, gần như hết gấp khúc, số vùng giảm một nửa. Nhưng số cặp robot có xung đột gần như giữ nguyên: rút gọn gộp vùng vụn, không tách được các đường đi chung lối. Ở blobs và rooms, tỉ lệ chồng chéo còn tăng nhẹ vì đường thẳng hơn dồn vào cùng một lối. I3 được bật cho mọi thí nghiệm sau.

Lượt chạy này bị máy chậm khoảng ×2,5, nên chỉ dùng số liệu hình học, không dùng success và thời gian.

### 4.5. Planner biết đường của robot khác (I1, RQ3)

**Thiết lập.** M5 so với M3, cả hai bật I3, chạy xen kẽ, cùng seed. Tham số chọn trên map_1 (mục 3.5); đánh giá trên map_0 × 15 môi trường × 200 kịch bản, rồi lặp lại trên map 2, 3, 4 với cùng cấu hình, không chỉnh gì thêm (tổng 11.880 kịch bản; flappy_10_gap4/map_4 bị chia cắt nên chỉ có 80).

**Bảng 4.3.** Tỉ số M5 / M3 trên map_0 (3.000 kịch bản).

| | I1 | I1 + fallback |
|---|---|---|
| Success M3 / M5 | 2729 / 2370 | 2776 / 2783 |
| Độ dài vùng | 0,478 [0,466; 0,489] | 0,521 [0,509; 0,533] |
| Vùng đối đầu | 0,684 | 0,731 |
| Tổng độ dài | 1,022 | 1,024 |
| Số vùng | 1,197 | 1,203 |
| Số cặp robot có xung đột | 0,997 | 0,997 |
| Thời gian lập | 1,375 | 2,093 [2,00; 2,20] |

Kiểm tra độc lập: 5.099 và 5.559 lần chạy, 0 vi phạm.

**I1 không fallback.** Độ dài vùng còn một nửa, vùng đối đầu ×0,68, đường chỉ dài thêm 2%. Nhưng success giảm từ 91,0% xuống 79,0%, gần như toàn bộ ở khe một lối và bản đồ dày (flappy_10_gap2 122 → 25, rooms_10_gap2 186 → 81, narrow_20 100 → 33, blobs_40 128 → 88). 8 môi trường nhiều lối không mất ca nào. Nguyên nhân: robot đầu qua khe, trường mềm phủ kín khe, robot sau hết 5 s.

**I1 + fallback.** Fallback lấy lại toàn bộ success (M5 bằng M3 ở mọi môi trường, chênh ≤ 11 ca). Độ dài vùng tăng nhẹ lên 0,521 vì tỉ số giờ tính cả các ca khe một lối, nơi robot buộc đi chung (flappy_10_gap2 0,873, narrow_20 0,789); ở 10 môi trường nhiều lối tỉ số gần như không đổi so với bản không fallback (0,37–0,62). Giá phải trả là thời gian ×2,1, tập trung ở khe hẹp (flappy_10_gap2 ×5,5, rooms_10_gap2 ×4,8), vì lần lập có trường mềm thất bại đã tiêu hết 5 s.

**Giới hạn thời gian ngắn cho lần lập có trường mềm (bị loại).** Trên map_1 (5 môi trường hẹp, 880 kịch bản), cho lần lập có trường mềm chỉ 1 s làm thời gian giảm từ ×1,93 xuống ×1,45, nhưng độ dài vùng về 0,966 (so với 0,596) và success M5 giảm từ 462 xuống 430. Planner có trường mềm thường cần hơn 1 s, nên phần lớn lần gọi rơi về lập không có trường mềm và I1 mất tác dụng.

**Map 2–4.** Cùng cấu hình I1 + fallback, chạy lại trên ba bản đồ khác của mỗi môi trường. Kết quả lặp lại trên từng bản đồ.

**Bảng 4.4.** Tỉ số M5 / M3 theo bản đồ, I1 + fallback. CI 95% bootstrap theo kịch bản.

| | map_0 | map_2 | map_3 | map_4 | Gộp 0, 2, 3, 4 |
|---|---|---|---|---|---|
| Kịch bản | 3000 | 3000 | 3000 | 2880 | 11.880 |
| Success M3 / M5 | 2776 / 2783 | 2737 / 2765 | 2603 / 2651 | 2378 / 2420 | 10.494 / 10.619 (88,3% / 89,4%) |
| Độ dài vùng | 0,521 | 0,553 | 0,534 | 0,477 | 0,525 [0,518; 0,531] |
| Vùng đối đầu | 0,731 | 0,740 | 0,724 | 0,656 | 0,717 [0,707; 0,728] |
| Tổng độ dài | 1,024 | 1,024 | 1,025 | 1,021 | 1,024 [1,023; 1,025] |
| Số vùng | 1,203 | 1,225 | 1,229 | 1,149 | 1,205 [1,198; 1,212] |
| Số cặp robot có xung đột | 0,997 | 1,000 | 1,001 | 0,999 | 0,999 [0,997; 1,001] |
| Thời gian lập | 2,093 | 2,016 | 1,823 | 1,697 | 1,926 [1,885; 1,973] |

Gộp bốn bản đồ, M5 thành công nhiều hơn M3 125 kịch bản. Hai phương pháp thất bại theo hai cách khác nhau: M3 thất bại chủ yếu vì một lần lập hết 5 s (1.372 lần, M5 814), còn M5 hay vượt giới hạn 60 s cho cả N robot hơn (447 lần, M3 14), vì lần lập có trường mềm thất bại rồi lập lại tốn gấp đôi. Kiểm tra độc lập trên cả bốn bản đồ: 21.113 lần chạy, 0 vi phạm, đường cách vật cản ít nhất 0,356 m.

Theo môi trường (gộp bốn bản đồ): độ dài vùng còn 0,39–0,62 ở 12 môi trường; 0,69–0,91 ở ba môi trường khe một lối hoặc khe hẹp dày (narrow_20 0,691, rooms_10_gap2 0,707, flappy_10_gap2 0,908). Thời gian ×1,07–1,62 ở 11 môi trường; ×1,99 ở narrow_20 và ×3,3–4,9 ở khe hẹp (flappy_10_gap4 3,32, rooms_10_gap2 3,73, flappy_10_gap2 4,87). Theo N: độ dài vùng 0,48 (N = 2) đến 0,53 (N = 16); thời gian 1,40 đến 2,06. Bảng đầy đủ: `docs/data/i1_fallback_all`, từng bản đồ ở `docs/data/i1_fallback_map{2,3,4}`.

**Trả lời RQ3.** Trên bốn bản đồ mỗi môi trường, I1 + fallback giữ success ngang M3 (nhỉnh hơn 1,1 điểm phần trăm), cắt độ dài vùng giao nhau còn khoảng một nửa (0,525) và vùng đối đầu còn ×0,72, với đường dài thêm 2,4%; đổi lại thời gian lập ×1,9. Kết quả lặp lại trên từng bản đồ (độ dài vùng 0,48–0,55). Giả thuyết đúng ở phần chồng chéo, nhưng **sai ở phần tách robot**: số cặp robot có xung đột không đổi (0,997). I1 rút ngắn đoạn đi chung nhưng không làm hai robot hết gặp nhau.

### 4.6. Thảo luận

- **Không cải tiến nào giảm số cặp robot có xung đột** (I3 0,985; I1 0,997). Với 2–16 robot trên cùng bản đồ 200 × 200 m, các cặp đường gặp nhau ở đâu đó là gần như chắc chắn; điều giai đoạn 1 điều khiển được là gặp nhau ngắn hay dài, ở đâu, đối đầu hay không. Đó là đầu vào tốt hơn cho giai đoạn 2, nhưng không thay được giai đoạn 2.
- **Ít vùng không có nghĩa ít chồng chéo.** M1 có ít vùng hơn M0 nhưng chồng chéo nhiều hơn; I1 tăng số vùng ×1,2 trong khi độ dài vùng giảm một nửa (một đoạn đi chung dài bị tách thành vài chỗ cắt ngắn). Báo cáo cả hai đại lượng là cần thiết.
- **Khe một lối là giới hạn của I1.** Trường mềm không phân biệt "có lối khác" và "không có lối khác". Fallback giải quyết success nhưng tốn thời gian; cách rẻ hơn (trường mềm yếu đi ở khe, biết trước từ bản đồ) là hướng mở.
- **Độ tin cậy của thời gian.** Success và thời gian nhạy với tốc độ máy vì giới hạn 5 s tính theo đồng hồ: cùng seed, success của M3 giữa hai lượt map_0 khác nhau (2729 và 2776). Các chỉ số hình học có CI hẹp và ổn định hơn.

### 4.7. Giới hạn của thí nghiệm

- 1 lần chạy mỗi kịch bản; biến thiên đến từ 200 kịch bản mỗi bản đồ, không phải từ seed.
- I3 và I1 được đánh giá trên một phần bản đồ (I3: map_0; I1: map_0, 2, 3, 4; map_1 dùng để chọn tham số), không phải đủ 75.
- Lưới 0,5 m buộc dùng robot nhỏ và bỏ ba môi trường 40%; kết quả không so trực tiếp được với single robot (robot dạng điểm).
- Giai đoạn 1 chưa có thời gian, nên trong chương này chưa đo được vùng ngắn hơn có thực sự giảm thời gian chờ không. Giai đoạn 2 đã đo được: thời gian chờ ×0,19, makespan ×0,92 (chương 6).

---

## Chương 5. Giai đoạn 2: phối hợp

### 5.1. Phát biểu bài toán

Đầu vào là kết quả của giai đoạn 1: N đường gấp khúc `P_i` và tập vùng giao nhau, mỗi vùng ghi khoảng độ dài cung `[vào, ra]` trên hai đường. Giai đoạn 2 cần một **kế hoạch chạy**: cho mỗi robot, nó đi dọc đường của mình lúc nào và dừng chờ ở đâu, sao cho tâm hai robot luôn cách nhau ít nhất 2r. Đường không được đổi.

Giả định:
- robot là đĩa đi được mọi hướng;
- robot chỉ có hai trạng thái, đi với v_max hoặc đứng yên; không mô hình gia tốc;
- lập kế hoạch tập trung, như giai đoạn 1.

Mọi robot cùng v_max, nên v_max chỉ đổi đơn vị thời gian; các số dưới đây dùng v_max = 1 m/s.

Tiêu chí đánh giá:
- tỉ lệ ra được kế hoạch;
- số kịch bản gặp deadlock với thứ tự mặc định;
- sum of costs: tổng thời gian tới đích của mọi robot;
- makespan: thời gian tới khi robot cuối cùng tới đích;
- tổng thời gian chờ.

Sum of costs và makespan thường không tối ưu được cùng lúc [4].

### 5.2. Mô hình: vùng, sự kiện và đồ thị phụ thuộc

**Điều kiện an toàn.** Theo định nghĩa ở A2, ngoài các vùng của cặp (a, b), hai đường luôn cách nhau ít nhất D. Vì vậy chỉ cần một điều kiện: **a và b không cùng lúc nằm trong một vùng của chúng**. Khi điều kiện này đúng, hai robot luôn cách nhau ít nhất D = 2r + m, với mọi cách chạy.

Mỗi khoảng `[vào, ra]` được nới thêm `eps` = 0,2 m về hai phía. Phần nới này bù cho việc đầu vùng chỉ được lấy mẫu với bước 0,1 m.

**Thứ tự.** Mỗi vùng được gán một robot đi trước. Robot đi sau dừng ở đầu khoảng của mình cho tới khi robot đi trước đã ra khỏi khoảng của nó.

**Sự kiện và đồ thị.** Mỗi robot có các sự kiện *vào(z)* tại `vào − eps` và *ra(z)* tại `ra + eps`, sắp theo vị trí dọc đường. Đồ thị phụ thuộc có nút là các sự kiện, và hai loại cạnh:
- cạnh nối các sự kiện liên tiếp của cùng một robot;
- với mỗi vùng z, cạnh từ *ra(z)* của robot đi trước tới *vào(z)* của robot đi sau.

Đây là ý của Action Dependency Graph [13], dùng trên đường liên tục thay vì trên lưới, giống khung vùng tới hạn của Pecora và cộng sự [12].

**Deadlock** là khi đồ thị có chu trình: mỗi robot trong chu trình đang chờ một robot khác cũng trong chu trình. Deadlock được phát hiện bằng sắp xếp tô-pô, và từ các nút còn lại lấy ra một chu trình để sửa.

**Lập lịch.** Khi đồ thị không có chu trình, thời gian sớm nhất của mọi sự kiện tính được bằng một lượt theo thứ tự tô-pô:
- sự kiện *vào* xảy ra khi robot đã tới nơi **và** mọi robot nó phải chờ đã ra khỏi vùng;
- sự kiện *ra* xảy ra ngay khi robot tới nơi.

Kết quả là chuyển động của mỗi robot: các đoạn đi với v_max, xen giữa là các lần đứng chờ.

### 5.3. Thứ tự mặc định và ràng buộc điểm đầu, điểm đích

**Mặc định:** robot tới vùng trước thì đi trước. Vì mọi robot cùng vận tốc, chỉ cần so vị trí `vào` trên hai đường; nếu bằng nhau thì robot có chỉ số nhỏ hơn đi trước.

**Ràng buộc bắt buộc:**
- robot có điểm đầu trong vùng đang ở trong vùng lúc t = 0, nên phải đi trước;
- robot có điểm đích trong vùng sẽ đứng đó mãi, nên phải đi sau cùng.

Nếu hai ràng buộc ngược nhau thì không có kế hoạch nào với các đường này. Nhờ giữ chỗ ở A1, trường hợp này không xảy ra trong thí nghiệm.

### 5.4. Sửa deadlock

**Tầng 1: đổi thứ tự.** Lấy một chu trình, thử đổi thứ tự ở từng vùng tự do trong chu trình (vùng không bị ràng buộc điểm đầu, điểm đích).
- Nếu có lần đổi làm hết mọi chu trình: giữ lần đổi cho sum of costs thấp nhất.
- Nếu không: giữ một lần đổi ngẫu nhiên, không đảo lại lần vừa đổi, rồi lặp lại với chu trình mới.
- Tối đa 200 lần lập lịch.

**Tầng 2: một thứ tự ưu tiên chung.** Nếu tầng 1 hết lượt thử, mọi vùng đi theo một thứ tự ưu tiên giữa các robot: robot ưu tiên cao hơn luôn đi trước. Ràng buộc điểm đầu, điểm đích vẫn giữ.

*Khi không có ràng buộc điểm đầu, điểm đích, tầng 2 luôn cho kế hoạch không deadlock.* Lý do:
- robot ưu tiên cao nhất không phải chờ ai, nên tới đích;
- robot ưu tiên thứ k chỉ chờ các robot ưu tiên cao hơn. Theo quy nạp, các robot đó đều tới đích và rời mọi vùng, nên robot thứ k cũng tới đích.

Tầng 2 thử 10 thứ tự ưu tiên rồi giữ thứ tự cho sum of costs thấp nhất: thứ tự lập đường, thứ tự ngược lại, đường dài nhất trước, đường ngắn nhất trước, và 6 thứ tự ngẫu nhiên.

Thiết kế ban đầu định lập lại đường cho một robot trong chu trình. Tầng 2 thay được việc đó mà không phải gọi lại planner. Lập lại đường chỉ còn cần khi ràng buộc điểm đầu, điểm đích ngược nhau, và trường hợp này chưa gặp.

### 5.5. Thứ tự tốt hơn bằng tìm kiếm cục bộ

Luật "ai tới trước đi trước" quyết định từng vùng riêng lẻ. Tìm kiếm cục bộ xét cả kế hoạch: leo đồi trên thứ tự, bắt đầu từ thứ tự sau bước sửa deadlock.

**Phép đổi.** Chỉ thử ở chỗ có robot thực sự phải chờ, vì đổi thứ tự ở vùng không ai chờ thì không giảm được gì:
- đổi thứ tự ở một vùng mà robot đi sau đã phải chờ;
- với hai robot của vùng đó, cho robot đã phải chờ đi trước ở mọi vùng chung của hai robot.

**Mỗi vòng** thử mọi phép đổi, giữ phép làm giảm sum of costs nhiều nhất mà không tạo chu trình. Dừng khi không phép nào giảm được, hoặc khi đã lập lịch 300 lần.

Đây là leo đồi, không phải tối ưu toàn cục; chọn thứ tự tối ưu là bài toán khó tổ hợp. Kế hoạch sau tìm kiếm vẫn không có chu trình, nên mọi tính chất an toàn ở mục 5.6 vẫn giữ.

### 5.6. Thực thi và robot bị trễ

Kế hoạch được ghi dưới dạng **thứ tự**, không phải giờ cố định. Khi chạy, robot chỉ vào một vùng khi robot đi trước đã thực sự ra khỏi vùng đó. Nếu một robot chậm hơn dự tính, các robot phụ thuộc vào nó chờ lâu hơn nhưng không va chạm. Đây là lý do chính để dùng đồ thị phụ thuộc thay vì lịch theo giờ [13][16].

Để kiểm điều này, mỗi robot, với xác suất p, dừng một lần lâu U(0, d_max) giây ở một điểm ngẫu nhiên trên đường, mà kế hoạch không biết trước. Ba cách chạy được so trên cùng các lần dừng:
- **theo thứ tự:** như trên; thời gian tính lại từ chuyển động thật;
- **theo giờ cố định** (baseline): mỗi robot giữ lịch đã lập của mình; lần dừng đẩy phần còn lại trong lịch của nó lùi lại, nhưng nó không nhìn robot khác;
- **không phối hợp:** mọi robot xuất phát cùng lúc và không chờ. Cách này chỉ để thấy mức xung đột nếu bỏ giai đoạn 2.

### 5.7. Kiểm tra độc lập và cài đặt

**Kiểm tra độc lập.** Từ chuyển động đã tính, vị trí mọi robot được lấy mẫu mỗi 0,05 s, rồi đo khoảng cách nhỏ nhất giữa hai robot. Phần kiểm tra chỉ dùng đường và chuyển động, không dùng vùng. Va chạm là khi khoảng cách dưới 2r = 0,5 m.

**Cài đặt.** Giai đoạn 2 là các file Python mới, chỉ đọc JSON kết quả của giai đoạn 1; không sửa code gốc, không chạy lại planner:
- `coordinate_multi.py`: thứ tự, đồ thị, sửa deadlock, tìm kiếm cục bộ, lập lịch, robot bị trễ, kiểm tra;
- `analyze_rq5.py`: bảng ghép cặp;
- `animate_multi_plan.py` và `rviz_multi_plan.py`: vẽ hình động và phát lại kế hoạch trên RViz.

---

## Chương 6. Thí nghiệm giai đoạn 2

### 6.1. Câu hỏi

- **RQ5.** Đường ít chồng chéo hơn (M5) có cho kế hoạch phối hợp tốt hơn không? So M5 với M3.
- **Câu hỏi phụ:**
  - thực thi theo thứ tự có an toàn khi robot bị trễ không, so với theo giờ cố định?
  - tìm kiếm cục bộ trên thứ tự cải thiện kế hoạch bao nhiêu?

### 6.2. Thiết lập

**Đầu vào.** Mọi lần chạy thành công của M3 và M5 + fallback ở mục 4.5, trên map 0, 2, 3, 4: M3 10.494, M5 10.619, tổng 21.113. Map_1 không dùng, vì là map chỉnh tham số.

**Tham số.** `eps` = 0,2 m; v_max = 1 m/s; sửa deadlock 200 + 10 lần thử; kiểm tra mỗi 0,05 s. Mức trễ chính là p = 0,5, d_max = 20 s; con số này cỡ 5% thời gian đi một đường (300–500 s). Mọi tham số được đặt trước khi chạy.

**Cách so.** Ghép cặp như chương 4: 10.214 kịch bản mà cả hai phương pháp đều có đường, tỉ số tổng M5 / M3, CI 95% bootstrap theo kịch bản.

**Thời gian chạy.** 2 phút cho cả 21.113 lần chạy với 10 tiến trình. Có tìm kiếm cục bộ thì 21 phút.

### 6.3. Lập kế hoạch và an toàn

- **Mọi lần chạy đều ra kế hoạch:** 21.113/21.113.
- **Deadlock với thứ tự mặc định:** M3 560 (5,3%), M5 165 (1,6%).
  - Tầng 1 (đổi thứ tự) gỡ được 545 và 164 kịch bản, thường sau khoảng 3 lần lập lịch.
  - Tầng 2 (thứ tự ưu tiên chung) gỡ nốt 15 và 1 kịch bản còn lại, đều có N = 16 ở narrow_20 và các khe hẹp của flappy.
- **Không có ràng buộc điểm đầu, điểm đích nào ngược nhau.**
- **Kiểm tra độc lập: không có va chạm.** Khoảng cách nhỏ nhất giữa hai robot là 0,5986 m. Con số này thấp hơn D một chút vì sai số lấy mẫu vùng (khoảng 2 mm), nhưng vẫn cao hơn xa ngưỡng va chạm 0,5 m.

### 6.4. RQ5: M5 so với M3

**Bảng 6.1.** Tỉ số M5 / M3 trên 10.214 cặp kịch bản; thứ tự mặc định cộng bước sửa deadlock.

| | Gộp | N = 2 | N = 4 | N = 8 | N = 16 |
|---|---|---|---|---|---|
| Deadlock M3 / M5 | 509 / 134 | 0 / 0 | 4 / 3 | 93 / 17 | 412 / 114 |
| Tổng thời gian chờ | 0,193 [0,184; 0,202] | 0,375 | 0,259 | 0,196 | 0,189 |
| Makespan | 0,920 [0,915; 0,924] | 0,999 | 0,988 | 0,929 | 0,798 |
| Sum of costs | 0,896 [0,890; 0,902] | 1,000 | 0,991 | 0,947 | 0,836 |
| Thời gian chờ / sum of costs, M3 → M5 | 15,3% → 3,3% | 0,8% → 0,3% | 3,0% → 0,8% | 9,2% → 1,9% | 23,1% → 5,2% |
| Makespan / khi không chờ, M3 → M5 | 1,129 → 1,021 | 1,010 → 1,004 | 1,036 → 1,009 | 1,120 → 1,020 | 1,353 → 1,052 |

Theo bản đồ, kết quả lặp lại: thời gian chờ ×0,17–0,23, makespan ×0,91–0,93.

Theo môi trường:
- thời gian chờ ×0,13–0,36 ở 14/15 môi trường;
- makespan giảm mạnh nhất ở flappy (×0,77–0,82);
- ngoại lệ là flappy_10_gap2, môi trường chỉ có một khe một lối: thời gian chờ ×0,87 [0,75; 1,00], makespan ×0,99. Ở đây robot buộc đi chung khe; RQ3 cũng cho độ dài vùng chỉ còn ×0,91 ở môi trường này.

Đường của M5 dài hơn 2,4%, nhưng sum of costs vẫn giảm 10%, vì thời gian chờ giảm nhiều hơn phần đường dài thêm.

**Trả lời RQ5.** Đường ít chồng chéo hơn cho kế hoạch tốt hơn rõ:
- ít deadlock hơn 3,8 lần;
- thời gian chờ còn 1/5;
- makespan −8% (−20% khi N = 16);
- sum of costs −10%.

Lợi ích tăng theo số robot, và chỉ mất đi ở khe một lối. Giả thuyết RQ5 đúng.

[Hình: `docs/figures/sim_m3_vs_m5_flappy_10_gap4_142.gif`, vài khung hình M3 và M5 cùng đồng hồ. Đây là kịch bản chênh nhiều nhất, không phải kịch bản điển hình.]

### 6.5. Đổi thời gian lập lấy thời gian chạy

I1 + fallback làm thời gian lập ×1,9 (mục 4.5). Bảng 6.2 đặt phần tăng đó cạnh phần makespan rút được.

**Bảng 6.2.** Trung bình mỗi kịch bản, v_max = 1 m/s.

| | Gộp | N = 2 | N = 4 | N = 8 | N = 16 |
|---|---|---|---|---|---|
| Thời gian lập của M3 (s) | 1,75 | 0,71 | 1,22 | 2,12 | 3,24 |
| M5 lập lâu hơn (s) | 1,62 | 0,29 | 1,01 | 2,13 | 3,43 |
| Makespan của M3 (s) | 389 | 312 | 350 | 403 | 511 |
| M5 rút makespan (s) | 31,3 | 0,3 | 4,3 | 28,6 | 103,6 |

- Khi N ≥ 8, phần makespan rút được lớn hơn phần lập lâu thêm 10–30 lần.
- Khi N = 2, hai phần ngang nhau.
- Số giây rút được tỉ lệ nghịch với v_max. Ở 5 m/s, N = 8 vẫn rút được khoảng 5,7 s, so với 2,1 s lập lâu thêm.

### 6.6. Robot bị trễ

**Bảng 6.3.** Số kịch bản có hai robot gần nhau dưới 0,5 m (trên 10.214 cặp kịch bản; p = 0,5, d_max = 20 s).

| Cách chạy | M3 | M5 |
|---|---|---|
| Theo kế hoạch, không trễ | 0 | 0 |
| Theo thứ tự, có trễ | 0 | 0 |
| Theo giờ cố định, có trễ | 2452 (24%) | 2336 (23%) |
| Không phối hợp | 4182 (41%) | 3776 (37%) |

- **Chạy theo thứ tự không bao giờ va chạm**, đúng như thiết kế.
- **Chạy theo giờ cố định va chạm ở khoảng một phần tư số kịch bản**, tăng theo N: M3 có 46, 215, 680, 1511 kịch bản va chạm ở N = 2, 4, 8, 16.
- M5 không làm cách chạy theo giờ cố định an toàn hơn đáng kể: phần an toàn đến từ thứ tự, còn I1 làm kế hoạch nhanh hơn.
- Khi có trễ, sum of costs M5 / M3 vẫn là 0,898.

**Độ nhạy theo mức trễ.** Thêm ba mức trễ, trên mọi lần chạy có kế hoạch (M3 10.494, M5 10.619):

**Bảng 6.4.** Kết quả theo mức trễ.

| Mức trễ | Va chạm khi chạy theo thứ tự | Va chạm khi chạy theo giờ cố định, M3 / M5 | Thời gian tăng thêm / tổng thời gian dừng, M3 / M5 | Makespan có trễ / không trễ | Sum of costs có trễ, M5 / M3 |
|---|---|---|---|---|---|
| p = 0,5, d_max = 5 s | 0 | 20,0% / 19,3% | 1,23 / 1,12 | ×1,004 | 0,896 |
| p = 0,5, d_max = 20 s (mức chính) | 0 | 24,6% / 23,4% | 1,37 / 1,34 | ×1,018 | 0,898 |
| p = 0,5, d_max = 60 s | 0 | 30,3% / 25,3% | 1,64 / 1,71 | ×1,07–1,08 | 0,907 |
| p = 1, d_max = 20 s | 0 | 32,8% / 31,2% | 1,34 / 1,27 | ×1,035 | 0,898 |

Cột "thời gian tăng thêm / tổng thời gian dừng" so phần sum of costs tăng thêm khi chạy theo thứ tự với tổng thời gian các robot tự dừng. Giá trị trên 1 nghĩa là trễ của một robot lan sang các robot phải chờ nó.

Đọc bảng:
- Ở mọi mức trễ, chạy theo thứ tự không va chạm. Khoảng cách nhỏ nhất vẫn là 0,5986 m.
- Chạy theo giờ cố định va chạm ở 19–33% số lần chạy, tăng theo mức trễ. Ngay cả trễ nhỏ (tối đa 5 s) cũng đủ gây va chạm ở 1/5 số lần chạy.
- Trễ lan sang robot khác nhưng không bùng nổ: mỗi giây dừng làm tổng thời gian tăng 1,1–1,7 giây.
- Lợi thế của M5 gần như không đổi theo mức trễ (sum of costs ×0,90–0,91).
- Khi trễ lớn (60 s), M5 va chạm theo giờ cố định ít hơn M3 rõ hơn (25,3% so với 30,3%), vì có ít vùng chung để va vào. Dù vậy, chạy theo giờ cố định vẫn không an toàn với cả hai phương pháp.

[Hình: `docs/figures/sim_delays_m3_flappy_10_gap4_142.gif`, cùng các lần dừng, chạy theo thứ tự và theo giờ cố định; có một va chạm ở khe dưới.]

### 6.7. Thứ tự bằng tìm kiếm cục bộ

**Bảng 6.5.** Kế hoạch sau tìm kiếm cục bộ so với thứ tự ban đầu (map 0, 2, 3, 4; tối đa 300 lần lập lịch).

| Sau / trước | M3 | M5 |
|---|---|---|
| Tổng thời gian chờ | 0,723 [0,715; 0,731] | 0,659 [0,647; 0,670] |
| Sum of costs | 0,958 [0,956; 0,959] | 0,989 [0,988; 0,989] |
| Makespan | 0,973 [0,971; 0,974] | 0,994 [0,993; 0,994] |
| Sum of costs khi N = 2 / 4 / 8 / 16 | 0,998 / 0,990 / 0,963 / 0,942 | 0,999 / 0,997 / 0,992 / 0,983 |

- Với M3, tìm kiếm lợi nhất ở flappy (sum of costs ×0,92–0,94) và ít nhất ở rooms và blobs (×0,97–0,98).
- **Giới hạn 300 lần chưa đủ khi N = 16.** Ở N = 16, 1045 lần chạy M3 chạm giới hạn. Chạy lại map_0 với 1000 lần, sum of costs của M3 ở N = 16 giảm thêm từ ×0,937 xuống ×0,908; với N ≤ 8 thì kết quả gần như không đổi.
- Sau khi cả hai cùng được tìm kiếm, M5 / M3: thời gian chờ 0,176, makespan 0,940 (0,832 khi N = 16), sum of costs 0,925. Khoảng cách giữa hai phương pháp hẹp lại, nhưng M5 vẫn tốt hơn rõ.
- **Lập đường tốt quan trọng hơn đổi thứ tự.** M3 sau tìm kiếm vẫn kém M5 chưa tìm kiếm: tìm kiếm rút makespan của M3 còn ×0,973, trong khi M5 so với M3 là ×0,920.
- Hai cải tiến cộng được với nhau: M5 cộng tìm kiếm là tốt nhất.

### 6.8. Thảo luận và giới hạn

- **Vùng ngắn hơn chuyển thành thời gian chờ ít hơn.** Giai đoạn 1 không giảm được số cặp robot có xung đột (RQ3), nhưng giai đoạn 2 cho thấy điều đó không quan trọng bằng: điều quyết định thời gian chờ là robot đi chung bao lâu, không phải có gặp nhau hay không.
- **Đồ thị phụ thuộc là phần giữ an toàn**, kể cả khi robot chạy lệch kế hoạch. Phần lập đường (I1) và thứ tự (tìm kiếm cục bộ) chỉ quyết định kế hoạch nhanh hay chậm.
- **Giới hạn của mô hình:**
  - robot đi mọi hướng, không có gia tốc. Robot vi sai phải quay tại chỗ ở góc và tăng giảm tốc, nên makespan sẽ lớn hơn; chưa kiểm được tỉ số M5 / M3 còn giữ không;
  - đường cố định từ giai đoạn 1; giai đoạn 2 không đổi đường;
  - trễ chỉ là một lần dừng mỗi robot; chưa xét robot hỏng hẳn hay vật cản mới (ngoài phạm vi);
  - tìm kiếm cục bộ là leo đồi với giới hạn lần thử; khi N = 16 còn chưa hội tụ.
- **Bước kiểm tra 0,05 s là đủ.** Với v_max = 1 m/s, khoảng cách giữa hai robot thay đổi tối đa 2 m/s. Giữa hai lần lấy mẫu, khoảng cách thật chỉ có thể thấp hơn giá trị đo ở hai đầu tối đa 0,05 m. Khoảng cách đo nhỏ nhất là 0,5986 m, nên khoảng cách thật nhỏ nhất ít nhất 0,55 m, vẫn trên ngưỡng va chạm 0,5 m.
