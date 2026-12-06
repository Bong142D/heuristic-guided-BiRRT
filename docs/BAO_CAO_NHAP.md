# Bản nháp báo cáo: chương Phương pháp và chương Thí nghiệm (giai đoạn 1)

Bản nháp cho R.3 và R.4 (bảng "Báo cáo", mục 9 của [HUONG_DAN_MULTI_ROBOT.md](HUONG_DAN_MULTI_ROBOT.md)). Viết theo văn báo cáo; số liệu lấy từ [KET_QUA_MULTI_ROBOT.md](KET_QUA_MULTI_ROBOT.md). Số liệu map 2–4 đã điền ngày 05/12/2026; chỗ còn đánh dấu **[CHỜ]** điền sau khi họp GVHD. Đánh số hình, bảng, tài liệu theo HUONG_DAN, mục 11; sẽ đánh lại khi ghép báo cáo.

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

RQ5 (đường ít chồng chéo có cho kế hoạch phối hợp tốt hơn không) thuộc giai đoạn 2. Kết quả (06/12) nằm ở KET_QUA_MULTI_ROBOT.md, mục "RQ5"; chương giai đoạn 2 chưa viết.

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
- Giai đoạn 1 chưa có thời gian, nên trong chương này chưa đo được vùng ngắn hơn có thực sự giảm thời gian chờ không. Giai đoạn 2 đã đo (06/12): thời gian chờ ×0,19, makespan ×0,92 (KET_QUA, mục "RQ5").
