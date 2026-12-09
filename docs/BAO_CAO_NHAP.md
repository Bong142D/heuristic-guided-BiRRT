# Lập đường và phối hợp đa robot dựa trên RRT-FConnect: báo cáo tổng hợp

Bản nháp báo cáo phần đa robot của đồ án, viết lại ngày 09/12/2026. Báo cáo đi từ chỗ reproduce single robot xong (28/10/2026) tới hết giai đoạn 2 (07/12/2026): kiến thức nền, kiến trúc code nền trên nhánh `main`, các quy ước, từng bước của hai giai đoạn, mọi đoạn code đã thêm hoặc sửa, quy trình chạy, kết quả và đánh giá.

**Báo cáo và file Excel.** Báo cáo chứa đủ phương pháp, kết quả chính và kết luận. Mỗi thí nghiệm có hàng nghìn lần chạy, chia theo môi trường, N, loại kịch bản, bản đồ, nên báo cáo chỉ đưa bảng gộp và các lát cắt cần cho lập luận. Toàn bộ thống kê của mọi thí nghiệm nằm trong file Excel [data/KET_QUA_TONG_HOP.xlsx](data/KET_QUA_TONG_HOP.xlsx), tạo bằng [build_results_xlsx.py](../build_results_xlsx.py) từ dữ liệu thô, không gõ tay số nào. Chỗ nào trong báo cáo ghi "Excel: <sheet>" là bảng đầy đủ nằm ở sheet đó.

**Tài liệu liên quan.**
- [HUONG_DAN_MULTI_ROBOT.md](HUONG_DAN_MULTI_ROBOT.md): nhật ký quyết định, nhật ký tiến độ, bảng sửa đổi 7.1, hướng dẫn RViz.
- [KET_QUA_MULTI_ROBOT.md](KET_QUA_MULTI_ROBOT.md): bảng kết quả theo từng đợt chạy.
- [HUONG_DAN_RRT-FConnect.md](HUONG_DAN_RRT-FConnect.md): phần single robot và reproduce.

Số tài liệu tham khảo [n] giữ đúng số ở HUONG_DAN, mục 11. Số hình, bảng sẽ đánh lại khi ghép vào báo cáo chung.

---

## Mục lục

1. Đặt vấn đề và phạm vi
2. Kiến thức nền
3. Kiến trúc code nền (nhánh `main`)
4. Quy ước dùng trong báo cáo
5. Giai đoạn 1: lập đường trên bản đồ tĩnh (phương pháp)
6. Giai đoạn 1: thí nghiệm và kết quả
7. Giai đoạn 2: phối hợp (phương pháp)
8. Giai đoạn 2: thí nghiệm và kết quả
9. Toàn bộ code đã thêm và sửa
10. Quy trình chạy lại từ đầu
11. Kết luận, giới hạn và hướng mở
12. Phụ lục: file Excel
13. Tài liệu tham khảo

---

## 1. Đặt vấn đề và phạm vi

### 1.1. Từ một robot sang nhiều robot

Phần single robot của đồ án đã reproduce RRT-FConnect [6]: một robot dạng điểm, một điểm đầu, một điểm đích, bản đồ chiếm chỗ 2D tĩnh 200 × 200 m. Phần đa robot đặt câu hỏi: khi có N robot có kích thước cùng chạy trên một bản đồ, dùng RRT-FConnect thế nào để mỗi robot có đường đi, và để các robot không đụng nhau.

Bài toán này khó hơn hẳn về lý thuyết:
- dời nhiều vật thể độc lập là PSPACE-hard [2];
- dời nhiều đĩa là NP-hard mạnh [3];
- tối ưu sum of costs hay makespan trên đồ thị đều khó, và hai mục tiêu không tối ưu được cùng lúc [4].

Vì vậy đồ án không tìm lời giải đầy đủ hay tối ưu. Đồ án đi theo hướng **tách bài toán** [7]: lập đường trước, phối hợp sau. Mỗi phần được đo bằng thí nghiệm, và các ca thất bại được phân loại.

### 1.2. Hai giai đoạn

| | Giai đoạn 1: lập đường | Giai đoạn 2: phối hợp | Ngoài phạm vi |
|---|---|---|---|
| Câu hỏi | Mỗi robot đi theo đường nào? | Ai qua chỗ giao nhau trước, ai chờ, chờ bao lâu? | |
| Thời gian, vận tốc | Không có | Có: robot đi với v_max hoặc đứng yên | Gia tốc, động học robot vi sai |
| Môi trường | Bản đồ tĩnh, biết trước | Như giai đoạn 1 | Vật cản động, vật cản mới |
| Robot tránh nhau | Chỉ chỉ ra chỗ có thể đụng (vùng giao nhau) | Thứ tự qua từng vùng, dừng chờ | Lập kế hoạch không gian–thời gian, tránh phản ứng |
| Sự cố khi chạy | Không xét | Robot dừng trễ một lần, để kiểm kế hoạch còn an toàn không | Robot hỏng, lập lại đường khi đang chạy |
| Đầu ra | N đường và danh sách vùng giao nhau | Kế hoạch chạy: mỗi robot đi lúc nào, chờ ở đâu | |
| Kiểm tra | Chương trình hình học riêng | Mô phỏng chuyển động, đo khoảng cách | |

Giai đoạn 2 không đổi đường. Vì vậy chất lượng đường ở giai đoạn 1 (ít chồng chéo, không có vùng chứa điểm đầu, đích) quyết định giai đoạn 2 có lời giải không và kế hoạch nhanh hay chậm.

### 1.3. Câu hỏi nghiên cứu

| # | Câu hỏi | So sánh | Trả lời ở |
|---|---|---|---|
| RQ1 | Với robot có kích thước, RRT-FConnect lập N đường có tốt hơn RRT-Connect không? | M1 / M0 | 6.4 |
| RQ2 | Giữ chỗ điểm đầu, đích được gì và mất gì? | M3 / M1 | 6.4 |
| RQ3 | Cho planner biết đường của robot khác (I1) có giảm chồng chéo không? | M5 / M3 | 6.8 |
| RQ4 | Chồng chéo tăng thế nào theo N và độ rộng khe? Tách hẳn đường mất bao nhiêu? | M4 / M3 | 6.4 |
| RQ5 | Đường ít chồng chéo hơn có cho kế hoạch phối hợp tốt hơn không? | M5 / M3 ở giai đoạn 2 | 8.3 |

Mã M0–M5 ở mục 4.3.

### 1.4. Những gì đồ án làm thêm so với code nền

- Đưa RRT-FConnect từ một robot dạng điểm sang N robot hình đĩa: nới vật cản, giữ chỗ điểm đầu, đích, BFS kiểm tra còn lối (A0, A1).
- Tìm vùng giao nhau giữa mọi cặp đường, có bảo đảm không bỏ sót (A2), và một bộ kiểm tra độc lập không dùng code planner (A3).
- Hai cải tiến cho giai đoạn 1: rút gọn đường (I3) và planner biết đường của robot khác qua cơ chế lấy mẫu có định hướng của chính RRT-FConnect (I1, kèm fallback).
- Giai đoạn 2: đồ thị phụ thuộc trên các vùng, phát hiện và sửa deadlock, lập lịch, tìm kiếm cục bộ trên thứ tự, thực thi theo thứ tự khi robot bị trễ.
- Bộ thí nghiệm 15 môi trường × 5 bản đồ × 200 kịch bản, hơn 70.000 lần chạy cho baseline, cùng các thí nghiệm I3, I1, RQ5 và độ nhạy.

---

## 2. Kiến thức nền

### 2.1. Bản đồ chiếm chỗ và không gian cấu hình

**Bản đồ chiếm chỗ** (occupancy grid) chia mặt phẳng thành ô vuông cạnh `res` (ở đây 0,5 m); mỗi ô có trạng thái trống hoặc chiếm. Dataset của paper lưu bản đồ dạng đám mây điểm `.pcd`, nạp vào lưới 3D gồm vài lớp z; mọi lớp trên sàn giống hệt nhau, nên thực chất là bản đồ 2D.

**Không gian cấu hình** (C-space). Một robot hình đĩa bán kính r tại tâm x không đụng vật cản khi và chỉ khi khoảng cách từ x tới vật cản ít nhất r. Nới mỗi vật cản thêm r (tổng Minkowski với đĩa bán kính r), bài toán trở thành tìm đường cho **một điểm** trên bản đồ đã nới. Đây là lý do planner điểm của paper dùng được cho robot có kích thước mà không phải sửa thuật toán.

Trên lưới, cách nới phải thận trọng. Nếu chỉ đánh dấu ô có **tâm** cách vật cản dưới r, một điểm ở mép ô trống vẫn có thể cách vật cản dưới r. Đồ án dùng cách chặt hơn: ô bị chặn khi **hình vuông** của ô cách hình vuông của một ô vật cản dưới r. Khi đó mọi điểm trong ô trống đều đủ xa vật cản, không cần cộng bù sai số lưới (mục 5.4).

### 2.2. RRT, RRT hai cây và RRT-Connect

**RRT** (Rapidly-exploring Random Tree) mọc một cây từ điểm đầu. Mỗi vòng lặp:
1. lấy mẫu ngẫu nhiên `x_rand`;
2. tìm nút gần nhất `x_near` trong cây;
3. "steer": đi từ `x_near` về phía `x_rand` một bước ε, được `x_new`;
4. nếu đoạn `x_near → x_new` không đụng vật cản thì thêm `x_new` vào cây.

RRT đầy đủ theo xác suất: nếu có lời giải, xác suất tìm thấy tiến tới 1 khi số vòng lặp tăng. Nó không tự biết bài toán vô nghiệm; gặp bài vô nghiệm, nó chạy tới hết giới hạn. Đây là lý do đồ án chạy BFS trên lưới trước khi gọi planner (mục 5.5).

**RRT hai cây** mọc một cây từ điểm đầu và một cây từ điểm đích, đổi vai hai cây sau mỗi vòng. **RRT-Connect** [40] thêm bước CONNECT: sau khi cây A có `x_new`, cây B đi thẳng về phía `x_new` từng bước ε cho tới khi tới nơi hoặc gặp vật cản. Khi tới nơi, hai cây nối nhau và đường là nhánh của cây A nối với nhánh của cây B.

**Cây kd** lưu các nút để tìm nút gần nhất và k nút gần nhất nhanh. Code dùng thư viện `kdtree` C có sẵn trong package `path_finder`.

### 2.3. RRT-FConnect

RRT-FConnect [6] là RRT-Connect cộng ba cơ chế định hướng việc lấy mẫu. Ký hiệu S, G là điểm đầu, đích; `s_i` là một nút của cây đầu, `g_i` là một nút của cây đích.

**Cặp dẫn đường và heuristic h.** Với mỗi nút mới, planner tìm k nút gần nhất của cây kia và tính cho từng cặp:

```
h(s_i, g_i) = α·d(s_i, g_i) + β·d(s_i, G) + γ·d(g_i, S)            (1)
```

Cặp có h nhỏ nhất là **cặp dẫn đường**: hai nút ở hai cây gần nhau nhất, có tính tới hướng về đích. Các cặp được giữ trong một bể có giới hạn (`BoundedPairPool`, 100 cặp).

**Xác suất dùng heuristic.** Mỗi vòng lặp, planner chọn mở rộng có định hướng với xác suất

```
p_bias = p1 · (1 − exp(−u_p · (h_SG − h_guide) / h_SG))            (2)
```

với `h_SG` là h của cặp (S, G) và `h_guide` là h của cặp dẫn đường. Khi hai cây còn xa nhau (`h_guide` gần `h_SG`), `p_bias` gần 0 và planner chủ yếu lấy mẫu đều. Khi hai cây đã tiến lại gần, `p_bias` tăng tới `p1`.

**Tia LEA (lấy mẫu theo sector).** Ở chế độ có định hướng, từ nút `s_i` của cặp dẫn đường, bắn `n_rays` tia đều quanh 360°. Mỗi tia đi từng bước `ray_step` tới khi gặp vật cản hoặc đạt `R_max`; độ dài tia `r_i` đo độ thoáng theo hướng đó. Trọng số sector i là

```
w_i = r_i^WG · cos(θ_i / 2)                                       (3)
```

với θ_i là góc giữa hướng sector và hướng `s_i → g_i`. Chọn một sector theo trọng số, rồi lấy mẫu đều theo diện tích trong hình quạt bán kính `r_i` (bán kính `r = √U · r_i`). Sector thoáng và hướng về cây kia được chọn nhiều hơn.

**APF (steer có trường thế).** Điểm mới không đi thẳng về `x_rand` mà được kéo thêm về phía cây kia:

```
q = x_near + ε·v_rand + φ·v_target,   φ = ε · sigmoid(5 · d_target / maxDist)       (4)
```

Nếu q nằm trong vật cản, cộng thêm một bước `η·T_v` theo hướng vuông góc với `q − x_near`, chọn phía gần hướng tới cây kia hơn, với `η = ε · sigmoid(5 · d_obs / (2ε))`. Mục đích là trượt dọc vật cản thay vì dừng.

**Chế độ khám phá.** Nếu h tốt nhất không giảm sau `explore_trigger` = 20 vòng, planner chuyển sang khám phá trong `explore_len` = 50 vòng: lấy mẫu đều, APF với đích là chính nút gần nhất (tức φ = 0). Cơ chế này giúp thoát khỏi cặp dẫn đường bị kẹt sau vật cản.

Các cơ chế trên, cùng mọi kiểm tra va chạm, **chỉ hỏi bản đồ qua hai hàm** `isStateValid(x)` và `isSegmentValid(a, b)`. Tính chất này quan trọng cho phần đa robot: mọi thay đổi trên bản đồ (nới vật cản, chặn ô) planner tự "thấy" mà không phải sửa thuật toán.

### 2.4. Đa robot: các hướng tiếp cận

**MAPF** (Multi-Agent Path Finding) [1] là bài toán tìm đường cho nhiều tác tử trên đồ thị sao cho không xung đột. Hai mục tiêu thường dùng:
- **sum of costs**: tổng thời gian tới đích của mọi robot;
- **makespan**: thời điểm robot cuối cùng tới đích.

Ba họ phương pháp chính:
- **Tập trung, ghép không gian** (dRRT [31], dRRT* [32], M* [33]): coi N robot là một robot trong không gian N lần chiều. Đầy đủ nhưng bùng nổ theo N.
- **Tìm kiếm có xung đột** (CBS [35] và biến thể [36]): tìm riêng rồi sửa xung đột bằng cách thêm ràng buộc. Tối ưu trên đồ thị, khó đưa sang không gian liên tục với planner lấy mẫu.
- **Tách** (decoupled): lập đường cho từng robot, rồi phối hợp. Không đầy đủ, nhưng mở rộng tốt và dùng lại được planner một robot.

Đồ án chọn hướng tách, vì mục tiêu là dùng lại RRT-FConnect.

### 2.5. Tách đường và vận tốc, vùng tới hạn, đồ thị phụ thuộc

**Tách đường–vận tốc** [7]: đường hình học cố định; mỗi robot chỉ còn chọn vị trí `s(t)` dọc đường theo thời gian. Phối hợp N robot trên N đường cố định là tìm N hàm `s_i(t)` không va chạm. Cách này chỉ **đầy đủ so với các đường đã chọn** [9]: nếu hai robot có đích nằm cùng một chỗ hẹp, không có cách chạy nào thoả.

**Vùng tới hạn** [12]: đoạn trên hai đường mà nếu hai robot cùng ở đó thì có thể va chạm. Phối hợp quy về chọn **thứ tự** qua từng vùng: robot nào đi trước, robot nào chờ. Pecora và cộng sự [12] dùng đúng khung này cho robot thật.

**Đồ thị phụ thuộc hành động** (Action Dependency Graph, ADG) [13]: nút là các sự kiện (robot vào hay ra một chỗ), cạnh là "sự kiện này phải xảy ra trước sự kiện kia". Robot thực thi theo đồ thị chứ không theo giờ cố định, nên nếu một robot chậm, các robot phụ thuộc chờ lâu hơn chứ không va chạm [13][16]. Đây là cơ sở của cách thực thi ở giai đoạn 2.

**Deadlock và sắp xếp tô-pô.** Nếu đồ thị phụ thuộc có chu trình, mỗi robot trong chu trình đều chờ robot khác trong chu trình, không ai đi được: đó là deadlock. Sắp xếp tô-pô (thuật toán Kahn: lặp lại việc lấy ra nút không còn cạnh vào) xếp được mọi nút khi và chỉ khi đồ thị không có chu trình; các nút còn lại sau khi Kahn dừng chứa chu trình.

**Thứ tự ưu tiên** [18][19][20]: cho mỗi robot một mức ưu tiên; robot ưu tiên thấp tránh mọi robot ưu tiên cao. Với thứ tự ưu tiên toàn cục, đồ thị phụ thuộc không có chu trình (chứng minh ở mục 7.5). RPP [20] thêm điều kiện "hạ tầng hợp lệ": điểm đầu, đích của mỗi robot không chắn đường của robot khác. Đồ án mượn ý này cho bước giữ chỗ (A1).

### 2.6. Đường tách nhau và định tuyến dây

Mức nghiêm ngặt nhất là đòi mọi đường **tách hẳn** nhau: cách nhau ít nhất D ở mọi nơi. Khi đó không cần giai đoạn 2. Bài toán này giống định tuyến dây trên mạch in:
- tìm k đường rời nhau là NP-complete kể cả trên đồ thị phẳng [43];
- tìm K đường dày không cắt nhau là NP-hard khi số lỗ không cố định [41];
- cách làm lần lượt (nối từng dây, dây đã nối thành vật cản) có thể không có thứ tự nào thành công [44].

Baseline M4 là cách làm lần lượt này. Một ý khác từ định tuyến là **phạt tài nguyên dùng chung** (PathFinder [46], Nair [45]): cho phép các dây đi chung nhưng tăng chi phí chỗ đã có dây. I1 dùng ý này, nhưng đưa phạt vào cơ chế lấy mẫu vì RRT-FConnect không tối ưu chi phí (mục 5.10).

### 2.7. Thống kê dùng trong báo cáo

- **So sánh ghép cặp.** Hai phương pháp chạy trên cùng kịch bản, cùng seed. So chúng chỉ trên các kịch bản mà cả hai cùng thành công, để không so một phương pháp giải được bài khó với một phương pháp chỉ giải bài dễ.
- **Tỉ số tổng.** Tỉ số của A so với B là `Σ A / Σ B` trên các cặp, không phải trung bình các tỉ số. Tỉ số tổng ổn định khi có cặp giá trị nhỏ (ví dụ số vùng bằng 0 hoặc 1).
- **CI 95% bootstrap theo kịch bản.** Lấy mẫu có hoàn lại các cặp kịch bản 2.000 lần, tính lại tỉ số tổng mỗi lần, lấy phân vị 2,5% và 97,5%. Đơn vị lấy mẫu lại là kịch bản, vì đó là nguồn biến thiên chính (mỗi kịch bản chạy một lần).
- **Trung vị** cho các chỉ số lệch phải (thời gian lập).

---

## 3. Kiến trúc code nền (nhánh `main`)

Nhánh `main` là code GVHD đưa (tag `code-goc`) cộng các sửa để reproduce (HUONG_DAN_RRT-FConnect, mục 6). Phần đa robot xây trên đó, ở nhánh `multi-path-planning`.

### 3.1. Các package

| Package | Vai trò |
|---|---|
| `occ_grid` | Bản đồ chiếm chỗ `OccMap`: nạp `.pcd`, trả `isStateValid`, `isSegmentValid`, kích thước, gốc toạ độ |
| `path_finder` | Các planner (`brrt.h` RRT-Connect, `SOF_brrt_simple_case3.h` RRT-FConnect, vài biến thể), `sampler.h`, `kdtree`, `testcase.h` (đọc tham số JSON), chương trình chạy `test_planner` |
| `map_gen` | Sinh bản đồ ngẫu nhiên (dataset 200 × 200 m) |
| `rviz_plugins`, `self_msgs_and_srvs` | Hiển thị, message ROS |

### 3.2. Luồng chạy single robot

```
test_planners.launch
  └─ test_planner (test_planner.cpp)
       ├─ đọc tham số JSON (testcase.h, BRRTInput), ví dụ paper_table1_final.json
       ├─ nạp bản đồ .pcd vào OccMap
       ├─ với mỗi cặp (S, G) của bộ test:
       │     planner.plan(S, G) → brrt_optimize(S, G)
       │     ghi thời gian, số vòng lặp, số nút, độ dài đường
       └─ ghi JSON kết quả
```

`plan(s, g)` khởi tạo hai nút gốc rồi gọi vòng lặp chính `brrt_optimize`. `getPath()` trả đường gấp khúc kết quả.

### 3.3. Vòng lặp chính của RRT-FConnect (`brrt_optimize`)

Mã giả theo đúng code ([SOF_brrt_simple_case3.h](../src/path_finder/include/path_finder/SOF_brrt_simple_case3.h), dòng 678–980):

```
khởi tạo hai cây kd: A chứa S, B chứa G; đưa cặp (S, G) vào bể; h_SG = h(S, G)
for vòng = 0 .. max_iteration:
    [nhánh đa robot] cứ 64 vòng xem đồng hồ, quá time_limit thì dừng
    nếu đang khám phá:                                    # chế độ 1
        x_rand ← mẫu đều; x_near ← gần nhất trong A
        x_new ← heuristicSteer(x_near, x_rand, đích = x_near)
        x_nearB ← gần nhất trong B
    ngược lại:
        (s_i, g_i) ← cặp dẫn đường của (A, B) trong bể
        cập nhật h tốt nhất; nếu 20 vòng không giảm → khám phá 50 vòng, đổi cây, tiếp
        p_bias ← công thức (2)
        nếu rand < p_bias:                                # chế độ 2: có định hướng
            bắn tia từ s_i, trọng số (3), chọn sector, lấy mẫu trong sector
            x_new ← heuristicSteer(s_i, x_rand, đích = g_i);  x_nearB ← g_i
        ngược lại:                                        # chế độ 3: đều
            x_rand ← mẫu đều; x_near ← gần nhất trong A
            x_new ← vanillaSteer(x_near, x_rand);  x_nearB ← gần nhất trong B
    nếu x_new hoặc đoạn x_near → x_new không hợp lệ: đổi cây, tiếp
    thêm x_new vào A; cập nhật bể với k = 30 nút gần nhất của B
    greedySteer từ x_nearB về x_new (CONNECT), thêm các nút trung gian vào B
    nếu nối được: dựng đường (fillPath), dừng
    ngược lại: đổi vai A và B
```

Planner dừng khi nối được, khi hết `max_iteration` (100.000), khi hết số nút (200.000), hoặc (chỉ ở nhánh đa robot) khi hết giới hạn thời gian.

### 3.4. Cấu hình dùng trong toàn bộ phần đa robot

[paper_table1_final.json](../src/path_finder/config/paper_table1_final.json), cấu hình đã reproduce bảng 1 của paper:

| Khoá | Giá trị | Nghĩa |
|---|---|---|
| `epsilon` | 0,5 | Bước mở rộng ε (m) |
| `p1`, `u_p` | 0,8; 1 | Tham số của p_bias, công thức (2) |
| `alpha`, `beta`, `gamma` | 1; 0,2; 0,2 | Hệ số của h, công thức (1) |
| `n_rays`, `weight_grade`, `ray_step_size`, `r_max` | 8; 1; 0,5; 5 | Tia LEA, công thức (3) |
| `exploration` | true | Chế độ khám phá (20 / 50 vòng) |
| `knn_exact`, `pool_size` | true; 100 | k = 30 nút gần nhất tìm chính xác; bể 100 cặp |
| `reject_invalid_sample`, `apf_always` | false; true | Không bỏ mẫu rơi vào vật cản; luôn dùng APF kể cả khi mẫu gần |

Các chỗ code lệch với paper và cờ tương ứng: HUONG_DAN_RRT-FConnect, mục 5.

### 3.5. Những điểm của code nền phải biết khi mở rộng

1. **Mọi truy vấn bản đồ đi qua `isStateValid` và `isSegmentValid`.** Vì vậy phần đa robot chỉ cần sửa mảng chiếm chỗ (`occupancy_buffer_`) là planner tự tính tới.
2. **`isSegmentValid` sai trên đoạn dài.** Raycaster trong `raycast.cpp` (dòng 281) đi theo hiệu chỉ số ô chứ không theo hướng của đoạn. Với bước ε = 0,5 m của planner thì không sao; với đoạn dài hàng chục mét (khi rút gọn đường) thì có thể bỏ sót ô chiếm. Đồ án viết hàm duyệt ô riêng (`segmentFreeXY`, mục 5.9).
3. **Trục z không cố định.** Mẫu ở chế độ đều lấy cả z, nên đỉnh của đường có thể ở các lớp z khác nhau. Các lớp trên sàn giống hệt nhau, nên mọi thao tác chặn ô làm trên mọi lớp z, và mọi khoảng cách, độ dài của phần đa robot đo trên XY.
4. **Code nền không có seed, không giới hạn thời gian, và rò bộ nhớ.** `search_time_` được đọc từ JSON nhưng vòng lặp không dùng; cây kd không được giải phóng sau mỗi lần `plan`. Chạy hàng nghìn lần gọi trong một tiến trình thì cần sửa cả ba (mục 9.1).

---

## 4. Quy ước dùng trong báo cáo

### 4.1. Đơn vị, toạ độ, robot

- Độ dài tính bằng mét, đo trên mặt phẳng XY. Thời gian lập tính bằng giây, đo bằng đồng hồ đơn điệu (`ros::SteadyTime`, `std::chrono::steady_clock`), vì đồng hồ thường của WSL từng nhảy khi đồng bộ giờ.
- Bản đồ 200 × 200 m, gốc ở giữa (x, y từ −100 tới 100 m), ô 0,5 m.
- Robot là đĩa bán kính **r = 0,25 m**; lề an toàn **m = 0,1 m**; **D = 2r + m = 0,6 m**. Vật cản được nới D/2 = 0,3 m, nên tâm robot cách vật cản ít nhất 0,3 m (robot cách vật cản ít nhất 0,05 m).
- Giai đoạn 2: mọi robot cùng **v_max = 1 m/s**, nên giây và mét đi được bằng nhau về số. Va chạm là khi hai tâm robot gần nhau dưới **2r = 0,5 m**.

### 4.2. Môi trường, bản đồ, kịch bản

**Môi trường** (`env`): 15 môi trường, mỗi môi trường 5 bản đồ (`map_0` … `map_4`).

| Nhóm | Môi trường | Ghi chú |
|---|---|---|
| blobs (vật cản tròn rải rác) | blobs_10, blobs_20, blobs_40 | Số là mật độ vật cản (%) |
| narrow (hành lang hẹp dài) | narrow_10, narrow_20 | |
| flappy (các bức tường có khe) | flappy_10, flappy_20, flappy_10_gap2, flappy_10_gap4, flappy_10_gap6 | `_gapW`: khe rộng W m thay vì 20 m |
| rooms (phòng có cửa) | rooms_10, rooms_20, rooms_10_gap2, rooms_10_gap4, rooms_10_gap6 | `_gapW`: cửa rộng W m |

Ba môi trường 40% còn lại của dataset (narrow_40, flappy_40, rooms_40) bị loại vì nới vật cản làm chúng vỡ thành mảnh (mục 5.3).

**Vai trò của từng bản đồ.** `map_1` dùng để chọn tham số I1, nên không dùng để đánh giá RQ3 và RQ5. Các thí nghiệm đánh giá dùng `map_0`, rồi lặp lại trên `map_2`, `map_3`, `map_4`.

**Loại kịch bản** (`kind`):

| Loại | Cách sinh | Để đo |
|---|---|---|
| `random_50`, `random_150` | Điểm đầu, đích ngẫu nhiên, cách nhau ít nhất 50 hoặc 150 m | Trường hợp tổng quát |
| `parallel` | Điểm đầu ở dải dưới (y từ −95 tới −75 m), đích ở dải trên (75 tới 95 m), cùng thứ tự trái phải | Dòng cùng chiều, sức chứa khe |
| `crossing` | Như `parallel`, đích xếp ngược thứ tự | Đường buộc cắt nhau |
| `swap` | Như `parallel`, xen kẽ robot đi ngược chiều | Vùng đối đầu, khó nhất cho giai đoạn 2 |

**Số robot** N = 2, 4, 8, 16. **Số kịch bản** (`scenario`) trên mỗi bản đồ là 0–199, đánh theo khối:

| Loại | N = 2 | N = 4 | N = 8 | N = 16 |
|---|---|---|---|---|
| random_50 | 0–9 | 10–19 | 20–29 | 30–39 |
| random_150 | 40–49 | 50–59 | 60–69 | 70–79 |
| parallel | 80–89 | 90–99 | 100–109 | 110–119 |
| crossing | 120–129 | 130–139 | 140–149 | 150–159 |
| swap | 160–169 | 170–179 | 180–189 | 190–199 |

Tổng 15 × 5 × 200 = 15.000 kịch bản, trừ 240 không sinh được ở hai bản đồ bị bít (`flappy_10_gap2/map_1`, `flappy_10_gap4/map_4` chỉ có hai loại ngẫu nhiên), còn **14.760**.

`trial` là số lần chạy lặp của một kịch bản. Mọi thí nghiệm dùng 1 lần (`trial` = 0).

### 4.3. Mã phương pháp

Tên trong dữ liệu có dạng `<planner>+<chế độ>`.

| Mã | Tên trong dữ liệu | Cách làm |
|---|---|---|
| M0 | `connect+independent` | RRT-Connect, mỗi robot tự lập, không biết robot khác |
| M1 | `fconnect+independent` | Như M0, dùng RRT-FConnect |
| M2 | `connect+reserve` | M0 + giữ chỗ điểm đầu, đích của robot khác |
| M3 | `fconnect+reserve` | M1 + giữ chỗ. **Phương pháp chuẩn** |
| M4 | `fconnect+separated` | Tách hẳn: đường đã lập thành vật cản cho robot sau |
| M5 | `fconnect+aware` | M3 + I1: planner biết đường của robot đã lập (kèm `soft_fallback` từ 30/11) |
| +I3 | cờ `--shortcut` | Hậu tố: có rút gọn đường. "M7" trong HUONG_DAN là M3 + I3 |

Mã cải tiến:
- **I1**: planner biết đường của robot khác (trường mềm);
- **I2**: bỏ ngày 04/12 (bản đồ có tường, ngoài trọng tâm);
- **I3**: rút gọn đường.

### 4.4. Mã thí nghiệm

| Mã | Giai đoạn | Thí nghiệm | Mục |
|---|---|---|---|
| E1 | 1 | Thăm dò, map_0, 20 kịch bản/bản đồ, M0–M4 | 6.3 |
| E2 | 1 | Baseline 75 bản đồ, M0–M4 | 6.4 |
| E3 | 1 | I3 trên map_0, M0–M3 | 6.6 |
| E4, E5 | 1 | Quét tham số I1 trên map_1, vòng 1 và vòng 2 | 6.7 |
| E6 | 1 | RQ3 không fallback, map_0 | 6.8 |
| E7, E8 | 1 | Fallback và `soft_time_limit` trên map_1 | 6.8 |
| E9 | 1 | RQ3 chính: M3 và M5 + fallback, map 0, 2, 3, 4 | 6.8 |
| E10 | 2 | RQ5 trên đường của E9, mức trễ chính | 8.2–8.5 |
| E11–E13 | 2 | Ba mức trễ khác | 8.5 |
| E14, E15 | 2 | Tìm kiếm cục bộ, giới hạn 300 và 1000 | 8.6 |

### 4.5. Seed

- Seed của robot k trong kịch bản `sc`, lần chạy `tr`, lần thử `a`:
  `seed = 1 + 1000003·sc + 10007·tr + 101·k + 7·a`.
  Seed giống nhau cho mọi phương pháp, nên các phương pháp dùng cùng dãy số ngẫu nhiên ở chỗ bản đồ của chúng giống nhau.
- `a` là số lần thử: M4 tăng `a` mỗi lần đổi thứ tự; `soft_fallback` dùng `a = 1`.
- Trong RRT-FConnect, bộ sinh `mt19937` lấy `seed + số lần gọi plan`.
- Giai đoạn 2: `default_rng(1 + 7919·sc + 104729·tr)` cho bước sửa deadlock và cho các lần dừng trễ.

### 4.6. Thành công và các loại thất bại (giai đoạn 1)

Một lần chạy (kịch bản × phương pháp) **thành công** khi mọi robot có đường trong giới hạn **5 s mỗi lần gọi planner** và **60 s cho cả N robot**, và kết quả qua kiểm tra độc lập (A3).

| `fail_class` | Điều kiện | Nghĩa |
|---|---|---|
| `planner_limit` | BFS xác nhận có lối nhưng planner hết 5 s | Lỗi của planner; đây là chỗ so các planner |
| `time_total` | Tổng thời gian lập của các robot vượt 60 s | Hay gặp ở M5 + fallback (lập hai lần) |
| `blocked` | Chỉ M4: đường đã lập chặn hết lối và đã hết số lần đổi thứ tự | Lỗi của cách tách hẳn; chưa chắc bài vô nghiệm |
| `no_path` | BFS không nối được điểm đầu với đích trên bản đồ đã nới | Kịch bản sai; không xảy ra vì đã kiểm khi sinh |

### 4.7. Chỉ số

**Giai đoạn 1** (trường trong JSON kết quả):

| Trường | Nghĩa |
|---|---|
| `search_time` | Tổng thời gian planner của N robot (s), kể cả lần lập lại |
| `map_time`, `zone_time`, `shortcut_time` | Thời gian chặn ô và BFS; tìm vùng; rút gọn (s) |
| `iterations`, `nodes` | Tổng số vòng lặp, số nút của mọi lần gọi |
| `total_length`, `max_length` | Tổng độ dài N đường; đường dài nhất (m) |
| `turn_total`, `turn_max` | Tổng góc quay (rad) |
| `n_zones` | Số vùng giao nhau |
| `conflict_pairs` | Số cặp robot có ít nhất một vùng |
| `zone_length` | Tổng độ dài vùng; mỗi vùng tính trung bình độ dài trên hai đường (m) |
| `overlap_fraction` | Phần tổng độ dài đường nằm trong ít nhất một vùng |
| `head_on_zones`, `same_dir_zones` | Vùng đối đầu, cùng chiều (chỉ xét vùng dài ≥ 5D) |
| `endpoint_zones` | Vùng chứa điểm đầu hoặc đích của một trong hai robot |
| `reserve_dropped` | Số robot phải bỏ giữ chỗ vì giữ chỗ chặn hết lối của nó |
| `soft_fallbacks` | Số robot phải lập lại không có trường mềm (M5) |
| `*_raw` | Cùng chỉ số trên đường trước khi rút gọn (chỉ khi có I3) |

Trong báo cáo, "độ dài vùng" là `zone_length`, "tỉ lệ chồng chéo" là `overlap_fraction`.

**Giai đoạn 2:**

| Trường | Nghĩa |
|---|---|
| `planned` | Có kế hoạch không deadlock |
| `deadlock`, `cycle_zones` | Thứ tự mặc định tạo chu trình; số vùng trong chu trình tìm được |
| `repair` | `flip` (gỡ bằng đổi thứ tự) hoặc `priority` (thứ tự ưu tiên chung) |
| `makespan`, `sum_of_costs` | Thời điểm robot cuối tới đích; tổng thời điểm tới đích (s) |
| `makespan_free`, `sum_free` | Như trên khi không ai phải chờ (độ dài / v_max) |
| `total_wait` | `sum_of_costs − sum_free` |
| `min_sep` | Khoảng cách nhỏ nhất giữa hai tâm robot khi chạy theo kế hoạch (m) |
| `order_*`, `time_*` | Kết quả khi robot bị trễ, chạy theo thứ tự hoặc theo giờ cố định |
| `min_sep_uncoordinated` | Khoảng cách nhỏ nhất khi mọi robot xuất phát cùng lúc và không chờ |

### 4.8. Tên cấu hình I1

Tên `c<C>_p<P>_r<R>` nghĩa là `soft_cost` = C, `soft_push` = P, `soft_radius` = R (m). Ví dụ cấu hình chọn được **c10_p2_r0.6**. Hậu tố `_short_first`, `_long_first` là thứ tự lập. `base` là M3 cùng kịch bản, làm mốc so.

---

## 5. Giai đoạn 1: lập đường trên bản đồ tĩnh (phương pháp)

### 5.1. Phát biểu bài toán

Cho bản đồ chiếm chỗ 2D tĩnh và N robot hình đĩa bán kính r; robot i có điểm đầu `s_i`, đích `g_i`. Với lề m, đặt D = 2r + m.

Cần tìm:
- cho mỗi robot, một đường gấp khúc `P_i` nối `s_i` với `g_i`, cách vật cản ít nhất D/2;
- mọi **vùng giao nhau**: mỗi vùng là một đoạn liên tiếp mà hai đường cách nhau dưới D, ghi bằng khoảng độ dài cung `[vào, ra]` trên cả hai đường.

Các đường được phép đi gần hoặc cắt nhau; giai đoạn 2 xếp thứ tự qua từng vùng. Vì giai đoạn 2 không đổi đường, mục tiêu của giai đoạn 1 gồm:
- lập nhanh, đường ngắn;
- **ít chồng chéo** (vùng ngắn, ít vùng đối đầu);
- **không có vùng chứa điểm đầu, đích**: một vùng chứa đích của cả hai robot làm giai đoạn 2 vô nghiệm, vì robot tới trước đứng đó chắn robot kia mãi.

Giai đoạn 1 đứng một mình không bảo đảm robot không va chạm, trừ khi không có vùng nào (khi đó tâm hai robot luôn cách nhau ít nhất D, với mọi vận tốc).

### 5.2. Luồng chương trình

```
generate_dataset.py --gap-width W        (bước 0) sinh bản đồ khe hẹp flappy/rooms_10_gapW
        │  dataset_maps_200x200/<env>/map_K.pcd
        ▼
generate_multi_scenarios.py              (bước 1) sinh kịch bản, kiểm tra có lời giải (BFS, có giữ chỗ)
        │  scenarios/<env>/map_K.json
        ▼
run_multi_experiments.py                 mỗi bản đồ một lần roslaunch multi_robot.launch;
        │                                bỏ qua bản đồ đã xong; --canary đo tốc độ máy trước/sau
        ▼
multi_robot_node (C++)                   một lần cho mỗi bản đồ:
        │   A0  nới vật cản D/2, lưu bản gốc
        │   với mỗi kịch bản, mỗi phương pháp (xen kẽ), mỗi robot:
        │   A1  khôi phục bản đồ → chặn ô theo phương pháp → BFS → planner (seed, 5 s)
        │       [I3 rút gọn]  [I1 thêm đường vào trường mềm]
        │   A2  tìm vùng giữa mọi cặp đường, tóm tắt
        │  results/<env>/map_K_result.json
        ▼
check_multi_paths.py                     A3: kiểm tra độc lập trên bản đồ gốc
        ▼
report_multi_results.py, analyze_shortcut.py, analyze_aware*.py      bảng, CI, hình
```

### 5.3. Bước 0: chọn môi trường và sinh bản đồ khe hẹp

**Bán kính robot và môi trường dùng được.** Nới vật cản D/2 trên lưới 0,5 m làm nhiều bản đồ vỡ thành mảnh. Đo trên cả 5 bản đồ mỗi môi trường ("vùng lớn nhất" là phần ô trống thuộc vùng liên thông lớn nhất):

| Môi trường | Ô trống, chưa nới | r = 0,5 m: ô trống / vùng lớn nhất | r = 0,25 m: ô trống / vùng lớn nhất |
|---|---|---|---|
| blobs_40 | 68% | 29% / **12%** | 44% / 91% |
| narrow_20 | 29% | 13% / **16%** | 20% / 96% |
| narrow_40 | 22% | 4% / **4%** | 10% / **7%** |
| flappy_40 | 61% | 15% / **2%** | 32% / **6%** |
| rooms_40 | 61% | 13% / **2%** | 30% / **7%** |

(Bảng đủ 12 môi trường: HUONG_DAN, mục 3.3.) Vì vậy đồ án chọn r = 0,25 m và bỏ ba môi trường 40% trừ blobs_40.

**Sức chứa khe.** Số đường song song tối đa qua một khe rộng w, với D = 0,6 m, trên lưới 0,5 m:

| Khe w (m) | 2 | 4 | 6 | 10 | 20 |
|---|---|---|---|---|---|
| Liên tục `⌊w/D⌋` | 3 | 6 | 10 | 16 | 33 |
| Trên lưới 0,5 m | 1 | 3 | 5 | 9 | 19 |

Khe 20 m của dataset gốc cho tới 19 đường song song, hiếm khi buộc chồng chéo, nên đồ án thêm khe 2, 4, 6 m. `generate_dataset.py` và `dataset_map_generator.py` có thêm tham số `--gap-width` (mặc định 20 như cũ). Biến thể khe chỉ làm cho flappy và rooms: ở narrow, hành lang dài 140 m bị vật cản ngẫu nhiên bít ở 13/15 bản đồ thử.

### 5.4. Bước 1: sinh kịch bản

[generate_multi_scenarios.py](../generate_multi_scenarios.py), với mỗi (bản đồ, loại, N), sinh 10 kịch bản. Mỗi kịch bản được kiểm ngay khi sinh:
1. mọi điểm đầu, đích nằm trong ô trống của bản đồ đã nới;
2. điểm của hai robot khác nhau cách nhau ít nhất `D + √2·res` (khoảng 1,3 m), để ô chứa điểm này không bị đĩa giữ chỗ của robot kia chặn;
3. mỗi robot nối được điểm đầu với đích khi đã chặn đĩa giữ chỗ của mọi robot khác (BFS 4 hướng).

Kịch bản không đạt thì sinh lại, tối đa 30 lần. Điều kiện 3 là "hạ tầng hợp lệ" của RPP [20]. BFS phải đi **4 hướng**: hai ô chỉ chạm góc không cho robot đi qua. Lần thử đầu dùng 8 hướng và đã sinh ra kịch bản vô nghiệm trên blobs_40 (RRT-Connect chạy hết 100.000 vòng mà cây không mọc được nút nào).

### 5.5. A0 và A1: nới vật cản, giữ chỗ, BFS, gọi planner

Các hàm mới trong `OccMap` ([occ_map.cpp](../src/occ_grid/src/occ_map.cpp)). Tất cả chỉ ghi vào `occupancy_buffer_`, nên `isStateValid` giữ nguyên và planner tự thấy phần bị chặn.

| Hàm | Làm gì |
|---|---|
| `inflateXY(D/2)` | A0: chặn mọi ô có hình vuông cách hình vuông của một ô vật cản dưới D/2 (khuôn khoảng cách giữa hai ô vuông), trên mọi lớp z |
| `saveBase`, `restoreBase` | Lưu bản đồ đã nới; khôi phục trước mỗi lần gọi planner |
| `blockDisc(p, D)` | Chặn ô có hình vuông cách điểm p dưới D (giữ chỗ) |
| `blockPath(P, D)` | Chặn ô có hình vuông cách đường P dưới D (M4). Khoảng cách đoạn–ô vuông tính chính xác: cắt đoạn với ô bằng Liang–Barsky, rồi xét đầu mút và góc ô |
| `connectedXY(s, g)` | BFS 4 hướng trên lưới XY |

**Vì sao giữ chỗ bán kính D.** Robot k đứng tại đích `g_k` mãi sau khi tới. Robot j đi qua cách `g_k` dưới D là có thể đụng. Chặn đĩa bán kính D quanh điểm đầu và đích của mọi robot khác loại hẳn các vùng chứa điểm đầu, đích, loại dễ gây bế tắc nhất ở giai đoạn 2.

**Gọi planner.** Hàm `callPlanner` trong [multi_robot_node.cpp](../src/path_finder/src/multi_robot_node.cpp):
1. đặt seed (mục 4.5);
2. gọi `plan(s, g)` với giới hạn 5 s;
3. lấy đường, thời gian, số vòng lặp, số nút.

Planner chạy trên bản đồ đã chặn, rồi bản đồ được khôi phục cho robot sau.

### 5.6. Các phương pháp trong `runOne`

Hàm `runOne(kịch bản, phương pháp, trial)` của `multi_robot_node.cpp`:

```
order ← [0, 1, ..., N−1]
nếu separated (M4):
    order ← sắp theo khoảng cách thẳng s–g tăng dần          # đường ngắn chặn ít bản đồ hơn
    lặp tối đa N + 1 lần:
        placed ← ∅
        với k theo order:
            restoreBase; chặn đĩa D quanh điểm đầu, đích của robot khác; blockPath(mọi đường trong placed, D)
            nếu BFS không nối được s_k, g_k: fail = blocked; dừng
            lập đường (seed lần thử = số lần lặp − 1); nếu thất bại: fail = planner_limit; dừng
            thêm đường vào placed
        nếu không thất bại hoặc quá 60 s: dừng
        đưa robot thất bại lên đầu order
ngược lại (independent, reserve, aware):
    nếu aware: xoá trường mềm; order theo --order (index / short_first / long_first)
    với k theo order:
        nếu tổng thời gian > 60 s: fail = time_total; dừng
        restoreBase
        nếu reserve hoặc aware: chặn đĩa D quanh điểm đầu, đích của robot khác;
                               nếu BFS không nối được thì bỏ giữ chỗ cho robot k (reserve_dropped += 1)
        nếu BFS không nối được: fail = no_path; tiếp
        c ← plan(k)                                   # aware: có trường mềm
        nếu c thất bại, aware, soft_fallback bật, còn thời gian:
            c ← plan(k, không trường mềm, seed lần thử 1); cộng thời gian và vòng lặp của cả hai lần
        nếu c thất bại: fail = planner_limit
        ngược lại nếu aware: thêm đường của k vào trường mềm
restoreBase
nếu thành công: tìm vùng (A2), tóm tắt; ghi JSON
```

Trong `plan()`, nếu bật `shortcut` thì rút gọn ngay sau planner, trên đúng bản đồ của robot đó (mục 5.9).

**Chạy xen kẽ.** Với mỗi kịch bản, node chạy lần lượt mọi phương pháp được chọn rồi mới sang kịch bản sau. Khi tốc độ máy thay đổi (nhiệt, pin), các phương pháp bị ảnh hưởng như nhau, nên tỉ số thời gian giữa chúng ít bị lệch.

### 5.7. A2: tìm vùng giao nhau

`findConflictZones` trong [conflict_zones.h](../src/path_finder/include/path_finder/multi/conflict_zones.h). Với mỗi cặp đường A, B:

1. **Đặt điểm** dọc mỗi đường cách nhau 0,1 m, **cộng mọi đỉnh** của đường (`resample` trong [path_utils.h](../src/path_finder/include/path_finder/multi/path_utils.h)).
2. Bỏ qua cặp mà hai hình chữ nhật bao cách nhau quá D.
3. Với mỗi điểm của A, tìm các điểm của B cách nó dưới D. Bảng băm theo ô cỡ D, nên chỉ phải xét 9 ô quanh điểm.
4. Các điểm liên tiếp của A có "hàng xóm" trên B tạo thành một **đoạn**. Hai đoạn cách nhau dưới D trên cả hai đường thì gộp, để một robot đi đan theo mép đường kia chỉ tính một vùng.
5. **Bước bảo đảm** `vertexGuard`: lấy từng đỉnh của đường này đo chính xác tới các đoạn thẳng của đường kia. Chỗ nào gần hơn D mà bước 3 bỏ sót thì thêm thành vùng hoặc nới vùng bên cạnh.

**Vì sao bước 5 đủ.** Khoảng cách giữa hai đoạn thẳng không cắt nhau luôn đạt tại một đầu mút của một trong hai đoạn. Vì vậy nếu hai đường gấp khúc không cắt nhau mà gần nhau dưới D, thì có một đỉnh của đường này cách đường kia dưới D. Nếu hai đường cắt nhau, giao điểm nằm trong một đoạn mà bước 3 đã bắt được (khoảng cách 0). Kết hợp hai bước, **một cặp có vùng khi và chỉ khi hai đường cách nhau dưới D**.

Mỗi vùng ghi:
- hai robot `a`, `b`; khoảng `[a_in, a_out]` và `[b_in, b_out]` (độ dài cung, m);
- khoảng cách nhỏ nhất `min_dist`;
- chiều đi (`direction`): chỉ xét khi vùng dài ít nhất 5D trên cả hai đường. Khi đó tính hệ số tương quan giữa vị trí trên A và vị trí tương ứng trên B: > 0,5 là cùng chiều, < −0,5 là đối đầu, còn lại là cắt nhau;
- cờ điểm đầu, đích nằm trong vùng (`start_a`, `goal_a`, `start_b`, `goal_b`).

`summarizeZones` tính các chỉ số ở mục 4.7. Tỉ lệ chồng chéo đếm mỗi điểm của đường một lần, kể cả khi nó nằm trong nhiều vùng.

### 5.8. A3: kiểm tra độc lập

[check_multi_paths.py](../check_multi_paths.py) không dùng code planner hay code tìm vùng. Nó đọc **bản đồ gốc chưa nới** và đường đã lưu, rồi kiểm:
- đường bắt đầu, kết thúc đúng điểm đầu, đích; độ dài đã lưu khớp;
- mọi điểm của đường cách vật cản ít nhất D/2 = 0,3 m;
- **một cặp có vùng khi và chỉ khi** hai đường gấp khúc gần nhau dưới D, đo bằng khoảng cách đoạn–đoạn chính xác;
- giữ chỗ được tôn trọng: không đường nào đi gần điểm đầu, đích của robot khác dưới D (trừ robot có `reserve_dropped`);
- M4: mọi cặp đường cách nhau ít nhất D.

Phần đo khoảng cách có bản C++ ([multi_check_native.cpp](../multi_check_native.cpp)) để chạy nhanh trên hàng chục nghìn lần chạy, đã đối chiếu với bản NumPy ([validate_multi_check_native.py](../validate_multi_check_native.py)). [check_multi_map.py](../check_multi_map.py) so các hàm `inflateXY`, `blockDisc`, `blockPath`, `connectedXY` với bản viết lại bằng Python, theo từng ô.

Kết quả không qua kiểm tra được coi là **lỗi cài đặt**, không phải thất bại thông thường. Thực tế bộ kiểm tra đã tìm ra một lỗi thật (mục 6.5).

### 5.9. I3: rút gọn đường

**Vấn đề.** Đường RRT gấp khúc làm hai đường đi chung một hành lang chạm rồi rời nhau liên tục, sinh nhiều vùng vụn.

**Thuật toán** (`shortcutPath` trong [shortcut.h](../src/path_finder/include/path_finder/multi/shortcut.h)): rút gọn tham lam.
1. Đứng ở một đỉnh, xét lần lượt các đỉnh phía sau; nhớ đỉnh xa nhất mà đoạn thẳng tới nó còn trống, rồi nhảy tới đó.
2. Một đoạn bị chặn chưa làm dừng việc xét: còn xét thêm tới 10 đỉnh, vì đoạn dài hơn có thể vòng qua góc mà đoạn ngắn hơn bị cắt.
3. Lặp lại cả đường tới khi không bỏ được đỉnh nào, tối đa 10 lượt.

**Kiểm tra đoạn thẳng** bằng `segmentFreeXY`: duyệt đúng từng ô mà đoạn đi qua (thuật toán Amanatides–Woo); khi đoạn đi qua đúng góc ô thì xét cả hai ô bên cạnh. Không dùng `isSegmentValid` vì hàm đó sai trên đoạn dài (mục 3.5). Vì `inflateXY` bảo đảm mọi điểm của ô trống cách vật cản ít nhất D/2, đoạn chỉ đi qua ô trống thì giữ được khoảng cách.

Rút gọn chạy ngay sau planner, trên đúng bản đồ của robot đó (đã nới, đã giữ chỗ). Vì vậy ở M4, robot sau tránh đường đã rút gọn. Đường gốc vẫn lưu (`path_raw`) để so trước/sau trên **cùng một đường**. I3 tất định, tốn trung vị 2,8 ms mỗi lần chạy.

### 5.10. I1: planner biết đường của robot khác

**Ý tưởng.** Robot được lập lần lượt. Đường của các robot đã lập tạo thành một **trường mềm** w(x) ∈ [0, 1]: w = 1 khi x cách một đường cũ dưới D, giảm tuyến tính về 0 ở bán kính ảnh hưởng `soft_radius` R ≥ D. Trường mềm **không chặn ô nào**: khi chỉ có một lối, robot sau vẫn đi chung được. Nó chỉ lái hai cơ chế lấy mẫu có định hướng của RRT-FConnect ra xa đường cũ.

**Trường mềm** (`SoftField` trong [soft_field.h](../src/path_finder/include/path_finder/multi/soft_field.h)):
- lưới 0,25 m (nửa ô bản đồ, để trọng số bám sát đường);
- `addPath` ghi vào mỗi ô trong bán kính R quanh đường cũ đoạn thẳng gần tâm ô nhất;
- truy vấn tại x đo khoảng cách **chính xác** d từ x tới đoạn đó, rồi trả `weight` (w), `away` (hướng từ điểm gần nhất trên đường cũ tới x), và `weightedLength` (∫(1 + c·w) dọc một đoạn).

**Tác động lên tia LEA** (`shootRays`). Mỗi bước tia trong vùng mềm chỉ được tính

```
Δℓ_mềm = ray_step / (1 + c·w),     c = soft_cost
```

Sector chạy dọc đường cũ trông "ngắn", nên trọng số (3) nhỏ và bán kính lấy mẫu trong sector cũng nhỏ. Mẫu ít rơi vào đường cũ.

**Tác động lên APF** (`softPush`, gọi cuối `heuristicSteer`). Điểm mới q bị đẩy ra xa đường cũ:

```
q' = q + p · ε · w(q) · away(q),     p = soft_push
```

**`soft_push_safe`.** Nếu q' nằm trong vật cản, hoặc đoạn từ nút cha tới q' bị chặn, thì giữ q chưa đẩy. Vòng quét tham số đầu (không có bước này) cho thấy lực đẩy hay đẩy điểm vào tường, vòng lặp đó bị bỏ, thời gian lập ×1,5–3,2. Có bước này, mức giảm vùng giữ nguyên mà thời gian chỉ ×1,30.

**Rút gọn có trọng số** (`shortcutPathIndexed`). Khi bật cả I3, đoạn rút gọn chỉ được nhận nếu độ dài có trọng số ∫(1 + c·w) của nó không lớn hơn phần đường nó thay. Nếu không có điều kiện này, rút gọn kéo đường thẳng lại vào chỗ chung, xoá tác dụng của I1.

**Fallback** (`soft_fallback`). Ở khe chỉ có một lối, robot đầu đi qua khe và trường mềm phủ kín khe, nên robot sau thường hết 5 s. Với `soft_fallback`, nếu lần lập có trường mềm thất bại thì lập lại robot đó một lần không có trường mềm (seed lần thử 1). Thời gian và vòng lặp của cả hai lần cộng vào kết quả. Fallback giữ I1 ở chỗ có nhiều lối và chấp nhận đi chung như M3 ở chỗ một lối.

**`soft_time_limit`** (đã thử, không dùng). Cho lần lập có trường mềm giới hạn ngắn hơn (ví dụ 1 s) để fallback tới sớm hơn. Kết quả ở mục 6.8: I1 mất tác dụng.

**Chọn tham số.** c, p, R và thứ tự lập được chọn trên `map_1` bằng một luật đặt trước khi quét: **độ dài vùng nhỏ nhất, với đường dài thêm ≤ 3% và success không giảm**. Đánh giá trên `map_0` và `map_2–4`, không chỉnh lại. Cấu hình chọn: c = 10, p = 2, R = 0,6 m, `soft_push_safe`, thứ tự theo chỉ số.

Với R = D = 0,6 m, trường thực tế là hàm bậc: w = 1 trong dải rộng D quanh đường cũ, 0 ngoài dải.

**So với cách phạt trong định tuyến dây** [46]: định tuyến dây cộng phạt vào hàm chi phí của tìm kiếm tối ưu. RRT-FConnect không tối ưu chi phí, nên phạt phải đi qua chính cơ chế lấy mẫu.

**Kiểm thử.** Mode `aware` với mọi tham số I1 bằng 0 cho đường giống hệt M3 (15/15 kịch bản). [test_multi_soft.cpp](../src/path_finder/test/test_multi_soft.cpp) kiểm trọng số, hướng đẩy, độ dài có trọng số.

### 5.11. Đầu ra JSON của giai đoạn 1

Mỗi file `results/<env>/map_K_result.json` gồm:
- cấu hình đã dùng (tham số JSON, giới hạn, seed, `shortcut`, `order`);
- danh sách `runs`, mỗi phần tử là một lần chạy (kịch bản × phương pháp × trial) với các trường ở mục 4.7;
- `robots`: cho từng robot `success`, `time`, `iterations`, `nodes`, `length`, `turn_*`, đường `path` (và `path_raw` khi có I3);
- `zones`: danh sách vùng như mục 5.7;
- `order`: thứ tự đã lập.

Đường chỉ được lưu cho `trial` < `path_trials` (mặc định 1), để file không quá lớn.

### 5.12. Kiểm thử đơn vị

| Kiểm thử | Nội dung | Kết quả |
|---|---|---|
| [test_multi_zones.cpp](../src/path_finder/test/test_multi_zones.cpp) | Ca thật hai góc nhọn bị bỏ sót; một góc cách giữa cạnh 0,599 m; 6.000 cặp đường ngẫu nhiên, một nửa đẩy sát D ± 3 mm, so với khoảng cách chính xác | 0 sai. Tắt `vertexGuard` thì báo 133 cặp bỏ sót, tức kiểm thử đủ nhạy |
| [test_multi_shortcut.cpp](../src/path_finder/test/test_multi_shortcut.cpp) | Rút gọn đúng, không cắt qua vật cản, đoạn đi qua góc ô | Đạt |
| [test_multi_soft.cpp](../src/path_finder/test/test_multi_soft.cpp) | Trọng số, hướng đẩy, độ dài có trọng số | Đạt |
| `selfTest` của node | Chạy một bản đồ nhỏ, ghi kết quả các hàm bản đồ để `check_multi_map.py` so | Khớp từng ô |

---

## 6. Giai đoạn 1: thí nghiệm và kết quả

### 6.1. Thiết lập chung

- **Giới hạn**: 5 s mỗi lần gọi planner, 60 s cho cả N robot. Không dùng giới hạn 100.000 vòng của single robot: trên blobs_40 nó chỉ cho 5–18% robot tìm được đường, so với 90–100% khi giới hạn 5 s. M4 chỉ chạy tới N = 8.
- **Một lần chạy mỗi kịch bản**. Thiết kế ban đầu là 5 lần, nhưng như vậy cần 16–31 ngày máy. Biến thiên đến từ 200 kịch bản mỗi bản đồ.
- **Phần cứng**: một tiến trình trên laptop, WSL2 (Ubuntu 20.04, ROS Noetic).
- **Theo dõi tốc độ máy** (`--canary`): 15 kịch bản cố định ([multi_canary.json](../src/path_finder/config/multi_canary.json)) chạy trước và sau mỗi bản đồ. Nếu thời gian mỗi vòng lặp vượt (1 + ngưỡng) × mức chuẩn thì máy bị coi là chậm: chờ rồi đo lại, và bản đồ chạy lúc chậm thì chạy lại. Ngưỡng 0,15, nâng lên 0,30 từ 29/11 vì máy nóng lên sau mỗi bản đồ dài. Một bản đồ chạy lúc chậm được giữ nếu chi phí mỗi vòng lặp khớp với lần chạy lại.
- **Đồng hồ**: dịch vụ đồng bộ giờ của WSL bị tắt (mask) từ 28/10, vì nó làm đồng hồ nhảy; script quét tham số dừng nếu dịch vụ còn bật.

### 6.2. Danh sách thí nghiệm

| Mã | Ngày | Dữ liệu | Phương pháp | Số lần chạy | Kết quả ở |
|---|---|---|---|---|---|
| E1 | 11/11 | map_0 × 15 môi trường, 20 kịch bản/bản đồ | M0–M4 | 1.425 | 6.3; Excel: P1_ThanhCong |
| E2 | 11–16/11 (vùng tính lại 22/11) | 75 bản đồ × 200 kịch bản | M0–M4 (M4: N ≤ 8) | 70.110 | 6.4; Excel: P1_ThanhCong, P1_GhepCap |
| E3 | 21/11 (vùng tính lại 22/11) | map_0 × 15 môi trường | M0–M3 + I3 | 12.000 | 6.6; Excel: P1_GhepCap |
| E4 | 29/11 | map_1 × 4 môi trường × 40 kịch bản | M5 + I3, 33 cấu hình | 160 mỗi cấu hình | 6.7; Excel: P1_Sweep |
| E5 | 29/11 | Như E4 | M5 + I3 + safe, 16 cấu hình + 2 thứ tự | 160 mỗi cấu hình | 6.7; Excel: P1_Sweep |
| E6 | 29–30/11 | map_0 × 15 môi trường | M3 + I3, M5 + I3 | 6.000 | 6.8 |
| E7 | 30/11 | map_1 × 5 môi trường hẹp | M3, M5 + fallback | 1.760 | 6.8 |
| E8 | 01/12 | map_1 × 5 môi trường hẹp | M3, M5 + fallback + `soft_time_limit` 1 s | 1.760 | 6.8 |
| E9 | 01–05/12 | map 0, 2, 3, 4 × 15 môi trường | M3 + I3, M5 + I3 + fallback | 23.760 | 6.8; Excel: P1_ThanhCong, P1_GhepCap |

Số lần chạy chính xác của từng thí nghiệm: Excel, sheet 01_Thi_nghiem.

### 6.3. E1: thăm dò

Mục đích: chốt giới hạn và ước lượng thời gian chạy. Tổng 1,73 giờ.

- Thất bại của M0–M3 dồn vào 4 bản đồ khó: narrow_20, flappy_10_gap2, blobs_40, rooms_10_gap2. Ở 11 bản đồ còn lại gần như 100%. Mọi thất bại của M0–M3 là `planner_limit`.
- Success gộp: M0 89,0%, M1 90,7%, M2 87,7%, M3 90,7%, M4 36,0% (N ≤ 8).
- M4 thất bại nhanh theo N: 67% với N = 2, 33% với N = 4, 8% với N = 8, phần lớn là `blocked`.
- Kiểm tra độc lập 1/10 số lần chạy: 0 vi phạm.

**Quyết định từ thăm dò:**
- giữ giới hạn 5 s / 60 s;
- M4 chỉ tới N = 8;
- giảm từ 5 xuống 1 lần chạy mỗi kịch bản, để thí nghiệm đầy đủ mất khoảng 3,6 ngày máy.

Bảng theo môi trường: HUONG_DAN, mục 8; Excel: P1_ThanhCong, thí nghiệm E1.

### 6.4. E2: baseline, trả lời RQ1, RQ2, RQ4

75 bản đồ, 70.110 lần chạy, khoảng 3,6 ngày máy. `blobs_20/map_0` được chạy lại (21 phút, giữ máy thức, cùng cấu hình và seed) vì lượt đầu bị nhiễu cả thời gian lẫn success. Sau khi sửa lỗi bỏ sót vùng (mục 6.5) và tính lại vùng trên đường đã lưu: kiểm tra độc lập **0 vi phạm** trên 53.727 lần chạy thành công; khoảng cách tới vật cản nhỏ nhất 0,465 m (yêu cầu 0,30 m).

**Bảng 6.1.** Success sau kiểm tra độc lập, N = 2–16 (M4: N ≤ 8).

| Mã | Success |
|---|---|
| M0 | 84,2% |
| M1 | 85,4% |
| M2 | 84,1% |
| M3 | 85,2% (92,0% với N = 2 → 77,9% với N = 16) |
| M4 | 33,5% (59,4% với N = 2; 30,7% với N = 4; 10,5% với N = 8) |

**Bảng 6.2.** So sánh ghép cặp (tỉ số tổng, CI 95%).

| So sánh | Số cặp | Thời gian lập | Tổng độ dài | Số vùng | Độ dài vùng |
|---|---|---|---|---|---|
| M1 / M0 | 11.949 | 0,897 [0,884; 0,910] | 0,979 [0,978; 0,981] | 0,911 [0,905; 0,916] | 1,101 |
| M3 / M1 | 12.260 | 1,013 [1,004; 1,022] | 1,001 | 0,999 | 0,994 |
| M4 / M3 | 3.663 | 5,625 [5,118; 6,159] | 1,099 [1,092; 1,106] | 0 | 0 |

Theo môi trường, N, loại kịch bản, bản đồ: Excel, sheet P1_GhepCap (thí nghiệm E2) và P1_ThanhCong.

**RQ1.** RRT-FConnect lập nhanh hơn RRT-Connect 10% và cho đường ngắn hơn 2%. Lợi ích phụ thuộc môi trường: nhanh hơn rõ ở narrow, blobs_20, các khe 2 và 4 m; chậm hơn ở flappy_10 (×1,14) và flappy_20 (×1,05), giống xu hướng ở single robot. Số vùng giảm 9% nhưng độ dài vùng tăng 10%: ít vùng hơn không có nghĩa là ít chồng chéo hơn. Giả thuyết chỉ đúng một phần.

**RQ2.** Giữ chỗ đưa số lần chạy có vùng chứa điểm đầu, đích từ 5.013 (M1) về 0, không lần nào phải bỏ giữ chỗ, với thời gian lập +1,5% [0,6%; 2,5%] và độ dài gần như không đổi. M3 được chọn làm phương pháp chuẩn.

**RQ4.** Tách hẳn đường không khả thi khi N tăng. Success của M4 giảm từ 59% (N = 2) xuống 10% (N = 8), phần lớn do `blocked` (6.422 lần, so với 937 `planner_limit`). Khi thành công, M4 tốn ×5,6 thời gian và đường dài hơn 10%. Kết quả ủng hộ việc cho đường đi gần nhau rồi xử lý bằng phối hợp ở giai đoạn 2.

Theo độ rộng khe: chồng chéo tăng khi khe hẹp lại; ở flappy_10_gap2 và rooms_10_gap2 (một đường mỗi khe) các robot buộc đi chung khe. Bảng theo khe: Excel, P1_ThanhCong và P1_GhepCap, nhóm theo `env`.

[Hình: success theo môi trường; chỉ số theo N; tỉ số ghép cặp theo môi trường; ảnh hưởng độ rộng khe. Có sẵn trong `docs/data/multi_full/figures/`.]

### 6.5. Sửa lỗi bỏ sót vùng (22/11)

**Phát hiện.** Kiểm tra độc lập đủ 53.727 lần chạy của E2 tìm ra **24 lần chạy thiếu vùng**: hai đường gần nhau dưới D mà không có vùng nào được ghi.

**Nguyên nhân.** Hàm `resample` đặt điểm cách nhau 0,1 m nhưng **bỏ mất đỉnh gốc** của đường. Ở góc nhọn, đỉnh nhô ra nằm giữa hai điểm nên bị "cắt góc". Ở kịch bản 187 của `blobs_20/map_0`, hai góc nhọn thực ra cách nhau 0,574 m, nhưng các điểm gần nhất cách nhau 0,602 m > D. Mô phỏng lại cho thấy cả 24 lần đều do nguyên nhân này.

**Sửa:**
1. `resample` giữ mọi đỉnh;
2. thêm `vertexGuard` (mục 5.7);
3. thêm kiểm thử (mục 5.12);
4. viết `recompute_multi_zones` để tính lại vùng từ đường đã lưu, ghi ra file mới, không phải chạy lại planner 3,6 ngày.

**Kết quả.** Kiểm tra lại: 0 vi phạm. Số liệu vùng đổi rất ít (tổng số vùng +0,5%, độ dài vùng +0,2–0,3%), nên các kết luận RQ1, RQ2, RQ4 giữ nguyên. Mọi số liệu E2, E3 trong báo cáo và trong Excel là số sau khi tính lại.

### 6.6. E3: rút gọn đường (I3)

map_0 của 15 môi trường, M0–M3, đủ 200 kịch bản. Mỗi lần chạy ghi cả đường trước và sau rút gọn, nên tỉ số so trên **cùng một đường**. Số liệu của M3 (M0–M2 gần như giống hệt):

**Bảng 6.3.** I3, sau / trước, M3.

| Chỉ số | Sau / trước |
|---|---|
| Tổng độ dài | 0,834 [0,833; 0,836] |
| Tổng góc quay | 0,062 |
| Số vùng | 0,506 [0,497; 0,515] |
| Độ dài vùng | 0,696 [0,678; 0,714] |
| Số cặp robot có xung đột | 0,985 |
| Tỉ lệ chồng chéo (trung bình) | 0,223 → 0,212 |

I3 rẻ và có ích: đường ngắn hơn 17%, gần như hết gấp khúc, số vùng giảm một nửa. Nhưng số cặp robot có xung đột gần như giữ nguyên: rút gọn gộp vùng vụn, không tách được các đường đi chung lối. Ở blobs và rooms, tỉ lệ chồng chéo còn tăng nhẹ (blobs_40: 0,19 → 0,23) vì đường thẳng hơn dồn vào cùng một lối; ở flappy thì giảm mạnh (flappy_10: 0,43 → 0,34). **I3 được bật cho mọi thí nghiệm sau.**

Lượt chạy này bị máy chậm khoảng ×2,5 (cùng số vòng lặp tốn 22,0 s thay vì 8,8 s), nên chỉ dùng số liệu hình học, không dùng success và thời gian. Kiểm tra độc lập: 9.708 lần chạy, 0 vi phạm. Theo môi trường và phương pháp: Excel, P1_GhepCap, so sánh "sau / trước rút gọn".

### 6.7. E4, E5: chọn tham số I1 trên map_1

4 môi trường (blobs_20, flappy_10, narrow_10, rooms_10) × 40 kịch bản (2 mỗi loại × N) trên map_1. Mốc so là M3 + I3 trên cùng kịch bản.

**Vòng 1 (E4, chưa có `soft_push_safe`):** lưới c × p × R gồm 33 cấu hình. Cấu hình tốt nhất cho độ dài vùng 0,41, nhưng thời gian lập ×2,1–2,7 và đường dài thêm 4–5%. Tách thời gian thành số vòng lặp × thời gian mỗi vòng cho thấy phần lớn vòng lặp thêm là vòng bị bỏ vì lực đẩy đưa điểm vào tường. Từ đó thêm `soft_push_safe`.

**Vòng 2 (E5, có `soft_push_safe`):** c ∈ {3, 10} × p ∈ {0,5; 1; 1,5; 2} × R ∈ {0,6; 1,2}, cộng hai thứ tự lập cho cấu hình được chọn.

**Bảng 6.4.** Một số cấu hình của vòng 2 (M5 / M3, 160 kịch bản, mọi cấu hình 160/160 thành công).

| Cấu hình | Độ dài vùng | Tổng độ dài | Số cặp xung đột | Thời gian lập |
|---|---|---|---|---|
| **c10_p2_r0.6** (chọn) | **0,481** [0,441; 0,521] | 1,030 | 1,011 | 1,30 |
| c10_p2_r0.6_long_first | 0,497 | 1,026 | 1,005 | 1,25 |
| c10_p2_r0.6_short_first | 0,499 | 1,032 | 1,018 | 1,34 |
| c10_p2_r1.2 | 0,500 | 1,032 | 1,003 | 1,45 |
| c3_p2_r0.6 | 0,516 | 1,025 | 1,008 | 1,32 |
| c10_p1_r0.6 | 0,545 | 1,023 | 1,005 | 1,12 |
| c10_p0.5_r0.6 | 0,590 | 1,019 | 1,007 | 1,03 |

Theo luật chọn (độ dài vùng nhỏ nhất, đường dài thêm ≤ 3%, success không giảm), cấu hình được chọn là **c10_p2_r0.6**. R = 1,2 m cho độ dài vùng gần như bằng nhưng tốn thời gian hơn. Ba thứ tự lập chênh nhau trong khoảng tin cậy, nên giữ thứ tự theo chỉ số.

Mọi cấu hình của hai vòng, theo môi trường: Excel, sheet P1_Sweep; bảng gốc `docs/data/i1_sweep/round1.md`, `round2.md`.

### 6.8. E6–E9: trả lời RQ3

**Thiết lập.** M5 so với M3, cả hai bật I3, chạy xen kẽ trong cùng một lượt, cùng seed. Cấu hình c10_p2_r0.6, `soft_push_safe`, thứ tự theo chỉ số.

**Bảng 6.5.** Tỉ số M5 / M3 trên map_0 (3.000 kịch bản).

| | E6: I1 | E9 (map_0): I1 + fallback |
|---|---|---|
| Success M3 / M5 | 2729 / 2370 | 2776 / 2783 |
| Độ dài vùng | 0,478 [0,466; 0,489] | 0,521 [0,509; 0,533] |
| Vùng đối đầu | 0,684 | 0,731 |
| Tổng độ dài | 1,022 | 1,024 |
| Số vùng | 1,197 | 1,203 |
| Số cặp robot có xung đột | 0,997 | 0,997 |
| Thời gian lập | 1,375 | 2,093 [2,00; 2,20] |

Kiểm tra độc lập: 5.099 và 5.559 lần chạy, 0 vi phạm.

**I1 không fallback (E6).** Độ dài vùng còn một nửa, vùng đối đầu ×0,68, đường chỉ dài thêm 2%. Nhưng success giảm từ 91,0% xuống 79,0%, gần như toàn bộ ở khe một lối và bản đồ dày (flappy_10_gap2 122 → 25, rooms_10_gap2 186 → 81, narrow_20 100 → 33, blobs_40 128 → 88). 8 môi trường nhiều lối không mất kịch bản nào. Nguyên nhân: robot đầu qua khe, trường mềm phủ kín khe, robot sau hết 5 s.

**I1 + fallback (E7 trên map_1, rồi E9).** Fallback lấy lại toàn bộ success (M5 bằng M3 ở mọi môi trường, chênh ≤ 11 kịch bản). Độ dài vùng tăng nhẹ lên 0,521, vì tỉ số giờ tính cả các kịch bản khe một lối, nơi robot buộc đi chung (flappy_10_gap2 0,873; narrow_20 0,789). Ở 10 môi trường nhiều lối, tỉ số gần như không đổi so với bản không fallback (0,37–0,62). Giá phải trả là thời gian ×2,1, tập trung ở khe hẹp (flappy_10_gap2 ×5,5; rooms_10_gap2 ×4,8), vì lần lập có trường mềm thất bại đã tiêu hết 5 s trước khi lập lại.

**`soft_time_limit` 1 s (E8, bị loại).** Trên map_1 (5 môi trường hẹp, 880 kịch bản), giới hạn 1 s cho lần lập có trường mềm làm thời gian giảm từ ×1,93 xuống ×1,45, nhưng độ dài vùng về 0,966 (so với 0,596) và success M5 giảm từ 462 xuống 430. Planner có trường mềm thường cần hơn 1 s, nên phần lớn lần gọi rơi về lập không có trường mềm, và I1 mất tác dụng.

**Lặp lại trên map 2–4 (E9).** Cùng cấu hình I1 + fallback, không chỉnh gì thêm.

**Bảng 6.6.** Tỉ số M5 / M3 theo bản đồ, I1 + fallback.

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

Gộp bốn bản đồ, M5 thành công nhiều hơn M3 125 kịch bản. Hai phương pháp thất bại theo hai cách khác nhau:
- M3 thất bại chủ yếu vì một lần lập hết 5 s (`planner_limit` 1.372 lần, M5 814);
- M5 hay vượt giới hạn 60 s cho cả N robot hơn (`time_total` 447 lần, M3 14), vì lần lập có trường mềm thất bại rồi lập lại tốn gấp đôi.

Kiểm tra độc lập trên cả bốn bản đồ: 21.113 lần chạy, 0 vi phạm, đường cách vật cản ít nhất 0,356 m.

Theo môi trường (gộp bốn bản đồ):
- độ dài vùng còn 0,39–0,62 ở 12 môi trường; 0,69–0,91 ở ba môi trường khe một lối hoặc dày (narrow_20 0,691; rooms_10_gap2 0,707; flappy_10_gap2 0,908);
- thời gian ×1,07–1,62 ở 11 môi trường; ×1,99 ở narrow_20; ×3,3–4,9 ở khe hẹp (flappy_10_gap4 3,32; rooms_10_gap2 3,73; flappy_10_gap2 4,87).

Theo N: độ dài vùng 0,48 (N = 2) tới 0,53 (N = 16); thời gian ×1,40 tới ×2,06. Bảng đủ: Excel, P1_GhepCap (E9) và P1_ThanhCong (E9).

**Trả lời RQ3.** Trên bốn bản đồ mỗi môi trường, I1 + fallback:
- giữ success ngang M3 (nhỉnh hơn 1,1 điểm phần trăm);
- cắt độ dài vùng giao nhau còn khoảng một nửa (×0,525) và vùng đối đầu còn ×0,72;
- đường dài thêm 2,4%;
- đổi lại, thời gian lập ×1,9.

Kết quả lặp lại trên từng bản đồ (độ dài vùng 0,48–0,55). Giả thuyết đúng ở phần chồng chéo, nhưng **sai ở phần tách robot**: số cặp robot có xung đột không đổi (0,999). I1 rút ngắn đoạn đi chung nhưng không làm hai robot hết gặp nhau.

### 6.9. Thảo luận giai đoạn 1

- **Không cải tiến nào giảm số cặp robot có xung đột** (I3 0,985; I1 0,999). Với 2–16 robot trên cùng bản đồ 200 × 200 m, các cặp đường gặp nhau ở đâu đó là gần như chắc chắn. Điều giai đoạn 1 điều khiển được là gặp nhau ngắn hay dài, ở đâu, đối đầu hay không. Đó là đầu vào tốt hơn cho giai đoạn 2, nhưng không thay được giai đoạn 2.
- **Ít vùng không có nghĩa là ít chồng chéo.** M1 có ít vùng hơn M0 nhưng chồng chéo nhiều hơn; I1 tăng số vùng ×1,2 trong khi độ dài vùng giảm một nửa (một đoạn đi chung dài bị tách thành vài chỗ cắt ngắn). Cần báo cáo cả hai đại lượng.
- **Khe một lối là giới hạn của I1.** Trường mềm không phân biệt "có lối khác" và "không có lối khác". Fallback giải quyết success nhưng tốn thời gian; cách rẻ hơn (trường mềm yếu đi ở khe, biết trước từ bản đồ) là hướng mở.
- **Độ tin cậy của thời gian.** Success và thời gian nhạy với tốc độ máy vì giới hạn 5 s tính theo đồng hồ: cùng seed, success của M3 giữa hai lượt map_0 khác nhau (2729 và 2776). Các chỉ số hình học có CI hẹp và ổn định hơn.

---

## 7. Giai đoạn 2: phối hợp (phương pháp)

### 7.1. Phát biểu bài toán

Đầu vào là kết quả của giai đoạn 1: N đường gấp khúc `P_i` và tập vùng giao nhau, mỗi vùng ghi khoảng độ dài cung `[vào, ra]` trên hai đường. Giai đoạn 2 cần một **kế hoạch chạy**: cho mỗi robot, nó đi dọc đường của mình lúc nào và dừng chờ ở đâu, sao cho tâm hai robot luôn cách nhau ít nhất 2r. Đường không được đổi.

Giả định:
- robot là đĩa đi được mọi hướng;
- robot chỉ có hai trạng thái, đi với v_max hoặc đứng yên; không mô hình gia tốc;
- lập kế hoạch tập trung, như giai đoạn 1.

Mọi robot cùng v_max, nên v_max chỉ đổi đơn vị thời gian.

Tiêu chí:
- tỉ lệ ra được kế hoạch;
- số kịch bản gặp deadlock với thứ tự mặc định;
- sum of costs, makespan, tổng thời gian chờ.

### 7.2. Mô hình: vùng, sự kiện và đồ thị phụ thuộc

**Điều kiện an toàn.** Theo A2, ngoài các vùng của cặp (a, b), hai đường luôn cách nhau ít nhất D. Vì vậy chỉ cần một điều kiện: **a và b không cùng lúc nằm trong một vùng của chúng**. Khi điều kiện này đúng, hai robot luôn cách nhau ít nhất D = 2r + m, với mọi cách chạy.

Mỗi khoảng `[vào, ra]` được nới thêm **eps = 0,2 m** về hai phía, để bù sai số đầu vùng (đầu vùng chỉ được lấy mẫu với bước 0,1 m).

**Thứ tự.** Mỗi vùng được gán một robot đi trước. Robot đi sau dừng ở đầu khoảng của mình cho tới khi robot đi trước đã ra khỏi khoảng của nó.

**Sự kiện và đồ thị.** Mỗi robot có các sự kiện *vào(z)* tại `vào − eps` và *ra(z)* tại `ra + eps`, sắp theo vị trí dọc đường. Nếu hai sự kiện cùng vị trí, sự kiện *ra* xếp trước *vào*. Đồ thị phụ thuộc có nút là các sự kiện, và hai loại cạnh:
- cạnh nối các sự kiện liên tiếp của cùng một robot;
- với mỗi vùng z, cạnh từ *ra(z)* của robot đi trước tới *vào(z)* của robot đi sau.

Đây là ý của ADG [13], dùng trên đường liên tục thay vì trên lưới, giống khung vùng tới hạn của Pecora và cộng sự [12].

**Deadlock** là khi đồ thị có chu trình. Phát hiện bằng sắp xếp tô-pô (Kahn); từ các nút còn lại, đi ngược theo các nút tiền nhiệm chưa xếp để lấy ra một chu trình cụ thể.

**Lập lịch.** Khi đồ thị không có chu trình, thời điểm sớm nhất của mọi sự kiện tính bằng một lượt theo thứ tự tô-pô:
- *vào(z)* xảy ra khi robot đã tới nơi **và** mọi robot nó phải chờ đã ra khỏi vùng;
- *ra(z)* xảy ra ngay khi robot tới nơi.

Kết quả là chuyển động của mỗi robot dưới dạng hàm tuyến tính từng khúc (T, S): các đoạn đi với v_max, xen giữa là các lần đứng chờ.

### 7.3. Thứ tự mặc định và ràng buộc điểm đầu, điểm đích

**Mặc định: robot tới vùng trước thì đi trước.** Vì mọi robot cùng vận tốc, chỉ cần so vị trí `vào` trên hai đường; nếu bằng nhau thì robot có chỉ số nhỏ hơn đi trước.

**Ràng buộc bắt buộc:**
- robot có điểm đầu trong vùng đang ở trong vùng lúc t = 0, nên phải đi trước;
- robot có điểm đích trong vùng sẽ đứng đó mãi, nên phải đi sau cùng.

Nếu hai ràng buộc ngược nhau thì không có kế hoạch nào với các đường này (`endpoint_conflicts`). Nhờ giữ chỗ ở A1, trường hợp này không xảy ra trong thí nghiệm.

### 7.4. Sửa deadlock

**Tầng 1: đổi thứ tự** (`repair_flip`). Lấy một chu trình, thử đổi thứ tự ở từng vùng tự do trong chu trình (vùng không bị ràng buộc điểm đầu, đích).
- Nếu có lần đổi làm hết mọi chu trình: giữ lần đổi cho sum of costs thấp nhất.
- Nếu không: giữ một lần đổi ngẫu nhiên, không đảo lại lần vừa đổi, rồi lặp với chu trình mới.
- Tối đa 200 lần lập lịch.

**Tầng 2: một thứ tự ưu tiên chung** (`repair_priority`). Nếu tầng 1 hết lượt, mọi vùng đi theo một thứ tự ưu tiên giữa các robot: robot ưu tiên cao hơn luôn đi trước. Ràng buộc điểm đầu, đích vẫn giữ. Thử 10 thứ tự rồi giữ thứ tự cho sum of costs thấp nhất: thứ tự lập đường, thứ tự ngược lại, đường dài nhất trước, đường ngắn nhất trước, và 6 thứ tự ngẫu nhiên.

### 7.5. Vì sao tầng 2 luôn gỡ được deadlock

*Khi không có ràng buộc điểm đầu, đích, một thứ tự ưu tiên chung luôn cho kế hoạch không deadlock.* Chứng minh quy nạp theo mức ưu tiên:
- robot ưu tiên cao nhất không phải chờ ai, nên đi hết đường và tới đích;
- robot ưu tiên thứ k chỉ chờ các robot ưu tiên cao hơn. Theo giả thiết quy nạp, các robot đó đều tới đích sau thời gian hữu hạn, và đã rời mọi vùng (vì không có vùng chứa đích của chúng). Vậy robot thứ k cũng tới đích.

Thiết kế ban đầu định lập lại đường cho một robot trong chu trình. Tầng 2 thay được việc đó mà không phải gọi lại planner. Lập lại đường chỉ còn cần khi ràng buộc điểm đầu, đích ngược nhau, và trường hợp này chưa gặp nhờ giữ chỗ.

### 7.6. Thứ tự tốt hơn bằng tìm kiếm cục bộ

Luật "ai tới trước đi trước" quyết định từng vùng riêng lẻ. Tìm kiếm cục bộ (`improve_local`) xét cả kế hoạch: leo đồi trên thứ tự, bắt đầu từ thứ tự sau bước sửa deadlock.

**Phép đổi.** Chỉ thử ở chỗ có robot thực sự phải chờ (`zone_waits`), vì đổi thứ tự ở vùng không ai chờ thì không giảm được gì:
- đổi thứ tự ở một vùng mà robot đi sau đã phải chờ;
- với hai robot của vùng đó, cho robot đã phải chờ đi trước ở mọi vùng chung của hai robot.

**Mỗi vòng** thử mọi phép đổi, giữ phép làm giảm sum of costs nhiều nhất mà không tạo chu trình. Dừng khi không phép nào giảm được, hoặc khi đã lập lịch 300 lần (`--max-evals`).

Đây là leo đồi, không phải tối ưu toàn cục; chọn thứ tự tối ưu là bài toán tổ hợp khó. Kế hoạch sau tìm kiếm vẫn không có chu trình, nên tính an toàn không đổi.

### 7.7. Thực thi và robot bị trễ

Kế hoạch được ghi dưới dạng **thứ tự**, không phải giờ cố định. Khi chạy, robot chỉ vào một vùng khi robot đi trước đã thực sự ra khỏi vùng đó. Nếu một robot chậm hơn dự tính, các robot phụ thuộc vào nó chờ lâu hơn nhưng không va chạm [13][16].

**Mô hình trễ** (`draw_delays`): mỗi robot, với xác suất p, dừng một lần lâu U(0, d_max) giây ở một điểm ngẫu nhiên trên đường, mà kế hoạch không biết trước. Ba cách chạy được so trên **cùng các lần dừng**:
- **theo thứ tự:** cùng thứ tự; thời gian tính lại từ chuyển động thật (lập lịch lại với các lần dừng);
- **theo giờ cố định** (baseline, `shift_profile`): mỗi robot giữ lịch đã lập của mình; lần dừng chỉ đẩy phần còn lại trong lịch của nó lùi lại, nó không nhìn robot khác;
- **không phối hợp:** mọi robot xuất phát cùng lúc và không chờ. Chỉ để thấy mức xung đột nếu bỏ giai đoạn 2.

### 7.8. Kiểm tra độc lập

`min_separation`: từ chuyển động đã tính, vị trí mọi robot được lấy mẫu mỗi **dt = 0,05 s** (NumPy, vector hoá), rồi đo khoảng cách nhỏ nhất giữa mọi cặp robot. Phần kiểm tra chỉ dùng đường và chuyển động, **không dùng vùng**. Va chạm là khi khoảng cách dưới 2r = 0,5 m.

**Bước 0,05 s là đủ.** Với v_max = 1 m/s, khoảng cách giữa hai robot thay đổi tối đa 2 m/s. Giữa hai lần lấy mẫu, khoảng cách thật chỉ có thể thấp hơn giá trị đo ở hai đầu tối đa 0,05 m.

### 7.9. Cài đặt và luồng chạy

Giai đoạn 2 là các file Python mới, chỉ đọc JSON kết quả của giai đoạn 1; không sửa code gốc, không chạy lại planner.

```
results/<env>/map_K_result.json     (E9: M3 và M5 + fallback)
        │
coordinate_multi.py --check --delay-p 0.5 --delay-max 20 [--improve local]
        │   với mỗi lần chạy thành công của M3, M5:
        │     Plan(run, eps, v_max)       sự kiện, vị trí dọc đường
        │     default_orders               ai tới trước đi trước + ràng buộc đầu/đích
        │     schedule                     Kahn; chu trình → find_cycle
        │     repair_flip → repair_priority (nếu deadlock)
        │     [improve_local]
        │     profiles, goal_times         makespan, sum of costs, chờ
        │     min_separation               kiểm tra độc lập; không phối hợp
        │     draw_delays → theo thứ tự / theo giờ cố định
        │  <env>_map_<m>.jsonl  (một dòng mỗi lần chạy)
        ▼
analyze_rq5.py                     bảng ghép cặp M5/M3, CI bootstrap → docs/data/rq5*
animate_multi_plan.py              GIF hai khung cùng đồng hồ (M3 và M5, hoặc --delays)
rviz_multi_plan.py                 phát lại kế hoạch trên RViz
```

| Hàm trong `coordinate_multi.py` | Làm gì |
|---|---|
| `Plan.__init__` | Đọc đường và vùng; tạo sự kiện vào/ra (nới eps), sắp theo vị trí |
| `forced_order`, `default_orders` | Ràng buộc điểm đầu, đích; thứ tự mặc định |
| `Plan.cross_edges` | Cạnh giữa hai robot theo thứ tự |
| `Plan.schedule` | Kahn + thời điểm sớm nhất; trả chu trình nếu có |
| `Plan.find_cycle` | Lấy một chu trình từ các nút chưa xếp |
| `Plan.profiles`, `Plan.travel` | Chuyển động (T, S) của từng robot, có tính các lần dừng |
| `shift_profile` | Lịch giờ cố định bị lùi bởi một lần dừng |
| `min_separation` | Kiểm tra độc lập |
| `repair_flip`, `priority_orders`, `repair_priority` | Sửa deadlock tầng 1, tầng 2 |
| `plan_cost`, `zone_waits`, `improve_local` | Tìm kiếm cục bộ |
| `draw_delays` | Sinh các lần dừng |
| `coordinate` | Ghép mọi bước cho một lần chạy, ghi kết quả |

---

## 8. Giai đoạn 2: thí nghiệm và kết quả

### 8.1. Thiết lập

**Đầu vào.** Mọi lần chạy thành công của M3 và M5 + fallback ở E9, trên map 0, 2, 3, 4: M3 10.494, M5 10.619, tổng 21.113. Map_1 không dùng, vì là map chỉnh tham số.

**Tham số** (đặt trước khi chạy): eps = 0,2 m; v_max = 1 m/s; sửa deadlock 200 + 10 lần thử; kiểm tra mỗi 0,05 s. Mức trễ chính p = 0,5, d_max = 20 s, cỡ 5% thời gian đi một đường (300–500 s).

**Cách so.** Ghép cặp như giai đoạn 1: 10.214 kịch bản mà cả hai phương pháp đều có đường, tỉ số tổng M5 / M3, CI 95% bootstrap theo kịch bản.

**Thời gian chạy.** 2 phút cho cả 21.113 lần chạy với 10 tiến trình; có tìm kiếm cục bộ thì 21 phút.

| Mã | Ngày | Tuỳ chọn của `coordinate_multi.py` | Kết quả |
|---|---|---|---|
| E10 | 06/12 | `--check --delay-p 0.5 --delay-max 20` | `~/rrt_results/multi/rq5`, `docs/data/rq5` |
| E11 | 07/12 | `--delay-max 5` | `rq5_delay_p05_d5` |
| E12 | 07/12 | `--delay-max 60` | `rq5_delay_p05_d60` |
| E13 | 07/12 | `--delay-p 1 --delay-max 20` | `rq5_delay_p10_d20` |
| E14 | 07/12 | Như E10 + `--improve local --max-evals 300` | `rq5_ls` |
| E15 | 07/12 | Như E10 + `--improve local --max-evals 1000`, chỉ map_0 | `rq5_ls1000` |

Mọi lần chạy, mọi mức trễ: Excel, sheet P2_LanChay; bảng gộp: P2_TongHop, P2_GhepCap.

### 8.2. Lập kế hoạch và an toàn

- **Mọi lần chạy đều ra kế hoạch:** 21.113/21.113.
- **Deadlock với thứ tự mặc định:** M3 560 (5,3%), M5 165 (1,6%).
  - Tầng 1 gỡ được 545 và 164 kịch bản, thường sau khoảng 3 lần lập lịch.
  - Tầng 2 gỡ nốt 15 và 1 kịch bản còn lại, đều có N = 16 ở narrow_20 và các khe hẹp của flappy.
- **Không có ràng buộc điểm đầu, đích nào ngược nhau.**
- **Kiểm tra độc lập: không có va chạm.** Khoảng cách nhỏ nhất giữa hai robot là 0,5986 m: thấp hơn D một chút vì sai số lấy mẫu vùng (khoảng 2 mm), nhưng cao hơn xa ngưỡng va chạm 0,5 m. Theo mục 7.8, khoảng cách thật nhỏ nhất ít nhất 0,55 m.

### 8.3. RQ5: M5 so với M3

**Bảng 8.1.** Tỉ số M5 / M3 trên 10.214 cặp kịch bản; thứ tự mặc định cộng bước sửa deadlock.

| | Gộp | N = 2 | N = 4 | N = 8 | N = 16 |
|---|---|---|---|---|---|
| Deadlock M3 / M5 | 509 / 134 | 0 / 0 | 4 / 3 | 93 / 17 | 412 / 114 |
| Tổng thời gian chờ | 0,193 [0,184; 0,202] | 0,375 | 0,259 | 0,196 | 0,189 |
| Makespan | 0,920 [0,915; 0,924] | 0,999 | 0,988 | 0,929 | 0,798 |
| Sum of costs | 0,896 [0,890; 0,902] | 1,000 | 0,991 | 0,947 | 0,836 |
| Chờ / sum of costs, M3 → M5 | 15,3% → 3,3% | 0,8% → 0,3% | 3,0% → 0,8% | 9,2% → 1,9% | 23,1% → 5,2% |
| Makespan / khi không chờ, M3 → M5 | 1,129 → 1,021 | 1,010 → 1,004 | 1,036 → 1,009 | 1,120 → 1,020 | 1,353 → 1,052 |

Theo bản đồ, kết quả lặp lại: thời gian chờ ×0,17–0,23, makespan ×0,91–0,93.

Theo môi trường:
- thời gian chờ ×0,13–0,36 ở 14/15 môi trường;
- makespan giảm mạnh nhất ở flappy (×0,77–0,82);
- ngoại lệ là flappy_10_gap2, môi trường chỉ có một khe một lối: thời gian chờ ×0,87 [0,75; 1,00], makespan ×0,99. Ở đây robot buộc đi chung khe; RQ3 cũng cho độ dài vùng chỉ còn ×0,91.

Đường của M5 dài hơn 2,4%, nhưng sum of costs vẫn giảm 10%, vì thời gian chờ giảm nhiều hơn phần đường dài thêm.

**Trả lời RQ5.** Đường ít chồng chéo hơn cho kế hoạch tốt hơn rõ:
- ít deadlock hơn 3,8 lần;
- thời gian chờ còn 1/5;
- makespan −8% (−20% khi N = 16);
- sum of costs −10%.

Lợi ích tăng theo số robot, và chỉ mất ở khe một lối. Giả thuyết RQ5 đúng.

[Hình: `docs/figures/sim_m3_vs_m5_flappy_10_gap4_142.gif`, vài khung hình M3 và M5 cùng đồng hồ. Đây là kịch bản chênh nhiều nhất, không phải điển hình. Kịch bản điển hình cho mỗi môi trường × loại: HUONG_DAN, mục 7, bảng "Một kịch bản đại diện".]

### 8.4. Đổi thời gian lập lấy thời gian chạy

I1 + fallback làm thời gian lập ×1,9 (mục 6.8). Bảng 8.2 đặt phần tăng đó cạnh phần makespan rút được.

**Bảng 8.2.** Trung bình mỗi kịch bản, v_max = 1 m/s.

| | Gộp | N = 2 | N = 4 | N = 8 | N = 16 |
|---|---|---|---|---|---|
| Thời gian lập của M3 (s) | 1,75 | 0,71 | 1,22 | 2,12 | 3,24 |
| M5 lập lâu hơn (s) | 1,62 | 0,29 | 1,01 | 2,13 | 3,43 |
| Makespan của M3 (s) | 389 | 312 | 350 | 403 | 511 |
| M5 rút makespan (s) | 31,3 | 0,3 | 4,3 | 28,6 | 103,6 |

- Khi N ≥ 8, phần makespan rút được lớn hơn phần lập lâu thêm 10–30 lần.
- Khi N = 2, hai phần ngang nhau.
- Số giây rút được tỉ lệ nghịch với v_max. Ở 5 m/s, N = 8 vẫn rút được khoảng 5,7 s, so với 2,1 s lập lâu thêm.

### 8.5. Robot bị trễ

**Bảng 8.3.** Số kịch bản có hai robot gần nhau dưới 0,5 m (10.214 cặp kịch bản; p = 0,5, d_max = 20 s).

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

**Độ nhạy theo mức trễ (E10–E13).** Trên mọi lần chạy có kế hoạch (M3 10.494, M5 10.619):

**Bảng 8.4.** Kết quả theo mức trễ.

| Mức trễ | Va chạm theo thứ tự | Va chạm theo giờ cố định, M3 / M5 | Thời gian tăng thêm / tổng thời gian dừng, M3 / M5 | Makespan có trễ / không trễ | Sum of costs có trễ, M5 / M3 |
|---|---|---|---|---|---|
| p = 0,5, d_max = 5 s (E11) | 0 | 20,0% / 19,3% | 1,23 / 1,12 | ×1,004 | 0,896 |
| p = 0,5, d_max = 20 s (E10, mức chính) | 0 | 24,6% / 23,4% | 1,37 / 1,34 | ×1,018 | 0,898 |
| p = 0,5, d_max = 60 s (E12) | 0 | 30,3% / 25,3% | 1,64 / 1,71 | ×1,07–1,08 | 0,907 |
| p = 1, d_max = 20 s (E13) | 0 | 32,8% / 31,2% | 1,34 / 1,27 | ×1,035 | 0,898 |

Cột "thời gian tăng thêm / tổng thời gian dừng" so phần sum of costs tăng thêm khi chạy theo thứ tự với tổng thời gian các robot tự dừng. Giá trị trên 1 nghĩa là trễ của một robot lan sang các robot phải chờ nó.

- Ở mọi mức trễ, chạy theo thứ tự không va chạm; khoảng cách nhỏ nhất vẫn là 0,5986 m.
- Chạy theo giờ cố định va chạm ở 19–33% số lần chạy, tăng theo mức trễ. Ngay cả trễ nhỏ (tối đa 5 s) cũng gây va chạm ở 1/5 số lần chạy.
- Trễ lan sang robot khác nhưng không bùng nổ: mỗi giây dừng làm tổng thời gian tăng 1,1–1,7 giây.
- Lợi thế của M5 gần như không đổi theo mức trễ (sum of costs ×0,90–0,91).
- Khi trễ lớn (60 s), M5 va chạm theo giờ cố định ít hơn M3 rõ hơn (25,3% so với 30,3%), vì có ít vùng chung để va vào. Dù vậy, chạy theo giờ cố định vẫn không an toàn với cả hai.

[Hình: `docs/figures/sim_delays_m3_flappy_10_gap4_142.gif`, cùng các lần dừng, chạy theo thứ tự và theo giờ cố định; có một va chạm ở khe dưới.]

### 8.6. Thứ tự bằng tìm kiếm cục bộ (E14, E15)

**Bảng 8.5.** Kế hoạch sau tìm kiếm cục bộ so với thứ tự ban đầu (map 0, 2, 3, 4; tối đa 300 lần lập lịch; trên 10.214 cặp kịch bản như bảng 8.1). Excel (P2_GhepCap) tính trên mọi lần chạy có kế hoạch của từng phương pháp (M3 10.494, M5 10.619), nên số hơi khác: M3 chờ 0,727, sum of costs 0,956, makespan 0,971; M5 0,659, 0,988, 0,993.

| Sau / trước | M3 | M5 |
|---|---|---|
| Tổng thời gian chờ | 0,723 [0,715; 0,731] | 0,659 [0,647; 0,670] |
| Sum of costs | 0,958 [0,956; 0,959] | 0,989 [0,988; 0,989] |
| Makespan | 0,973 [0,971; 0,974] | 0,994 [0,993; 0,994] |
| Sum of costs khi N = 2 / 4 / 8 / 16 | 0,998 / 0,990 / 0,963 / 0,942 | 0,999 / 0,997 / 0,992 / 0,983 |

- Với M3, tìm kiếm lợi nhất ở flappy (sum of costs ×0,92–0,94) và ít nhất ở rooms và blobs (×0,97–0,98).
- **Giới hạn 300 lần chưa đủ khi N = 16.** Ở N = 16, 1045 lần chạy M3 chạm giới hạn. Chạy lại map_0 với 1000 lần (E15), sum of costs của M3 ở N = 16 giảm thêm từ ×0,937 xuống ×0,908; với N ≤ 8 gần như không đổi.
- Sau khi cả hai cùng được tìm kiếm, M5 / M3: thời gian chờ 0,176, makespan 0,940 (0,832 khi N = 16), sum of costs 0,925. Khoảng cách hẹp lại, nhưng M5 vẫn tốt hơn rõ.
- **Lập đường tốt quan trọng hơn đổi thứ tự.** M3 sau tìm kiếm vẫn kém M5 chưa tìm kiếm: tìm kiếm rút makespan của M3 còn ×0,973, trong khi M5 so với M3 là ×0,920.
- Hai cải tiến cộng được với nhau: M5 cộng tìm kiếm là tốt nhất.

### 8.7. Thảo luận giai đoạn 2

- **Vùng ngắn hơn chuyển thành thời gian chờ ít hơn.** Giai đoạn 1 không giảm được số cặp robot có xung đột (RQ3), nhưng giai đoạn 2 cho thấy điều đó không quan trọng bằng: điều quyết định thời gian chờ là robot đi chung bao lâu, không phải có gặp nhau hay không.
- **Đồ thị phụ thuộc là phần giữ an toàn**, kể cả khi robot chạy lệch kế hoạch. Phần lập đường (I1) và thứ tự (tìm kiếm cục bộ) chỉ quyết định kế hoạch nhanh hay chậm.
- **Giới hạn của mô hình:**
  - robot đi mọi hướng, không gia tốc. Robot vi sai phải quay tại chỗ ở góc và tăng giảm tốc, nên makespan sẽ lớn hơn; chưa kiểm tỉ số M5 / M3 còn giữ không;
  - đường cố định từ giai đoạn 1;
  - trễ chỉ là một lần dừng mỗi robot; chưa xét robot hỏng hẳn hay vật cản mới;
  - tìm kiếm cục bộ là leo đồi có giới hạn; khi N = 16 chưa hội tụ.

---

## 9. Toàn bộ code đã thêm và sửa

Mọi thay đổi nằm trên nhánh `multi-path-planning`; xem bằng `git diff main..multi-path-planning`. Nguyên tắc:
- mọi thay đổi vào thuật toán nằm sau một cờ hoặc khoá JSON, **mặc định giữ hành vi gốc**;
- bản reproduce single robot trên nhánh `main` không bị đụng;
- mỗi lần thêm hoặc sửa đều ghi vào HUONG_DAN, mục 7.1, kèm lý do, cách kiểm, ngày và người quyết.

"Nhóm" là quyết định trong thiết kế giai đoạn 1 (04/11); "người dùng giao" là việc người làm đồ án giao; "Claude tự quyết" là quyết định khi được giao làm liên tục, đã được đồng ý giữ.

### 9.1. Sửa trong file của code gốc

| File | Sửa gì | Vì sao | Mặc định | Ngày, ai quyết |
|---|---|---|---|---|
| `sampler.h` | `setSeed(seed)` | Chạy lại được đúng một lần chạy; các phương pháp dùng cùng dãy số | Không gọi thì vẫn `random_device` | 04/11, nhóm |
| `brrt.h` | `set_seed`; `set_time_limit` (cứ 64 vòng xem đồng hồ đơn điệu); `kd_free` hai cây; bỏ vẽ khi `vis_ptr_` rỗng | Seed như trên; `search_time_` trước đây được đọc mà không dùng; mỗi lần `plan` rò bộ nhớ; node đa robot không vẽ | Giới hạn 0 = không giới hạn | 04/11, nhóm |
| `SOF_brrt_simple_case3.h` | (1) `set_seed`: `mt19937` lấy seed + số lần gọi. (2) `set_time_limit`. (3) `kd_free` | Như `brrt.h` | Như `brrt.h` | 04/11, nhóm |
| `SOF_brrt_simple_case3.h` | (4) I1, tia: `shootRays` tính `soft_len` | Lái lấy mẫu khỏi đường cũ (mục 5.10) | Chỉ khi có trường mềm và `soft_cost` > 0 | 29/11, người dùng giao |
| `SOF_brrt_simple_case3.h` | (5) I1, APF: `softPush` cuối `heuristicSteer` | Như trên | Chỉ khi có trường mềm và `soft_push` > 0 | 29/11, người dùng giao |
| `SOF_brrt_simple_case3.h` | (6) `soft_push_safe` | Lực đẩy vào tường làm phí vòng lặp (E4) | Bật, chỉ có tác dụng khi I1 bật | 29/11, Claude tự quyết |
| `testcase.h` | Đọc, ghi khoá `seed`, `soft_cost`, `soft_push`, `soft_radius`, `soft_push_safe`, `soft_fallback`, `soft_time_limit` | Chỉnh bằng file JSON; file kết quả ghi lại cấu hình | `seed` −1, `soft_*` 0, `soft_push_safe` true, `soft_fallback` false: tức là tắt | 04/11, 29/11, 30/11 |
| `brrt_simple_case1.h`, `goal_bias_brrt.h` | `set_seed` | Để `test_planner` đặt seed cho mọi planner | Không seed = ngẫu nhiên | 04/11, nhóm |
| `test_planner.cpp` | Nếu JSON có `seed` ≥ 0 thì đặt seed | Chạy lại được thí nghiệm single robot | Không có khoá thì như cũ | 04/11, nhóm |
| `occ_map.h`, `occ_map.cpp` | `inflateXY`, `saveBase`/`restoreBase`, `blockDisc`, `blockPath`, `connectedXY` | A0, A1, M4 (mục 5.5) | Hàm mới, code cũ không gọi | 04/11, nhóm |
| `CMakeLists.txt` | Thêm `multi_robot_node`, `recompute_multi_zones`, `test_multi_zones`, `test_multi_shortcut`, `test_multi_soft` | Build code mới | Chương trình cũ không đổi | 04–29/11 |
| `generate_dataset.py`, `dataset_map_generator.py` | `--gap-width` | Sinh bản đồ khe hẹp | 20, như cũ | 04/11, nhóm |

### 9.2. Code C++ mới

| File | Làm gì | Bật bằng | Mục |
|---|---|---|---|
| `src/multi_robot_node.cpp`, `launch/multi_robot.launch` | Node đa robot: `tick` (nới, lưu bản đồ, tạo trường mềm), `runAll` (đọc kịch bản, chạy xen kẽ, ghi JSON), `runOne` (các mode), `plan` (gọi planner, rút gọn, fallback), `seedFor`, `blockOtherEndpoints`, `selfTest` | Chạy node; `test_planner` không đổi | 5.5, 5.6 |
| `multi/path_utils.h` | Độ dài, góc quay, `resample` giữ đỉnh, đổi sang XY | Luôn dùng | 5.7 |
| `multi/conflict_zones.h` | `findConflictZones`, `vertexGuard`, `summarizeZones` | Luôn dùng | 5.7 |
| `multi/shortcut.h` | `shortcutPath`, `shortcutPathIndexed`, `segmentFreeXY` | Cờ `shortcut` | 5.9 |
| `multi/soft_field.h` | `SoftField`: lưới 0,25 m, `addPath`, `weight`, `away`, `weightedLength` | Mode `aware` | 5.10 |
| `src/recompute_multi_zones.cpp` | Tính lại vùng trên đường đã lưu | Chạy tay | 6.5 |
| `test/test_multi_zones.cpp`, `test_multi_shortcut.cpp`, `test_multi_soft.cpp` | Kiểm thử đơn vị | Chạy tay | 5.12 |
| `config/multi_aware.json` | Cấu hình I1 đã chọn (c10_p2_r0.6, safe, fallback) | `--config` | 5.10 |
| `config/multi_canary.json` | 15 kịch bản đo tốc độ máy | `--canary` | 6.1 |
| `multi_check_native.cpp` | Đo khoảng cách đoạn–đoạn bằng C++ cho bộ kiểm tra | `--native-library` | 5.8 |

### 9.3. Script Python mới

**Giai đoạn 1: sinh, chạy, kiểm tra**

| File | Làm gì |
|---|---|
| `multi_common.py` | Hàm dùng chung: đọc bản đồ `.pcd`, dựng lưới 2D, nới, gán nhãn vùng liên thông. Viết riêng, không dùng `OccMap`, để bộ sinh kịch bản và bộ kiểm tra có một cài đặt hình học thứ hai độc lập |
| `generate_multi_scenarios.py` | Sinh kịch bản (mục 5.4) |
| `run_multi_experiments.py` | Chạy mỗi bản đồ một lần `roslaunch`; tuỳ chọn `--methods`, `--shortcut`, `--order`, `--map-ids`, `--canary`, `--separated-max-n`, giới hạn thời gian; bỏ qua bản đồ đã xong |
| `check_multi_paths.py` | Kiểm tra độc lập (mục 5.8) |
| `check_multi_map.py` | So các hàm bản đồ C++ với bản Python |
| `validate_multi_check_native.py` | Đối chiếu bản C++ của bộ kiểm tra với NumPy |

**Giai đoạn 1: phân tích, lưu trữ**

| File | Làm gì |
|---|---|
| `analyze_multi.py` | Bảng nhanh theo môi trường (thăm dò) |
| `report_multi_results.py` | Bảng M0–M4, CI bootstrap, năm hình (E2) |
| `analyze_shortcut.py` | Bảng I3 trước/sau (E3) |
| `analyze_aware.py`, `analyze_aware_sweep.py`, `aware_cost_split.py` | Bảng RQ3; bảng quét tham số; tách thời gian thành số vòng × thời gian mỗi vòng |
| `plot_multi_paths.py` | Vẽ một lần chạy: bản đồ, đường, vùng |
| `archive_multi_results.py` | Nén và khôi phục dữ liệu thô trong Git |

**Giai đoạn 2**

| File | Làm gì |
|---|---|
| `coordinate_multi.py` | Toàn bộ giai đoạn 2 (mục 7.9) |
| `analyze_rq5.py` | Bảng ghép cặp M5 / M3, độ nhạy, tìm kiếm cục bộ |
| `animate_multi_plan.py` | GIF hai khung cùng đồng hồ; dùng đúng các bước và số ngẫu nhiên của `coordinate_multi.py` |
| `rviz_multi_plan.py`, `rviz/multi_plan.rviz` | Phát lại kế hoạch trên RViz; robot đúng kích thước, quầng 4 m để nhìn từ xa |

**Tổng hợp kết quả**

| File | Làm gì |
|---|---|
| `build_results_xlsx.py` (09/12) | Đọc mọi thư mục kết quả của E1–E15, tạo file Excel thống kê (mục 12) |

### 9.4. Các cờ và khoá cấu hình mới, tóm tắt

| Ở đâu | Cờ / khoá | Mặc định | Tác dụng |
|---|---|---|---|
| JSON tham số | `seed` | −1 | Seed cố định |
| JSON tham số | `soft_cost`, `soft_push`, `soft_radius` | 0 | Tham số I1 |
| JSON tham số | `soft_push_safe` | true | Bỏ lực đẩy vào vật cản |
| JSON tham số | `soft_fallback` | false | Lập lại không trường mềm khi thất bại |
| JSON tham số | `soft_time_limit` | 0 | Giới hạn ngắn cho lần có trường mềm (không dùng) |
| `multi_robot.launch` | `methods`, `shortcut`, `order`, `time_limit_call`, `time_limit_total`, `separated_max_n`, `trials`, `seed`, `path_trials` | | Như tên |
| `coordinate_multi.py` | `--eps`, `--v-max`, `--dt`, `--check`, `--repair`, `--max-tries`, `--delay-p`, `--delay-max`, `--improve`, `--objective`, `--max-evals`, `--seed` | 0,2; 1; 0,05; tắt; flip+priority; 200; 0; 20; none; sum; 300; 1 | Mục 7 |

---

## 10. Quy trình chạy lại từ đầu

Chạy trong WSL Ubuntu-20.04, ROS Noetic. Workspace build ở `~/hgb_multi` (giai đoạn 1) hoặc `~/hgb_i1` (I1); dataset ở `/home/huy/rrt/dataset_maps_200x200`; kết quả ở `~/rrt_results/multi`.

**Bước 0: kiểm tra đồng hồ và build.**
```
systemctl is-enabled systemd-timesyncd        # phải là "masked"
source /opt/ros/noetic/setup.bash
cd ~/hgb_multi && catkin_make -DCMAKE_BUILD_TYPE=Release && source devel/setup.bash
rosrun path_finder test_multi_zones && rosrun path_finder test_multi_shortcut && rosrun path_finder test_multi_soft
```

**Bước 1: sinh bản đồ khe hẹp** (một lần):
```
python3 generate_dataset.py --types flappy rooms --fills 0.1 --gap-width 2      # rồi 4, 6
```

**Bước 2: sinh kịch bản** (mặc định đủ 15 môi trường × 5 bản đồ × 5 loại × N = 2, 4, 8, 16 × 10):
```
python3 generate_multi_scenarios.py --out ~/rrt_results/multi/full/scenarios
```

**Bước 3: chạy giai đoạn 1.** Ví dụ E2 và E9:
```
# E2: baseline 75 bản đồ, M0–M4 (đúng lệnh trong ~/rrt_results/multi/full/run_full.sh;
# script này còn kiểm tra tốc độ đồng hồ trước khi chạy). E2 chạy trước khi có --canary.
F=~/rrt_results/multi/full
python3 -u run_multi_experiments.py --scenarios $F/scenarios --maps 5 --trials 1 --separated-max-n 8 \
    --time-limit-call 5 --time-limit-total 60 --out $F/results

# E9: M3 và M5 + fallback, rút gọn, bỏ map_1
python3 -u run_multi_experiments.py --scenarios $F/scenarios --trials 1 \
    --methods fconnect+reserve,fconnect+aware --shortcut --map-ids 0 2 3 4 \
    --config src/path_finder/config/multi_aware.json --canary src/path_finder/config/multi_canary.json \
    --canary-tolerance 0.30 --out ~/rrt_results/multi/i1_rq3_fb/results
```
Quét tham số I1 (E4, E5): `docs/data/i1_sweep/run_i1_sweep.sh`, `run_i1_sweep2.sh`.

**Bước 4: kiểm tra độc lập:**
```
g++ -O3 -std=c++11 -shared -fPIC multi_check_native.cpp -o build/multi_check_native.so    # một lần, tuỳ chọn
python3 -u check_multi_paths.py $F/results --scenarios $F/scenarios --native-library build/multi_check_native.so --progress
```
Với dữ liệu trước 22/11: chạy `recompute_multi_zones` trước, rồi kiểm tra trên thư mục `results_rezoned`.

**Bước 5: bảng giai đoạn 1:**
```
python3 report_multi_results.py ~/rrt_results/multi/full/analysis/results_rezoned --out docs/data/multi_full_rezoned
python3 analyze_shortcut.py ...;  python3 analyze_aware.py ...
```

**Bước 6: giai đoạn 2** (mỗi bản đồ một tiến trình, chạy song song được):
```
python3 coordinate_multi.py ~/rrt_results/multi/i1_rq3_fb/results/<env>/map_<m>_result.json \
    --check --delay-p 0.5 --delay-max 20 --out ~/rrt_results/multi/rq5/<env>_map_<m>.jsonl
python3 analyze_rq5.py ~/rrt_results/multi/rq5 --out docs/data/rq5
```

**Bước 7: file Excel tổng hợp:**
```
python3 build_results_xlsx.py --root ~/rrt_results/multi --out docs/data/KET_QUA_TONG_HOP.xlsx
```

**Bước 8: xem trên RViz:** HUONG_DAN, mục 7, "Xem mô phỏng trên RViz".

---

## 11. Kết luận, giới hạn và hướng mở

### 11.1. Kết luận

1. **RRT-FConnect dùng được cho N robot có kích thước** mà không sửa thuật toán: nới vật cản và chặn ô trên bản đồ là đủ, vì planner chỉ hỏi bản đồ qua `isStateValid`. So với RRT-Connect, nó lập nhanh hơn 10% và đường ngắn hơn 2%, nhưng không ít chồng chéo hơn (RQ1).
2. **Giữ chỗ điểm đầu, đích gần như miễn phí** (+1,5% thời gian) và loại hẳn loại vùng gây vô nghiệm ở giai đoạn 2 (RQ2).
3. **Tách hẳn đường không khả thi khi N tăng** (success 10% với N = 8); nên cho đường đi gần nhau rồi phối hợp (RQ4).
4. **I3 rút gọn** đường 17% và giảm số vùng một nửa với chi phí không đáng kể.
5. **I1 cắt độ dài vùng còn một nửa** với đường dài thêm 2,4%, giữ success nhờ fallback, đổi lại thời gian lập ×1,9 (RQ3).
6. **Ở giai đoạn 2, đường của I1 cho thời gian chờ còn 1/5, makespan −8% (−20% khi N = 16)**, và ít deadlock hơn 3,8 lần (RQ5). Phần thời gian lập thêm được bù nhiều lần khi N ≥ 8.
7. **Thực thi theo thứ tự an toàn khi robot bị trễ** ở mọi mức trễ đã thử, trong khi chạy theo giờ cố định va chạm ở 19–33% số lần chạy.

### 11.2. Giới hạn

- 1 lần chạy mỗi kịch bản; biến thiên đến từ 200 kịch bản mỗi bản đồ, không từ seed.
- I3, I1 đánh giá trên một phần bản đồ (I3: map_0; I1: map 0, 2, 3, 4), không đủ 75.
- Lưới 0,5 m buộc dùng robot nhỏ và bỏ ba môi trường 40%; kết quả không so trực tiếp được với single robot (robot dạng điểm).
- Thời gian lập và success phụ thuộc tốc độ laptop; đã giảm ảnh hưởng bằng chạy xen kẽ và canary, không loại hết.
- Mô hình giai đoạn 2 không có gia tốc, robot đi mọi hướng; trễ chỉ là một lần dừng.

### 11.3. Hướng mở

- Trường mềm yếu đi ở khe một lối (biết trước từ bản đồ), thay cho fallback tốn thời gian.
- Robot vi sai và gia tốc ở giai đoạn 2; kiểm tra trong Gazebo.
- Tìm kiếm thứ tự tốt hơn leo đồi khi N = 16 (giới hạn lớn hơn, hoặc tìm kiếm có khởi động lại).
- Lập lại đường cho một robot khi ràng buộc điểm đầu, đích ngược nhau (chưa gặp trong thí nghiệm).

---

## 12. Phụ lục: file Excel

File [data/KET_QUA_TONG_HOP.xlsx](data/KET_QUA_TONG_HOP.xlsx), tạo bằng `build_results_xlsx.py` (mục 10, bước 7). Mọi số đọc thẳng từ dữ liệu thô trong `~/rrt_results/multi`.

| Sheet | Nội dung | Một dòng là |
|---|---|---|
| `00_Doc_truoc` | Cách đọc, quy ước, nghĩa các cột (tóm tắt mục 4) | |
| `01_Thi_nghiem` | Danh sách E1–E15: ngày, mục đích, dữ liệu, cấu hình, thư mục, số lần chạy | Một thí nghiệm |
| `P1_ThanhCong` | Số lần chạy, success, từng loại thất bại, trung vị thời gian, độ dài, số vùng, độ dài vùng, chồng chéo; số lần bỏ giữ chỗ, số lần fallback | Thí nghiệm × phương pháp × nhóm |
| `P1_GhepCap` | Tỉ số ghép cặp kèm CI 95% cho 9 chỉ số: M1/M0, M2/M0, M3/M1, M3/M2, M4/M3 (E1, E2); M5/M3 (E6–E9); sau/trước rút gọn (E3) | So sánh × nhóm |
| `P1_Sweep` | Mỗi cấu hình I1 so với `base` cùng môi trường | Thí nghiệm × cấu hình × môi trường |
| `P2_TongHop` | Kế hoạch, deadlock, cách gỡ, makespan, sum of costs, chờ; va chạm theo từng cách chạy và mức trễ; tìm kiếm cục bộ | Phương pháp × nhóm |
| `P2_GhepCap` | M5/M3 ghép cặp; sau/trước tìm kiếm cục bộ (300 và 1000) | So sánh × nhóm |
| `P1_LanChay` | Mọi lần chạy giai đoạn 1 của E1–E9 | Kịch bản × phương pháp × trial |
| `P2_LanChay` | Mọi lần chạy giai đoạn 2 (E10), nối các mức trễ E11–E13 và tìm kiếm cục bộ E14, E15 | Kịch bản × phương pháp × trial |

"Nhóm" là một trong: tất cả; theo N; theo môi trường; theo loại kịch bản; theo bản đồ. Đối chiếu Excel với báo cáo:
- CI trong Excel được tính lại bằng bootstrap với seed cố định, nên có thể lệch vài phần nghìn.
- Số cặp của E2 trong Excel lớn hơn bảng 6.2 khoảng 0,1% (ví dụ M1 / M0: 11.960 so với 11.949), có thể vì bảng 6.2 lấy từ bảng ngày 16/11, khi 24 lần chạy thiếu vùng còn bị tính là thất bại. Giá trị tỉ số trùng tới chữ số thứ ba.
- Bảng tìm kiếm cục bộ: xem ghi chú dưới bảng 8.5.

Đã đối chiếu ngày 09/12: success của E2, E9; tỉ số ghép cặp của E2, E3, E6–E9; deadlock, cách gỡ và M5 / M3 của giai đoạn 2 đều khớp với báo cáo.

---

## 13. Tài liệu tham khảo

Giữ đúng số của HUONG_DAN, mục 11 (danh sách đủ ở đó). Các tài liệu được dẫn trong báo cáo này:

1. R. Stern et al., *Multi-Agent Pathfinding: Definitions, Variants, and Benchmarks*, SoCS 2019.
2. J. Hopcroft, J. Schwartz, M. Sharir, *On the Complexity of Motion Planning for Multiple Independent Objects; PSPACE-Hardness of the "Warehouseman's Problem"*, 1984.
3. P. Spirakis, C. Yap, *Strong NP-hardness of moving many discs*, IPL 19(1), 1984.
4. J. Yu, S. LaValle, *Structure and Intractability of Optimal Multi-Robot Path Planning on Graphs*, AAAI 2013.
6. T. Q. Chi, V. Q. Huy, L. H. Trang, *RRT-FConnect: Fast Bidirectional Path Planning in Cluttered and Narrow-Passage Environments*, PRICAI 2026.
7. K. Kant, S. Zucker, *Toward efficient trajectory planning: the path-velocity decomposition*, IJRR 1986.
9. S. Leroy, J.-P. Laumond, T. Siméon, *Multiple Path Coordination for Mobile Robots: A Geometric Algorithm*, IJCAI 1999.
12. F. Pecora, H. Andreasson, M. Mansouri, V. Petkov, *A Loosely-Coupled Approach for Multi-Robot Coordination, Motion Planning and Control*, ICAPS 2018.
13. W. Hönig, S. Kiesel, A. Tinka, J. Durham, N. Ayanian, *Persistent and Robust Execution of MAPF Schedules in Warehouses*, IEEE RA-L 4(2), 2019.
16. A. Berndt, N. van Duijkeren, L. Palmieri, T. Keviczky, *A Feedback Scheme to Reorder a Multi-Agent Execution Schedule by Persistently Optimizing a Switchable Action Dependency Graph*, arXiv 2020.
18. M. Erdmann, T. Lozano-Pérez, *On Multiple Moving Objects*, Algorithmica 2, 1987.
19. M. Bennewitz, W. Burgard, S. Thrun, *Finding and optimizing solvable priority schemes for decoupled path planning techniques for teams of mobile robots*, RAS 2002.
20. M. Čáp, P. Novák, A. Kleiner, M. Selecký, *Prioritized Planning Algorithms for Trajectory Coordination of Multiple Mobile Robots*, IEEE T-ASE 12(3), 2015.
31. K. Solovey, O. Salzman, D. Halperin, *Finding a needle in an exponential haystack: Discrete RRT for exploration of implicit roadmaps in multi-robot motion planning*, IJRR 35(5), 2016.
32. R. Shome et al., *dRRT\*: Scalable and Informed Asymptotically-Optimal Multi-Robot Motion Planning*, Autonomous Robots 44, 2020.
33. G. Wagner, M. Kang, H. Choset, *Probabilistic path planning for multiple robots with subdimensional expansion*, ICRA 2012.
35. G. Sharon, R. Stern, A. Felner, N. Sturtevant, *Conflict-based search for optimal multi-agent pathfinding*, AIJ 219, 2015.
36. J. Kottinger, S. Almagor, M. Lahijanian, *Conflict-Based Search for Multi-Robot Motion Planning with Kinodynamic Constraints*, IROS 2022.
40. J. Kuffner, S. LaValle, *RRT-Connect: An efficient approach to single-query path planning*, ICRA 2000.
41. V. Polishchuk, J. S. B. Mitchell, *Thick non-crossing paths and minimum-cost flows in polygonal domains*, SoCG 2007.
43. S. A. Amiri, A. Golshani, S. Kreutzer, S. Siebertz, *Vertex Disjoint Paths in Upward Planar Graphs*, arXiv 2013.
44. E. Rosenberg, *A New Iterative Supply/Demand Router with Rip-Up Capability for Printed Circuit Boards*, DAC 1987.
45. R. Nair, *A Simple Yet Effective Technique for Global Wiring*, IEEE TCAD 1987.
46. L. McMurchie, C. Ebeling, *PathFinder: A Negotiation-Based Performance-Driven Router for FPGAs*, FPGA 1995.
