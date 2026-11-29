# How To Run Code

Ubuntu 20.04 + ROS Noetic (Windows: WSL2). Mọi lệnh chạy trong terminal WSL.
Giải thích code và paper: [docs/HUONG_DAN_RRT-FConnect.md](HUONG_DAN_RRT-FConnect.md).

## Tình hình (28/10/2026)

Mục tiêu: reproduce RRT-FConnect, tức là chạy tham số Table 1 rồi so với Table 2 của paper.

- [x] Môi trường, build, RViz
- [x] Dataset: 12 môi trường, 60 bản đồ (file `dataset_maps_200x200.tar.gz` trong repo)
- [x] Code thí nghiệm hàng loạt, đã gộp vào `main`. Những chỗ sửa so với code gốc: mục 6 của [HUONG_DAN_RRT-FConnect.md](HUONG_DAN_RRT-FConnect.md)
- [x] Chạy đầy đủ và so với Table 2: [docs/KET_QUA_REPRODUCE.md](KET_QUA_REPRODUCE.md). Với code gốc: độ dài đường đi và số node khớp; thời gian và số vòng lặp chưa khớp.
- [x] Quét nguyên nhân, sửa theo paper (kho 100 cặp, k-NN chính xác, R_max = 5, không bỏ mẫu nằm trong vật cản, APF luôn áp): cấu hình [paper_table1_final.json](../src/path_finder/config/paper_table1_final.json)
- [x] Số vòng lặp ở Highly/Narrow cao gấp khoảng 2 lần paper: nguyên nhân chính là code bỏ mẫu nằm trong vật cản (H9 trong KET_QUA_REPRODUCE.md)
- [x] Lỗi đo thời gian: đồng hồ của WSL bị chỉnh nhảy +1,4 s mỗi khoảng 34 s. Planner giờ đo bằng đồng hồ đơn điệu; máy chạy thí nghiệm phải sửa đồng hồ (mục 2b)
- [x] Chạy lại sạch mọi thí nghiệm có số liệu thời gian, gồm cả EBi-RRT trên flappy/rooms (lần 9 trong [KET_QUA_REPRODUCE.md](KET_QUA_REPRODUCE.md)). Với cấu hình cuối, mọi kết luận của Table 2 đều tái hiện được; cách chạy lại ở mục 6
- [ ] Multi-Robot, hai giai đoạn: path planning trên bản đồ tĩnh (đang làm, cách chạy ở mục 7), rồi phối hợp. Định hướng và bảng theo dõi trong [docs/HUONG_DAN_MULTI_ROBOT.md](HUONG_DAN_MULTI_ROBOT.md)

Người mới: mục 1 → 2 → 2b → 3 → 4 → 5 (chạy thử).

## 1. Cài đặt

```powershell
wsl --install -d Ubuntu-20.04          # PowerShell, bỏ qua nếu đã có
```
```bash
# ROS Noetic, bỏ qua nếu đã có /opt/ros/noetic
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
sudo apt install -y curl
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo apt update && sudo apt install -y ros-noetic-desktop-full

sudo apt install -y ros-noetic-pcl-ros ros-noetic-interactive-markers libeigen3-dev nlohmann-json3-dev git
```

## 2. Clone và build

Clone vào `~`, không clone vào `/mnt/c` (symlink hỏng, build báo `Parse error`).

```bash
cd ~ && git clone https://github.com/Bong142D/heuristic-guided-BiRRT.git
cd ~/heuristic-guided-BiRRT
chmod +x src/map_gen/map_generator/scripts/*.py
sudo mkdir -p /home/huy/rrt && sudo chown $USER /home/huy/rrt
source /opt/ros/noetic/setup.bash && catkin_make
```

Mỗi terminal mới:
```bash
source /opt/ros/noetic/setup.bash && source ~/heuristic-guided-BiRRT/devel/setup.bash
```

Cập nhật code: `git pull && catkin_make`.
Tham số mặc định: [src/path_finder/config/paper_table1.json](../src/path_finder/config/paper_table1.json) (Table 1).

## 2b. Đồng hồ WSL (làm một lần, trước khi đo thời gian)

Nếu WSL bật systemd, `systemd-timesyncd` giằng co với cơ chế đồng bộ giờ của Hyper-V. Hậu quả: đồng hồ bị chỉnh chậm vài phần trăm, rồi nhảy +1,4 s mỗi khoảng 34 s (chi tiết trong [KET_QUA_REPRODUCE.md](KET_QUA_REPRODUCE.md), mục "Lỗi đồng hồ đo").

Kiểm tra (chạy 5 giây):
```bash
python3 -c "import time;m,r=time.monotonic(),time.clock_gettime(time.CLOCK_MONOTONIC_RAW);time.sleep(5);print('lech {:+.3f}%'.format(((time.monotonic()-m)/(time.clock_gettime(time.CLOCK_MONOTONIC_RAW)-r)-1)*100))"
```

Nếu lệch quá ±0.1% thì sửa như sau:
```bash
sudo systemctl mask --now systemd-timesyncd   # WSL đã được Hyper-V đồng bộ giờ
```
Sau đó chạy `wsl --shutdown` trong PowerShell rồi mở lại terminal WSL, để kernel khởi động lại với tốc độ đồng hồ mặc định. Muốn bật lại timesyncd: `sudo systemctl unmask systemd-timesyncd`.

Lưu ý: `systemctl stop` không đủ, vì WSL tự khởi động lại distro khi không còn terminal nào mở, và systemd sẽ chạy lại timesyncd.

## 3. Chạy tương tác

```bash
roslaunch path_finder rviz.launch                # terminal 1
roslaunch path_finder test_planners.launch       # terminal 2, tự sinh bản đồ random forest
```
- Đợi terminal 2 in `glb occ set`.
- Đặt goal: trong RViz chọn Goal3DTool (phím `g`), click rồi thả. Nên chọn gần tâm bản đồ.
- Hoặc đặt goal bằng lệnh:
  ```bash
  rostopic pub -1 /goal geometry_msgs/PoseStamped '{header: {frame_id: "map"}, pose: {position: {x: 30, y: 20, z: 0}, orientation: {w: 1}}}'
  ```
- Dòng kết quả của RRT-FConnect: `[SOFBRRTOpitmize*] Case3 final path len`.
- Chạy từng bước: thêm `sof_brrt_step_mode:=true`, rồi bấm NEXT STEP trong RViz.
- Dùng bản đồ dataset thay cho random forest: thêm `map_file:=/home/huy/rrt/dataset_maps_200x200/blobs_10/map_0.pcd`.

## 4. Dataset

Bộ bản đồ của nhóm nằm sẵn trong repo: 12 môi trường (blobs, narrow, flappy, rooms × 10/20/40%), mỗi môi trường 5 bản đồ. Bản chia sẻ ngày 23/10 chỉ có blobs/narrow (giống hệt bản này), nên ai đã dùng bản đó thì giải nén lại để có thêm flappy/rooms.
```bash
tar -xzf ~/heuristic-guided-BiRRT/dataset_maps_200x200.tar.gz -C /home/huy/rrt
```

Tự sinh thì bản đồ sẽ khác bộ của nhóm (generator không cố định seed), nên không dùng để reproduce được. Bản đồ đã có thì được bỏ qua:
```bash
roscore                                          # terminal 1
cd ~/heuristic-guided-BiRRT && python3 generate_dataset.py   # terminal 2: tất cả loại
python3 generate_dataset.py --types flappy rooms --fills 0.1 0.2 0.4   # chỉ flappy/rooms, khoảng 15 phút
```

Mỗi bản đồ gồm `map_i.pcd` và `map_i_scenarios.json` (20 cặp start/goal).

Bản đồ khe hẹp cho phần đa robot (flappy_10, rooms_10 với khe 2, 4, 6 m) nằm ở file riêng, giải nén vào cùng thư mục:
```bash
tar -xzf ~/heuristic-guided-BiRRT/dataset_maps_gap.tar.gz -C /home/huy/rrt
```
Tự sinh bằng `python3 generate_dataset.py --types flappy rooms --fills 0.1 --gap-width 4`. Mặc định 20 m giữ nguyên các bản đồ cũ.

## 5. Thí nghiệm hàng loạt

```bash
cd ~/heuristic-guided-BiRRT

# chạy thử, vài giây
python3 run_dataset_experiments.py --envs blobs_10 --maps 1 --max-scenarios 2 --trials 2 --out ~/rrt_results/quicktest
python3 analyze_results.py ~/rrt_results/quicktest

# đầy đủ (code gốc): blobs_10/20/40 + narrow_10, 5 bản đồ × 20 cặp × 10 lần; khoảng nửa giờ
python3 run_dataset_experiments.py --trials 10 --out ~/rrt_results/full
python3 analyze_results.py ~/rrt_results/full
```
- Chạy lại cùng `--out` thì bản đồ nào đã xong sẽ được bỏ qua.
- Bản đồ báo `FAILED` thì xem log `<out>/<env>/map_i.log`.
- `--config src/path_finder/config/paper_table1_final.json`: RRT-FConnect gần paper nhất (bảng kết quả ở lần 9 của KET_QUA_REPRODUCE.md). `paper_table1_fixed.json` là bản sửa trước đó (lần 3). Mặc định `paper_table1.json` giữ nguyên code gốc (lần 1).
- `--envs ... flappy_10 rooms_20 ...`: chạy thêm môi trường. `--baselines brrt`: chỉ chạy RRT-Connect bên cạnh RRT-FConnect (bỏ `gb`, `ebi`).

Quét biến thể của RRT-FConnect (danh sách trong `VARIANTS` của [sweep_fconnect.py](../sweep_fconnect.py)):
```bash
python3 sweep_fconnect.py --variants orig paper_explore --trials 3 --out ~/rrt_results/sweep
python3 sweep_fconnect.py --summary-only --variants orig paper_explore --out ~/rrt_results/sweep
```

Kiểm tra thời gian bị nhiễu (máy ngủ, WSL khựng, đồng hồ nhảy) rồi chạy lại đúng các map đó. Một lần chạy bị đánh dấu khi thời gian mỗi vòng lặp của nó gấp ≥ 3 lần các lần chạy có số vòng lặp tương đương trên cùng map, thời gian mỗi node cũng gấp ≥ 3 lần các lần chạy có số node tương đương, và phần dư đủ làm lệch trung bình của map ≥ 2%. Điều kiện về node để bỏ qua các lần chạy mọc cây lớn bất thường: chúng chậm thật, không phải bị nhiễu.
```bash
python3 check_timing.py ~/rrt_results/full            # liệt kê lần chạy bị nhiễu
python3 check_timing.py ~/rrt_results/full --delete   # xoá kết quả các map đó
python3 run_dataset_experiments.py --trials 10 --out ~/rrt_results/full   # cùng lệnh cũ: chỉ chạy lại map đã xoá
```

Gộp một thuật toán chạy riêng (ví dụ EBi-RRT chạy ở lượt khác) vào cùng bảng:
```bash
python3 analyze_results.py ~/rrt_results/full --extra ~/rrt_results/full_ebi
```
Cột `vs RRT-Connect` là thời gian chia cho thời gian của RRT-Connect trong cùng lần chạy. Nên so cột này thay vì số ms, vì tốc độ máy laptop thay đổi theo thời điểm. Riêng dòng `(extra)` là thuật toán gộp từ lượt khác: cột này được quy đổi qua RRT-FConnect, thuật toán có mặt ở mọi lượt. Tỉ lệ này vẫn có sai số ngẫu nhiên: khoảng ±10–15% với 10 lần mỗi cặp, và tới ±47% với 3 lần mỗi cặp (mục "Nhiễu thời gian" của [KET_QUA_REPRODUCE.md](KET_QUA_REPRODUCE.md)).

Khi chạy dài: cắm sạc, không gập máy, và để Windows không ngủ. Trên laptop có Modern Standby, màn hình tự tắt cũng làm máy ngủ và WSL dừng chạy. Đồng hồ đơn điệu tránh nhảy giờ nhưng **không bảo đảm lượt chạy bị ngủ máy vẫn dùng được**: chạy lại `blobs_20/map_0` ngày 16/11 cho thấy cả thời gian lẫn success của lượt cũ bị nhiễu ([đối chiếu](KET_QUA_MULTI_ROBOT.md#chạy-lại-blobs_20map_0)). Vì vậy nên vào Settings → System → Power & battery → Screen and sleep, đặt mục tắt màn hình khi cắm sạc thành Never; lượt bị gián đoạn thì kiểm tra và chạy lại map bị ảnh hưởng.

## 6. Reproduce kết quả của nhóm

Kết quả để đối chiếu là lần 9 trong [KET_QUA_REPRODUCE.md](KET_QUA_REPRODUCE.md). Cần cùng code (`main`; đúng bản lúc chạy là tag `reproduce-lan9`), cùng bộ bản đồ (mục 4) và đồng hồ WSL đã sửa (mục 2b).

```bash
cd ~/heuristic-guided-BiRRT
F=src/path_finder/config/paper_table1_final.json
NEW="flappy_10 flappy_20 flappy_40 rooms_10 rooms_20 rooms_40"
C=~/rrt_results/clean

# cấu hình cuối: 4 môi trường của paper, rồi flappy/rooms (EBi-RRT chạy riêng vì rất chậm)
python3 run_dataset_experiments.py --config $F --out $C/full_final
python3 run_dataset_experiments.py --config $F --envs $NEW --baselines brrt gb --out $C/full_final
python3 run_dataset_experiments.py --config $F --envs $NEW --baselines ebi --out $C/ebi_new
# code gốc: trên 4 môi trường của paper, và so với cấu hình cuối trên flappy/rooms
python3 run_dataset_experiments.py --baselines brrt --out $C/full_orig
python3 sweep_fconnect.py --variants orig fx_noreject_apf --envs $NEW --trials 5 --out $C/sweep_3
# các vòng quét tìm nguyên nhân
python3 sweep_fconnect.py --trials 3 --out $C/sweep_1 --variants orig rmax5 noexplore knn_exact pool100 keep pool100_keep paper paper_keep paper_explore paper_k10 paper_k60 paper_rmax10
python3 sweep_fconnect.py --trials 5 --out $C/sweep_2 --variants orig pool100 pool100_exact pool100_rmax5 paper_explore pe_pool30 pe_pool300 pe_pool1000 pe_k10
python3 sweep_fconnect.py --trials 5 --out $C/sweep_4 --variants fx fx_noreject fx_apf fx_noreject_apf fx_expl10 fx_expl50 fx_len20 fx_len100 fx_noreject_noexpl fx_noreject_expl50 fx_noreject_len20

# in bảng
python3 analyze_results.py $C/full_final --extra $C/ebi_new
python3 analyze_results.py $C/full_orig
python3 sweep_fconnect.py --summary-only --out $C/sweep_1   # tương tự sweep_2, sweep_4; sweep_3 thêm --envs $NEW
```
- Sau mỗi lệnh chạy: `python3 check_timing.py <thư mục> --delete`, rồi chạy lại các lệnh ghi vào thư mục đó (map còn kết quả được bỏ qua). Lặp đến khi báo `0 map(s)`, tối đa 3 vòng.
- Tổng cộng khoảng 7 giờ trên laptop Intel Core Ultra 5 225H, riêng `ebi_new` khoảng 3 giờ. Chỉ cần đối chiếu Table 2 thì chạy lệnh đầu rồi `python3 analyze_results.py $C/full_final`, khoảng 20 phút.
- Không thể ra trùng từng số, vì planner lấy seed ngẫu nhiên và mỗi máy một tốc độ. So cột `vs RRT-Connect`, không so ms. Ví dụ, tỉ lệ thời gian RRT-FConnect ÷ RRT-Connect của nhóm là 1.11 / 0.74 / 0.63 / 0.92 (Simple / General / Highly / Narrow); lần chạy khác có thể lệch tới khoảng ±20%. Số vòng lặp lệch tới khoảng ±15%; độ dài đường đi và số node chỉ lệch vài phần trăm.

## 7. Multi-Robot: path planning trên bản đồ tĩnh

Phần này nằm trên branch `multi-path-planning`. Định hướng và ý nghĩa các phương pháp: [HUONG_DAN_MULTI_ROBOT.md](HUONG_DAN_MULTI_ROBOT.md), mục 8.

```bash
cd ~/heuristic-guided-BiRRT
catkin_make && source devel/setup.bash
R=~/rrt_results/multi

# kiểm thử: vùng giao nhau, và các hàm bản đồ so với bản viết riêng bằng Python
./devel/lib/path_finder/test_multi_zones
M=/home/huy/rrt/dataset_maps_200x200/blobs_10/map_0.pcd
roslaunch path_finder multi_robot.launch map_file:=$M self_test_output:=/tmp/self_test.json
python3 check_multi_map.py $M /tmp/self_test.json

# chạy thử: sinh kịch bản, lập đường, kiểm tra độc lập, in bảng, vẽ một lần chạy
python3 generate_multi_scenarios.py --envs blobs_10 --maps 1 --N 2 4 --count 2 --out $R/quick/scenarios
python3 run_multi_experiments.py --scenarios $R/quick/scenarios --maps 1 --trials 2 --out $R/quick/results
python3 check_multi_paths.py $R/quick/results
python3 analyze_multi.py $R/quick/results
python3 plot_multi_paths.py $R/quick/results/blobs_10/map_0_result.json --scenario 0 --method fconnect+reserve --out run.png
```
- Kịch bản mặc định gồm 9 môi trường, N = 2, 4, 8, 16, 5 loại, mỗi loại 10 kịch bản. Bỏ `--envs`, `--maps`, `--N`, `--count` để sinh đủ.
- `--path-trials k`: chỉ lưu đường của k lần chạy đầu mỗi kịch bản (mặc định 1). `check_multi_paths.py` và `plot_multi_paths.py` chỉ dùng được các lần có lưu đường.
- Chạy lại cùng `--out` thì bản đồ nào đã xong sẽ được bỏ qua.
- `analyze_multi.py --merge-envs`: gộp mọi môi trường thành một bảng.
- `--separated-max-n k`: bỏ qua M4 (`fconnect+separated`) khi có hơn k robot, vì đây là phương pháp tốn thời gian nhất.
- Thời gian tính cho laptop 14 luồng: bài thử nhỏ ở trên khoảng vài phút. Nếu `blobs_40` hoặc `narrow_20` có trong danh sách thì lâu hơn nhiều, vì mỗi robot cần khoảng 1–2 s.

**Thí nghiệm đầy đủ (việc 1.9 của HUONG_DAN_MULTI_ROBOT.md).** 15 môi trường (9 môi trường chính và các biến thể khe của flappy_10, rooms_10), 5 bản đồ, 10 kịch bản mỗi (loại, N), 1 lần chạy. Khoảng 3,6 ngày với một tiến trình:
```bash
F=~/rrt_results/multi/full
python3 generate_multi_scenarios.py --envs blobs_10 blobs_20 blobs_40 narrow_10 narrow_20 flappy_10 flappy_20 rooms_10 rooms_20 \
  flappy_10_gap2 flappy_10_gap4 flappy_10_gap6 rooms_10_gap2 rooms_10_gap4 rooms_10_gap6 --out $F/scenarios
nohup python3 -u run_multi_experiments.py --scenarios $F/scenarios --maps 5 --trials 1 --separated-max-n 8 \
  --time-limit-call 5 --time-limit-total 60 --out $F/results > $F/run.log 2>&1 &
```
- Danh sách `--envs` mặc định của `generate_multi_scenarios.py` không có các biến thể khe, nên phải ghi rõ.
- **Giữ máy thức suốt lúc chạy.** Laptop Modern Standby tự ngủ khi màn hình tắt, và WSL đứng theo; cả thời gian lẫn success có thể bị nhiễu dù planner dùng đồng hồ đơn điệu. Cách giữ: một cửa sổ PowerShell gọi `SetThreadExecutionState(0x80000003)` (giữ cả màn hình) rồi chạy một lệnh `wsl` chờ đến khi `run_multi_experiments.py` kết thúc. Cửa sổ đó cũng giữ cho distro WSL không bị tắt. Hoặc đặt "Turn my screen off" khi cắm sạc thành Never.
- Bị ngắt (khởi động lại máy, ...) thì chạy lại đúng lệnh trên: bản đồ đã xong được bỏ qua, bản đồ đang chạy dở chạy lại từ đầu (kết quả chỉ ghi khi xong cả bản đồ).

**Kiểm tra và tổng hợp đợt 75 map (16/11).** Kết quả và các lỗi kiểm tra: [KET_QUA_MULTI_ROBOT.md](KET_QUA_MULTI_ROBOT.md). Tập `analysis/results` trên máy này chọn 74 kết quả gốc cùng bản chạy lại `blobs_20/map_0`, qua các liên kết; không ghi đè dữ liệu gốc. Dùng bản repo có các script báo cáo mới, chạy trong WSL:

```bash
cd /mnt/c/Users/Bong/heuristic-guided-BiRRT
F=~/rrt_results/multi/full
mkdir -p build/multi_report
g++ -O3 -std=c++11 -shared -fPIC multi_check_native.cpp -o build/multi_report/multi_check_native.so
python3 validate_multi_check_native.py --library build/multi_report/multi_check_native.so \
  --results $F/analysis/results --scenarios $F/scenarios
python3 check_multi_paths.py $F/analysis/results --scenarios $F/scenarios \
  --native-library build/multi_report/multi_check_native.so --progress \
  --report-json docs/data/multi_full/check_full.json
python3 report_multi_results.py $F/analysis/results --out docs/data/multi_full \
  --validation-report docs/data/multi_full/check_full.json
```

- `check_multi_paths.py` trả mã 1 khi phát hiện vi phạm; JSON vẫn ghi đầy đủ tất cả bản ghi vi phạm. Không đổi dung sai để làm mất lỗi. Bộ tăng tốc là tùy chọn; bỏ `--native-library` để dùng hình học NumPy gốc.
- `report_multi_results.py` kiểm tra đủ 75 map, đúng tập kịch bản/phương pháp, không trùng bản ghi và đúng seed. Khi có `--validation-report`, những bản ghi vi phạm hoặc thiếu đường được tính là thất bại `independent_check` và không đưa vào chi phí thành công.
- Đầu ra: `tables.md`, `summary.json` (có SHA-256 dữ liệu, bản đồ, kịch bản và mã nguồn) và năm hình trong `figures/`. CI bootstrap theo kịch bản, 2.000 mẫu, seed cố định; tỉ lệ chi phí chỉ ghép các ca cả hai phương pháp thành công.
- Dữ liệu thô 75 map đã được lưu không mất dữ liệu trong Git: [hướng dẫn kiểm tra/khôi phục](data/multi_full/README.md). Sau khi clone: `python3 archive_multi_results.py restore --out restored_multi_full`; cả kết quả, bản đồ, kịch bản và log được khôi phục cùng SHA-256 gốc.

**Sửa lỗi bỏ sót vùng và tính lại vùng trên đường đã lưu (22/11).** Không chạy lại planner; ghi ra thư mục mới:
```bash
./devel/lib/path_finder/test_multi_zones          # có ca scenario 187 và 6.000 cặp ngẫu nhiên
F=~/rrt_results/multi/full
for f in $F/analysis/results/*/map_*_result.json; do
  env=$(basename $(dirname $f)); mkdir -p $F/analysis/results_rezoned/$env
  ./devel/lib/path_finder/recompute_multi_zones $f $F/analysis/results_rezoned/$env/$(basename $f)
done
python3 check_multi_paths.py $F/analysis/results_rezoned --scenarios $F/scenarios   --native-library build/multi_report/multi_check_native.so --report-json $F/analysis/check_rezoned.json
python3 report_multi_results.py $F/analysis/results_rezoned --out docs/data/multi_full_rezoned   --validation-report $F/analysis/check_rezoned.json
```

**I3: rút gọn đường, và đo tốc độ máy.**
```bash
./devel/lib/path_finder/test_multi_shortcut
I=~/rrt_results/multi/i3
python3 -u run_multi_experiments.py --scenarios $F/scenarios --maps 1 --trials 1   --methods connect+independent,fconnect+independent,connect+reserve,fconnect+reserve   --time-limit-call 5 --time-limit-total 60 --shortcut   --canary src/path_finder/config/multi_canary.json --out $I/results
python3 check_multi_paths.py $I/results --scenarios $F/scenarios
python3 analyze_shortcut.py $I/results --baseline $F/analysis/results_rezoned --out docs/data/i3
```
- `--shortcut` lưu thêm `path_raw` và các trường `*_raw`, nên bảng so trước/sau trên cùng đường; `--baseline` chỉ dùng để so tốc độ planner giữa hai lượt.
- `--canary`: trước và sau mỗi bản đồ chạy 15 kịch bản cố định (khoảng 13 s) và so thời gian mỗi vòng lặp với lần đo đầu, lưu ở `<out>/_canary/reference.json`.
  - Chậm hơn 15% trước khi vào bản đồ: chờ 5 phút rồi đo lại, sau 6 lần thì dừng.
  - Chậm sau khi xong bản đồ: kết quả được để riêng thành `*_result.slow.*.json` và bản đồ đó chạy lại ở lần sau.

  Chạy lại đúng lệnh để tiếp tục. `--canary-reference` dùng mốc của một lượt trước. Lần 21/11 không có canary: máy chậm 2,5 lần mà không ai biết.

**I1: planner biết đường của robot khác (mode `aware`).** Cấu hình đã chọn ở [multi_aware.json](../src/path_finder/config/multi_aware.json) (`paper_table1_final.json` cộng `soft_cost` 10, `soft_push` 2, `soft_radius` 0,6, `soft_push_safe`). Với `paper_table1_final.json` (các khoá `soft_*` vắng, tức bằng 0), `fconnect+aware` cho đúng đường của `fconnect+reserve`.
```bash
./devel/lib/path_finder/test_multi_soft
A=~/rrt_results/multi/i1_rq3
python3 -u run_multi_experiments.py --scenarios $F/scenarios --maps 1 --trials 1   --methods fconnect+reserve,fconnect+aware --config src/path_finder/config/multi_aware.json --order index   --time-limit-call 5 --time-limit-total 60 --shortcut   --canary src/path_finder/config/multi_canary.json --out $A/results
python3 check_multi_paths.py $A/results --scenarios $F/scenarios
python3 analyze_aware.py $A/results --out docs/data/i1
```
- `--order`: thứ tự lập của mode `aware` (`index`, `short_first`, `long_first`); các mode khác không phụ thuộc thứ tự.
- `aware` chỉ có cho `fconnect`; `connect+aware` dừng ngay với lỗi.
- Quét tham số: `analyze_aware_sweep.py` (bảng theo cấu hình) và `aware_cost_split.py` (tách thời gian thành số vòng lặp × thời gian mỗi vòng) trên thư mục sweep; script chạy sweep lưu ở [data/i1_sweep](data/i1_sweep/).

## Lỗi thường gặp

| Lỗi | Sửa |
|---|---|
| `CMake Error ... Parse error` | Đang build trong `/mnt/c`, clone lại vào `~` |
| `no map rcved yet` mãi | `map_file` sai đường dẫn |
| Không có Goal3DTool | Mở RViz trước khi `source devel/setup.bash` |
| `unrecognized arguments` / `FAILED` | Code cũ: `git pull` rồi `catkin_make` |
| `Couldn't find executable dataset_map_generator.py` | Chạy lại `chmod +x` (mục 2) |
| Không có cửa sổ RViz | `wsl --update` trong PowerShell |
| Nhiều lần chạy bị cộng thêm khoảng 1,4 s, thời gian dao động bất thường | Đồng hồ WSL bị chỉnh nhảy: làm mục 2b |
