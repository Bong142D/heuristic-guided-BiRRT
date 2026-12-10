#!/usr/bin/env python3
"""Build the Excel files with the statistics of every multi-robot experiment (phase 1 and 2).

Two files, every number read from the raw results in --root (WSL folder ~/rrt_results/multi),
nothing typed in by hand:

  --out       KET_QUA_TONG_HOP.xlsx: the readable summary, one sheet per question, each sheet a few
              small tables (all runs together, then by N, environment, scenario kind and map).
                0_Huong_dan     how to read it, which sheet goes with which report section
                1_Thi_nghiem    experiments E1..E15: aim, maps, configuration, runs
                2_Ban_do        the 18 environments: source, gap, free space, used or not, in which experiments
                3_E2_Baseline   RQ1, RQ2, RQ4: success, failures, paired ratios M1/M0, M3/M1, M4/M3
                4_E3_RutGon     I3: after / before shortcut
                5_E4E5_ThamSoI1 I1 parameter sweep on map_1
                6_E6E9_RQ3      RQ3: M5 against M3
                7_E10_RQ5       RQ5: phase 2 plans, deadlocks, waits; planning time against time saved
                8_E10E13_Tre    robots that are delayed, four delay levels
                9_E14E15_TimKiem local search on the zone order
  --runs-out  KET_QUA_LAN_CHAY.xlsx: one row per run, for checking or for a new cut of the data
              (column guide, P1_LanChay, P2_LanChay).

Run in WSL (needs numpy, openpyxl):
  python3 build_results_xlsx.py --root ~/rrt_results/multi --dataset-root /home/huy/rrt/dataset_maps_200x200 \\
      --out docs/data/KET_QUA_TONG_HOP.xlsx --runs-out docs/data/KET_QUA_LAN_CHAY.xlsx
"""
import argparse
import glob
import json
import os
from collections import defaultdict

import numpy as np
from openpyxl import Workbook
from openpyxl.cell import WriteOnlyCell
from openpyxl.styles import Alignment, Font, PatternFill
from openpyxl.utils import get_column_letter

import multi_common as mc

CODE = {"connect+independent": "M0", "fconnect+independent": "M1", "connect+reserve": "M2",
        "fconnect+reserve": "M3", "fconnect+separated": "M4", "fconnect+aware": "M5"}
COLLIDE = 0.5  # 2r: two robot centres closer than this collide
D = 0.6

ENVS = ["blobs_10", "blobs_20", "blobs_40", "narrow_10", "narrow_20", "flappy_10", "flappy_20",
        "flappy_10_gap6", "flappy_10_gap4", "flappy_10_gap2", "rooms_10", "rooms_20",
        "rooms_10_gap6", "rooms_10_gap4", "rooms_10_gap2"]
DROPPED = ["narrow_40", "flappy_40", "rooms_40"]
KINDS = ["random_50", "random_150", "parallel", "crossing", "swap"]
NS = [2, 4, 8, 16]

# Phase 1 experiments: id, folder (relative to --root), aim, what ran, configuration
P1_EXPS = [
    ("E1", "probe/results", "Thăm dò: chốt giới hạn thời gian lập cho mỗi robot",
     "map_0 × 15 môi trường, 20 kịch bản/bản đồ, M0–M4", "5 s mỗi lần gọi planner, 60 s cho cả N robot"),
    ("E2", "full/analysis/results_rezoned", "Baseline: RQ1, RQ2, RQ4",
     "75 bản đồ (15 môi trường × map 0–4), 200 kịch bản/bản đồ, M0–M4 (M4 chỉ N ≤ 8)", "5 s / 60 s; không rút gọn"),
    ("E3", "i3/results_rezoned", "I3 rút gọn đường: so sau / trước trên cùng đường",
     "map_0 × 15 môi trường, M0–M3", "Như E2 + rút gọn. Chỉ dùng số liệu hình học, không so thời gian lập"),
    ("E4", "i1_sweep", "Chọn tham số I1, vòng 1 (chưa có soft_push_safe)",
     "map_1 × 4 môi trường (blobs_20, flappy_10, narrow_10, rooms_10), 40 kịch bản/môi trường", "c = soft_cost, p = soft_push, r = soft_radius, theo tên cấu hình"),
    ("E5", "i1_sweep_safe", "Chọn tham số I1, vòng 2 (có soft_push_safe) và thứ tự lập",
     "map_1 × 4 môi trường, 40 kịch bản/môi trường", "Như E4 + soft_push_safe; hậu tố _short_first/_long_first là thứ tự lập"),
    ("E6", "i1_rq3/results", "RQ3: M5 (I1) so với M3, chưa có fallback",
     "map_0 × 15 môi trường, M3 và M5, cả hai rút gọn", "c10_p2_r0.6, soft_push_safe, thứ tự theo chỉ số"),
    ("E7", "i1_fb_map1/results", "Kiểm soft_fallback",
     "map_1 × 5 môi trường hẹp, M3 và M5 + fallback", "Như E6 + soft_fallback"),
    ("E8", "i1_fbt_map1/results", "Thử soft_time_limit 1 s (bị loại)",
     "map_1 × 5 môi trường hẹp, M3 và M5 + fallback + soft_time_limit", "Như E7 + soft_time_limit 1 s"),
    ("E9", "i1_rq3_fb/results", "RQ3 chính: M5 + fallback so với M3",
     "map 0, 2, 3, 4 × 15 môi trường, M3 và M5, cả hai rút gọn", "Như E7"),
]
# Phase 2 experiments: id, folder, aim, options of coordinate_multi.py
P2_EXPS = [
    ("E10", "rq5", "RQ5: giai đoạn 2 trên đường M3 và M5 của E9; mức trễ chính",
     "--check --delay-p 0.5 --delay-max 20 (eps 0,2 m; v_max 1 m/s; sửa deadlock flip + priority)"),
    ("E11", "rq5_delay_p05_d5", "Độ nhạy theo mức trễ: trễ nhỏ", "--check --delay-p 0.5 --delay-max 5"),
    ("E12", "rq5_delay_p05_d60", "Độ nhạy theo mức trễ: trễ rất lớn", "--check --delay-p 0.5 --delay-max 60"),
    ("E13", "rq5_delay_p10_d20", "Độ nhạy theo mức trễ: mọi robot đều dừng", "--check --delay-p 1 --delay-max 20"),
    ("E14", "rq5_ls", "Tìm kiếm cục bộ trên thứ tự, giới hạn 300 lần lập lịch", "Như E10 + --improve local --max-evals 300"),
    ("E15", "rq5_ls1000", "Tìm kiếm cục bộ, giới hạn 1000 (chỉ map_0)", "Như E10 + --improve local --max-evals 1000"),
]
DELAY_LEVELS = [("E11", "p0.5_d5", "p = 0,5; d_max = 5 s"), ("E10", "p0.5_d20", "p = 0,5; d_max = 20 s (mức chính)"),
                ("E12", "p0.5_d60", "p = 0,5; d_max = 60 s"), ("E13", "p1_d20", "p = 1; d_max = 20 s")]

P1_FIELDS = ["success", "fail_class", "attempts", "reserve_dropped", "soft_fallbacks", "search_time", "map_time",
             "shortcut_time", "zone_time", "iterations", "nodes", "total_length", "max_length", "turn_total", "turn_max",
             "n_zones", "conflict_pairs", "endpoint_zones", "head_on_zones", "same_dir_zones", "zone_length",
             "overlap_fraction", "total_length_raw", "turn_total_raw", "n_zones_raw", "conflict_pairs_raw",
             "head_on_zones_raw", "zone_length_raw", "overlap_fraction_raw"]
FAILS = ["planner_limit", "time_total", "blocked", "no_path"]


# ------------------------------------------------------------------ loading

def load_p1(root):
    rows = []
    for eid, folder, *_ in P1_EXPS:
        base = os.path.join(root, folder)
        if eid in ("E4", "E5"):
            files = sorted(glob.glob(os.path.join(base, "*", "*.json")))
        else:
            files = sorted(glob.glob(os.path.join(base, "*", "map_*_result.json")))
        for f in files:
            if "/configs/" in f or "/_canary/" in f or f.endswith("scenarios.json"):
                continue
            d = json.load(open(f))
            if "runs" not in d:
                continue
            env, mapname = d["map"].split("/") if "/" in d.get("map", "") else (os.path.basename(os.path.dirname(f)), "map_1")
            config = os.path.basename(f)[:-5] if eid in ("E4", "E5") else ""
            shortcut = bool(d.get("shortcut", False))
            for r in d["runs"]:
                row = {"exp": eid, "env": env, "map_id": int(mapname.split("_")[1]), "scenario": r["scenario"],
                       "kind": r["kind"], "N": r["N"], "trial": r["trial"], "method": r["method"],
                       "code": CODE.get(r["method"], r["method"]) + ("+I3" if shortcut else ""), "config": config}
                for k in P1_FIELDS:
                    row[k] = r.get(k)
                if not r["success"]:
                    for k in P1_FIELDS[9:]:
                        if k not in ("iterations", "nodes"):
                            row[k] = None
                rows.append(row)
            print(eid, f, len(d["runs"]), flush=True)
            del d
    return rows


def load_jsonl(path):
    out = {}
    for f in sorted(glob.glob(os.path.join(path, "*.jsonl"))):
        for line in open(f):
            r = json.loads(line)
            out[(r["map"], r["scenario"], r["trial"], r["method"])] = r
    return out


def load_p2(root):
    base = load_jsonl(os.path.join(root, "rq5"))
    levels = {eid: load_jsonl(os.path.join(root, folder)) for eid, folder, *_ in P2_EXPS[1:4]}
    ls = load_jsonl(os.path.join(root, "rq5_ls"))
    ls1000 = load_jsonl(os.path.join(root, "rq5_ls1000"))
    rows = []
    for key, r in base.items():
        env, mapname = r["map"].split("/")
        row = {"env": env, "map_id": int(mapname.split("_")[1]), "scenario": r["scenario"], "kind": r["kind"],
               "N": r["N"], "trial": r["trial"], "method": r["method"], "code": CODE[r["method"]]}
        for k in ("n_zones", "endpoint_conflicts", "deadlock", "cycle_zones", "repair", "repair_tries", "flipped",
                  "planned", "makespan_free", "sum_free", "makespan", "sum_of_costs", "total_wait", "min_sep",
                  "min_sep_uncoordinated"):
            row[k] = r.get(k)
        for eid, tag, _ in DELAY_LEVELS:
            src = r if eid == "E10" else levels[eid].get(key, {})
            for k in ("delayed_robots", "delay_total", "order_makespan", "order_sum", "order_min_sep",
                      "time_makespan", "time_sum", "time_min_sep"):
                row["%s_%s" % (k, tag)] = src.get(k)
        for tag, src in (("ls300", ls.get(key, {})), ("ls1000", ls1000.get(key, {}))):
            for k in ("improve_evals", "improve_rounds", "improve_changed", "makespan", "sum_of_costs", "total_wait", "min_sep"):
                row["%s_%s" % (tag, k)] = src.get(k)
        rows.append(row)
    return rows


# ------------------------------------------------------------------ statistics helpers

def ratio_ci(b, a, rng, n=2000):
    """Ratio of sums a / b and its 95% bootstrap interval, resampling the pairs."""
    b, a = np.asarray(b, float), np.asarray(a, float)
    if len(b) == 0 or b.sum() <= 0:
        return None, None, None
    idx = rng.integers(0, len(b), size=(n, len(b)), dtype=np.int32)
    rs = a[idx].sum(1) / np.maximum(b[idx].sum(1), 1e-12)
    return float(a.sum() / b.sum()), float(np.percentile(rs, 2.5)), float(np.percentile(rs, 97.5))


def ci_text(lo, hi):
    if lo is None:
        return None
    return "%s – %s" % (("%.3f" % lo).replace(".", ","), ("%.3f" % hi).replace(".", ","))


def group_keys(dims=("all", "N", "env", "kind", "map_id")):
    """Row groups in reading order: (label, predicate)."""
    out = []
    if "all" in dims:
        out.append(("Gộp tất cả", lambda r: True))
    if "map_id" in dims:
        for m in range(5):
            out.append(("map_%d" % m, lambda r, m=m: r["map_id"] == m))
    if "N" in dims:
        for n in NS:
            out.append(("N = %d" % n, lambda r, n=n: r["N"] == n))
    if "env" in dims:
        for e in ENVS:
            out.append((e, lambda r, e=e: r["env"] == e))
    if "kind" in dims:
        for k in KINDS:
            out.append((k, lambda r, k=k: r["kind"] == k))
    return out


def pair_by_key(rs_a, rs_b, ok=lambda r: r["success"]):
    """(b, a) pairs on the same (env, map, scenario, trial) where both succeeded."""
    key = lambda r: (r["env"], r["map_id"], r["scenario"], r["trial"])
    a = {key(r): r for r in rs_a if ok(r)}
    return [(b, a[key(b)]) for b in rs_b if ok(b) and key(b) in a]


# ------------------------------------------------------------------ sheet writer

TITLE_FONT = Font(bold=True, size=12, color="1F3864")
NOTE_FONT = Font(italic=True, color="595959")
HEAD_FONT = Font(bold=True, color="FFFFFF")
HEAD_FILL = PatternFill("solid", fgColor="305496")
GROUP_FILL = PatternFill("solid", fgColor="D9E1F2")
FMT = {"ratio": "0.000", "pct": "0.0%", "s": "0.00", "m": "0", "int": "#,##0", "text": "@", "1": "0.0"}


class Sheet:
    def __init__(self, wb, title, heading, widths):
        self.ws = wb.create_sheet(title)
        self.row = 1
        for i, w in enumerate(widths, start=1):
            self.ws.column_dimensions[get_column_letter(i)].width = w
        c = self.ws.cell(self.row, 1, heading)
        c.font = Font(bold=True, size=14)
        self.row += 2

    def note(self, text):
        c = self.ws.cell(self.row, 1, text)
        c.font = NOTE_FONT
        self.row += 1

    def table(self, title, header, rows, fmts, note=None):
        """header: column names; rows: lists; fmts: one format key per column."""
        c = self.ws.cell(self.row, 1, title)
        c.font = TITLE_FONT
        self.row += 1
        if note:
            self.note(note)
        for j, h in enumerate(header, start=1):
            c = self.ws.cell(self.row, j, h)
            c.font, c.fill = HEAD_FONT, HEAD_FILL
            c.alignment = Alignment(wrap_text=True, vertical="center")
        self.ws.row_dimensions[self.row].height = 32
        self.row += 1
        for line in rows:
            for j, (v, f) in enumerate(zip(line, fmts), start=1):
                if isinstance(v, float) and (v != v):
                    v = None
                c = self.ws.cell(self.row, j, v)
                if f in FMT and v is not None and f != "text":
                    c.number_format = FMT[f]
                if j == 1 and isinstance(v, str) and v.startswith("Gộp"):
                    c.font = Font(bold=True)
                    for jj in range(1, len(header) + 1):
                        self.ws.cell(self.row, jj).fill = GROUP_FILL
            self.row += 1
        self.row += 1


def ratio_block(rows_pairs, metrics, rng, groups, get=lambda b, a, m: (b[m], a[m])):
    """One line per group: label, pairs, then (ratio, CI text) per metric."""
    out = []
    for label, pred in groups:
        ps = [(b, a) for b, a in rows_pairs if pred(b)]
        if not ps:
            continue
        line = [label, len(ps)]
        for m in metrics:
            vals = [get(b, a, m) for b, a in ps]
            if any(x is None or y is None for x, y in vals):
                line += [None, None]
                continue
            r, lo, hi = ratio_ci([x for x, _ in vals], [y for _, y in vals], rng)
            line += [r, ci_text(lo, hi)]
        out.append(line)
    return out


def ratio_header(first, metrics_names):
    h = [first, "Số cặp"]
    for name in metrics_names:
        h += [name, "CI 95%"]
    return h, ["text", "int"] + ["ratio", "text"] * len(metrics_names)


# ------------------------------------------------------------------ sheets

def s_guide(wb):
    s = Sheet(wb, "0_Huong_dan", "Kết quả thí nghiệm đa robot: hướng dẫn đọc", [26, 110])
    lines = [
        ("File này", "Bảng thống kê chi tiết đi kèm báo cáo (Claude Doc, chương 6 và 8). Báo cáo trình bày mức bao quát; "
                     "ở đây mỗi kết quả được tách theo bản đồ, số robot N, môi trường và loại kịch bản."),
        ("Tạo bằng", "build_results_xlsx.py, đọc thẳng dữ liệu thô trong WSL ~/rrt_results/multi. Không có số nào gõ tay."),
        ("Dữ liệu từng lần chạy", "File riêng KET_QUA_LAN_CHAY.xlsx: mỗi dòng một lần chạy, dùng để kiểm tra hoặc lọc theo cách khác."),
        ("Cách đọc một sheet", "Mỗi sheet gồm vài bảng nhỏ xếp dọc, có tiêu đề xanh. Dòng tô xanh nhạt 'Gộp tất cả' là con số dùng trong báo cáo; "
                               "các dòng dưới tách theo bản đồ, N, môi trường, loại kịch bản."),
        ("", ""),
        ("Sheet", "Nội dung (mục báo cáo)"),
        ("1_Thi_nghiem", "Danh sách E1–E15: mục đích, bản đồ, cấu hình, số lần chạy (mục 4.4, 6.3)."),
        ("2_Ban_do", "18 môi trường: dataset gốc hay tự sinh, khe, phần trống trước/sau khi nới, có dùng không, dùng ở thí nghiệm nào (chương Bản đồ)."),
        ("3_E2_Baseline", "RQ1, RQ2, RQ4: thành công, loại thất bại, tỉ số M1/M0, M3/M1, M4/M3 (mục 6.4, bảng 6.1, 6.2)."),
        ("4_E3_RutGon", "I3: sau / trước rút gọn trên cùng đường (mục 6.6, bảng 6.3)."),
        ("5_E4E5_ThamSoI1", "Chọn tham số I1 trên map_1 (mục 6.7, bảng 6.4)."),
        ("6_E6E9_RQ3", "RQ3: M5 so với M3, có và không có fallback (mục 6.8, bảng 6.5, 6.6)."),
        ("7_E10_RQ5", "RQ5: kế hoạch, deadlock, thời gian chờ; thời gian lập so với makespan rút được (mục 8.2–8.4, bảng 8.1, 8.2)."),
        ("8_E10E13_Tre", "Robot bị trễ, bốn mức trễ (mục 8.5, bảng 8.3, 8.4)."),
        ("9_E14E15_TimKiem", "Tìm kiếm cục bộ trên thứ tự (mục 8.6, bảng 8.5)."),
        ("", ""),
        ("Quy ước", ""),
        ("Phương pháp", "M0 RRT-Connect độc lập; M1 RRT-FConnect độc lập; M2 RRT-Connect + giữ chỗ đầu/đích; M3 RRT-FConnect + giữ chỗ (chuẩn); "
                        "M4 tách hẳn (đường đã lập thành vật cản); M5 = M3 + I1 (planner biết đường robot trước). +I3: có rút gọn đường."),
        ("Robot", "Đĩa bán kính r = 0,25 m; lề m = 0,1 m; D = 2r + m = 0,6 m. Vùng giao nhau: chỗ hai đường cách nhau dưới D. Va chạm: hai tâm gần nhau dưới 0,5 m."),
        ("Tỉ số ghép cặp", "Tổng của phương pháp A / tổng của phương pháp B, chỉ trên các kịch bản cả hai cùng thành công. Dưới 1: A nhỏ hơn B. "
                           "CI 95%: bootstrap 2000 lần trên các cặp (seed cố định), có thể lệch vài phần nghìn so với báo cáo."),
        ("Thành công", "Mọi robot có đường trong giới hạn 5 s mỗi lần gọi planner và 60 s cho cả N robot."),
        ("Loại thất bại", "planner_limit: còn lối nhưng planner hết 5 s; time_total: hết 60 s cho cả N robot; blocked: (M4) đường đã lập chặn hết lối; no_path: không còn lối (không xảy ra)."),
        ("Giai đoạn 2", "Makespan: lúc robot cuối tới đích; sum of costs: tổng thời gian tới đích; chờ = sum of costs − tổng độ dài / v_max. v_max = 1 m/s nên giây = mét."),
    ]
    for a, b in lines:
        c1 = s.ws.cell(s.row, 1, a)
        c2 = s.ws.cell(s.row, 2, b)
        c2.alignment = Alignment(wrap_text=True, vertical="top")
        if a in ("Sheet", "Quy ước"):
            c1.font = TITLE_FONT
            c2.font = Font(bold=True)
        else:
            c1.font = Font(bold=True)
        s.row += 1


def s_experiments(wb, root, p1, p2_counts):
    s = Sheet(wb, "1_Thi_nghiem", "Danh sách thí nghiệm", [6, 9, 42, 46, 40, 30, 12, 14])
    cnt, ok = defaultdict(int), defaultdict(int)
    for r in p1:
        cnt[r["exp"]] += 1
        ok[r["exp"]] += bool(r["success"])
    rows = [[e, 1, aim, what, cfg, folder, cnt[e], ok[e]] for e, folder, aim, what, cfg in P1_EXPS]
    for e, folder, aim, cfg in P2_EXPS:
        what = "Mọi lần chạy thành công của M3 và M5 ở E9" if e != "E15" else "Như E10, chỉ map_0"
        rows.append([e, 2, aim, what, "coordinate_multi.py " + cfg, folder, p2_counts[e], p2_counts[e]])
    s.table("E1–E15", ["Mã", "Giai đoạn", "Mục đích", "Bản đồ và phương pháp", "Cấu hình",
                       "Thư mục kết quả (trong ~/rrt_results/multi)", "Số lần chạy", "Thành công / có kế hoạch"],
            rows, ["text", "int", "text", "text", "text", "text", "int", "int"])
    for r in range(4, s.row):
        for c in range(1, 9):
            s.ws.cell(r, c).alignment = Alignment(wrap_text=True, vertical="top")


def s_maps(wb, dataset_root, p1, p2):
    s = Sheet(wb, "2_Ban_do", "Bản đồ: nguồn, độ chật và nơi dùng", [17, 9, 9, 8, 15, 12, 13, 13, 15, 52])
    s.note("Bản đồ 200 × 200 m, ô 0,5 m, mỗi môi trường 5 bản đồ (map_0–map_4). Phần trống tính trên lưới 2D, trung bình 5 bản đồ; "
           "'sau nới' là sau khi nới vật cản D/2 = 0,3 m (robot r = 0,25 m).")
    used = defaultdict(lambda: defaultdict(set))
    for r in p1:
        used[r["env"]][r["exp"]].add(r["map_id"])
    for r in p2:
        used[r["env"]]["E10–E14"].add(r["map_id"])

    def maps_text(ms):
        ms = sorted(ms)
        return "map_%d" % ms[0] if len(ms) == 1 else ("map %s" % ", ".join(str(m) for m in ms))

    rows = []
    for env in ENVS + DROPPED:
        t, rest = env.split("_", 1)
        fill = int(rest.split("_")[0])
        gap = {"blobs": "–"}.get(t, rest.split("_gap")[1] if "_gap" in rest else "20")
        src = "Tự sinh thêm (--gap-width)" if "_gap" in env else "Dataset gốc"
        free_raw, free_inf, main = [], [], []
        for m in range(5):
            g = mc.load_occupancy(os.path.join(dataset_root, env, "map_%d.pcd" % m))
            inf = mc.inflate(g, 0.5 * D)
            lab = mc.label_free(inf)
            free = lab >= 0
            free_raw.append(1 - g.mean())
            free_inf.append(free.mean())
            if free.any():
                _, counts = np.unique(lab[free], return_counts=True)
                main.append(counts.max() / free.sum())
            else:
                main.append(0.0)
        status = "Dùng" if env in ENVS else "Bỏ: không còn lối cho robot"
        exps = "; ".join("%s (%s)" % (e, maps_text(ms)) for e, ms in sorted(used[env].items(), key=lambda x: (len(x[0]), x[0])))
        rows.append([env, t, fill / 100.0, gap, src, float(np.mean(free_raw)), float(np.mean(free_inf)), float(np.mean(main)),
                     status, exps or "–"])
        print("map", env, flush=True)
    s.table("Các môi trường", ["Môi trường", "Loại", "Mật độ vật cản", "Khe (m)", "Nguồn", "Phần trống trước nới",
                               "Phần trống sau nới", "Vùng liên thông lớn nhất / phần trống", "Trạng thái", "Thí nghiệm dùng (bản đồ)"],
            rows, ["text", "text", "pct", "text", "text", "pct", "pct", "pct", "text", "text"],
            note="Vùng liên thông lớn nhất nhỏ nghĩa là bản đồ đã vỡ thành mảnh sau khi nới, không còn đường đi xa.")


def s_e2(wb, p1, rng):
    s = Sheet(wb, "3_E2_Baseline", "E2: baseline, trả lời RQ1, RQ2, RQ4 (75 bản đồ, 70.110 lần chạy)", [20, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11])
    rs = [r for r in p1 if r["exp"] == "E2"]
    by = defaultdict(list)
    for r in rs:
        by[r["code"]].append(r)
    codes = ["M0", "M1", "M2", "M3", "M4"]
    for title, groups in (("Tỉ lệ thành công theo bản đồ và N", group_keys(("all", "map_id", "N"))),
                          ("Tỉ lệ thành công theo môi trường", group_keys(("env",))),
                          ("Tỉ lệ thành công theo loại kịch bản", group_keys(("kind",)))):
        rows = []
        for label, pred in groups:
            line = [label]
            for c in codes:
                g = [r for r in by[c] if pred(r)]
                line.append(sum(r["success"] for r in g) / len(g) if g else None)
            rows.append(line)
        s.table(title, ["Nhóm"] + codes, rows, ["text"] + ["pct"] * 5,
                note="M4 chỉ chạy với N ≤ 8." if title.endswith("N") else None)
    rows = []
    for c in codes:
        g = by[c]
        ok = [r for r in g if r["success"]]
        fails = defaultdict(int)
        for r in g:
            if not r["success"]:
                fails[r["fail_class"] or "?"] += 1
        rows.append([c, len(g), len(ok)] + [fails[f] for f in FAILS] +
                    [sum(1 for r in ok if (r["endpoint_zones"] or 0) > 0), sum(1 for r in g if (r["reserve_dropped"] or 0) > 0)])
    s.table("Số lần chạy và loại thất bại", ["Phương pháp", "Lần chạy", "Thành công"] + FAILS +
            ["Lần chạy có vùng chứa đầu/đích", "Lần chạy phải bỏ giữ chỗ"], rows, ["text"] + ["int"] * 8)
    metrics = [("search_time", "Thời gian lập"), ("total_length", "Tổng độ dài"), ("n_zones", "Số vùng"), ("zone_length", "Độ dài vùng")]
    h, f = ratio_header("Nhóm", [n for _, n in metrics])
    for a, b, title in (("M1", "M0", "RQ1: M1 / M0 (RRT-FConnect so với RRT-Connect)"),
                        ("M3", "M1", "RQ2: M3 / M1 (giữ chỗ so với không giữ chỗ)"),
                        ("M4", "M3", "RQ4: M4 / M3 (tách hẳn so với cho đi gần nhau)")):
        pairs = pair_by_key(by[a], by[b])
        s.table(title, h, ratio_block(pairs, [m for m, _ in metrics], rng, group_keys()), f)
    rows = []
    for a, b in (("M2", "M0"), ("M3", "M2")):
        pairs = pair_by_key(by[a], by[b])
        line = ratio_block(pairs, [m for m, _ in metrics], rng, group_keys(("all",)))[0]
        line[0] = "%s / %s" % (a, b)
        rows.append(line)
    s.table("Các so sánh khác (gộp)", ["So sánh"] + h[1:], rows, f)


def s_e3(wb, p1, rng):
    s = Sheet(wb, "4_E3_RutGon", "E3: I3 rút gọn đường, sau / trước trên cùng đường (map_0)", [20] + [11] * 13)
    metrics = [("total_length", "Tổng độ dài"), ("turn_total", "Tổng góc quay"), ("n_zones", "Số vùng"),
               ("zone_length", "Độ dài vùng"), ("conflict_pairs", "Số cặp xung đột"), ("overlap_fraction", "Tỉ lệ chồng chéo")]
    get = lambda b, a, m: (b.get(m + "_raw"), a[m])
    h, f = ratio_header("Nhóm", [n for _, n in metrics])
    rows = []
    for code in ("M0+I3", "M1+I3", "M2+I3", "M3+I3"):
        pairs = [(r, r) for r in p1 if r["exp"] == "E3" and r["code"] == code and r["success"]]
        line = ratio_block(pairs, [m for m, _ in metrics], rng, group_keys(("all",)), get)[0]
        line[0] = code[:2]
        rows.append(line)
    s.table("Bốn phương pháp, gộp", ["Phương pháp"] + h[1:], rows, f)
    pairs = [(r, r) for r in p1 if r["exp"] == "E3" and r["code"] == "M3+I3" and r["success"]]
    s.table("M3 theo nhóm", h, ratio_block(pairs, [m for m, _ in metrics], rng, group_keys(("all", "N", "env", "kind")), get), f)


def s_sweep(wb, p1, rng):
    s = Sheet(wb, "5_E4E5_ThamSoI1", "E4, E5: chọn tham số I1 trên map_1 (4 môi trường × 40 kịch bản), so với M3 cùng kịch bản",
              [26, 12, 9, 11, 14, 11, 11, 11, 11, 11, 11])
    s.note("Tên cấu hình: c = soft_cost, p = soft_push, r = soft_radius (m). Đã chọn c10_p2_r0.6 ở E5. Sắp theo độ dài vùng tăng dần.")
    by = defaultdict(list)
    for r in p1:
        if r["exp"] in ("E4", "E5"):
            by[(r["exp"], r["config"])].append(r)
    key = lambda r: (r["env"], r["scenario"], r["trial"])
    metrics = [("zone_length", "Độ dài vùng"), ("total_length", "Tổng độ dài"), ("conflict_pairs", "Số cặp xung đột"),
               ("search_time", "Thời gian lập"), ("iterations", "Số vòng lặp")]
    detail = []
    for exp in ("E4", "E5"):
        base = {key(r): r for r in by[(exp, "base")] if r["success"]}
        rows = []
        for (e, cfg), rs in by.items():
            if e != exp or cfg == "base":
                continue
            pairs = [(base[key(r)], r) for r in rs if r["success"] and key(r) in base]
            line = [cfg, "%d / %d" % (sum(r["success"] for r in rs), len(rs)), len(pairs)]
            r0, lo, hi = ratio_ci([b["zone_length"] for b, _ in pairs], [a["zone_length"] for _, a in pairs], rng)
            line += [r0, ci_text(lo, hi)]
            for m, _ in metrics[1:]:
                line.append(ratio_ci([b[m] for b, _ in pairs], [a[m] for _, a in pairs], rng, n=10)[0])
            rows.append(line)
            for env in ENVS:
                ps = [(b, a) for b, a in pairs if b["env"] == env]
                if ps:
                    detail.append([exp, cfg, env, len(ps)] + [ratio_ci([b[m] for b, _ in ps], [a[m] for _, a in ps], rng, n=10)[0]
                                                              for m, _ in metrics])
        rows.sort(key=lambda x: x[3] if x[3] is not None else 9)
        s.table("%s: mỗi cấu hình so với M3 (gộp 4 môi trường)" % exp,
                ["Cấu hình", "Thành công", "Số cặp", "Độ dài vùng", "CI 95%", "Tổng độ dài", "Số cặp xung đột", "Thời gian lập", "Số vòng lặp"],
                rows, ["text", "text", "int", "ratio", "text", "ratio", "ratio", "ratio", "ratio"])
    s.table("Chi tiết theo môi trường", ["Thí nghiệm", "Cấu hình", "Môi trường", "Số cặp"] + [n for _, n in metrics],
            detail, ["text", "text", "text", "int"] + ["ratio"] * 5)


def s_rq3(wb, p1, rng):
    s = Sheet(wb, "6_E6E9_RQ3", "E6–E9: RQ3, M5 (I1) so với M3, cả hai rút gọn", [20] + [11] * 14)
    by = defaultdict(list)
    for r in p1:
        if r["exp"] in ("E6", "E7", "E8", "E9"):
            by[(r["exp"], r["code"][:2])].append(r)
    metrics = [("zone_length", "Độ dài vùng"), ("head_on_zones", "Vùng đối đầu"), ("total_length", "Tổng độ dài"),
               ("n_zones", "Số vùng"), ("conflict_pairs", "Số cặp xung đột"), ("search_time", "Thời gian lập")]
    h, f = ratio_header("Nhóm", [n for _, n in metrics])
    rows = []
    for e, note in (("E6", "map_0, không fallback"), ("E7", "map_1, fallback"), ("E8", "map_1, fallback + soft_time_limit 1 s"),
                    ("E9", "map 0, 2, 3, 4, fallback")):
        m3, m5 = by[(e, "M3")], by[(e, "M5")]
        line = ratio_block(pair_by_key(m5, m3), [m for m, _ in metrics], rng, group_keys(("all",)))[0]
        line[0] = "%s (%s)" % (e, note)
        rows.append(line)
    s.table("Tỉ số M5 / M3 của bốn lượt chạy (gộp)", ["Lượt"] + h[1:], rows, f)
    rows = []
    for label, pred in group_keys(("all", "map_id", "N", "env", "kind")):
        line = [label]
        for e in ("E6", "E9"):
            for c in ("M3", "M5"):
                g = [r for r in by[(e, c)] if pred(r)]
                line.append(sum(r["success"] for r in g) / len(g) if g else None)
        rows.append(line)
    s.table("Tỉ lệ thành công", ["Nhóm", "E6 M3", "E6 M5 (không fallback)", "E9 M3", "E9 M5 (fallback)"], rows,
            ["text", "pct", "pct", "pct", "pct"])
    rows = []
    for c in ("M3", "M5"):
        g = by[("E9", c)]
        fails = defaultdict(int)
        for r in g:
            if not r["success"]:
                fails[r["fail_class"] or "?"] += 1
        rows.append([c, len(g), sum(r["success"] for r in g)] + [fails[x] for x in FAILS] +
                    [sum(1 for r in g if (r["soft_fallbacks"] or 0) > 0)])
    s.table("E9: số lần chạy và loại thất bại", ["Phương pháp", "Lần chạy", "Thành công"] + FAILS + ["Lần chạy có dùng fallback"],
            rows, ["text"] + ["int"] * 7)
    pairs = pair_by_key(by[("E9", "M5")], by[("E9", "M3")])
    s.table("E9: tỉ số M5 / M3 theo nhóm", h, ratio_block(pairs, [m for m, _ in metrics], rng, group_keys()), f)


def s_rq5(wb, p1, p2, rng):
    s = Sheet(wb, "7_E10_RQ5", "E10: giai đoạn 2 trên đường M3 và M5 của E9 (map 0, 2, 3, 4)", [20] + [12] * 10)
    rows = []
    for c in ("M3", "M5"):
        for label, pred in group_keys(("all", "N")):
            g = [r for r in p2 if r["code"] == c and pred(r)]
            pl = [r for r in g if r["planned"]]
            sm = lambda k: sum(r[k] or 0 for r in pl)
            rows.append(["%s, %s" % (c, label) if not label.startswith("Gộp") else "Gộp %s" % c, len(g), len(pl),
                         sum(bool(r["deadlock"]) for r in g), sum(r["repair"] == "flip" for r in g),
                         sum(r["repair"] == "priority" for r in g),
                         sm("total_wait") / sm("sum_of_costs") if sm("sum_of_costs") else None,
                         sm("makespan") / sm("makespan_free") if sm("makespan_free") else None,
                         min((r["min_sep"] for r in pl), default=None)])
    s.table("Kế hoạch, deadlock, thời gian chờ", ["Nhóm", "Lần chạy", "Có kế hoạch", "Deadlock (thứ tự mặc định)",
                                                  "Gỡ ở tầng 1 (đổi thứ tự)", "Gỡ ở tầng 2 (ưu tiên chung)",
                                                  "Phần chờ trong sum of costs", "Makespan / khi không chờ",
                                                  "Khoảng cách nhỏ nhất (m)"],
            rows, ["text", "int", "int", "int", "int", "int", "pct", "ratio", "s"])
    m3 = {(r["env"], r["map_id"], r["scenario"], r["trial"]): r for r in p2 if r["code"] == "M3" and r["planned"]}
    pairs = [(m3[k], r) for r in p2 if r["code"] == "M5" and r["planned"]
             for k in [(r["env"], r["map_id"], r["scenario"], r["trial"])] if k in m3]
    metrics = [("total_wait", "Tổng thời gian chờ"), ("makespan", "Makespan"), ("sum_of_costs", "Sum of costs")]
    h, f = ratio_header("Nhóm", [n for _, n in metrics])
    s.table("Tỉ số M5 / M3 (RQ5)", h, ratio_block(pairs, [m for m, _ in metrics], rng, group_keys()), f)
    # planning time against makespan saved, on the same pairs
    t = {}
    for r in p1:
        if r["exp"] == "E9" and r["success"]:
            t[(r["env"], r["map_id"], r["scenario"], r["trial"], r["code"][:2])] = r["search_time"]
    rows = []
    for label, pred in group_keys(("all", "N")):
        ps = [(b, a) for b, a in pairs if pred(b)]
        k = lambda r, c: (r["env"], r["map_id"], r["scenario"], r["trial"], c)
        ps = [(b, a) for b, a in ps if k(b, "M3") in t and k(a, "M5") in t]
        if not ps:
            continue
        rows.append([label, len(ps), float(np.mean([t[k(b, "M3")] for b, _ in ps])),
                     float(np.mean([t[k(a, "M5")] - t[k(b, "M3")] for b, a in ps])),
                     float(np.mean([b["makespan"] for b, _ in ps])), float(np.mean([b["makespan"] - a["makespan"] for b, a in ps]))])
    s.table("Lập lâu hơn để chạy nhanh hơn (trung bình mỗi kịch bản, v_max = 1 m/s)",
            ["Nhóm", "Số cặp", "Thời gian lập M3 (s)", "M5 lập lâu hơn (s)", "Makespan M3 (s)", "M5 rút makespan (s)"],
            rows, ["text", "int", "s", "s", "1", "1"])


def s_delay(wb, p2, rng):
    s = Sheet(wb, "8_E10E13_Tre", "E10–E13: robot bị trễ (mỗi robot, với xác suất p, dừng một lần U(0, d_max) giây)", [34] + [13] * 9)
    s.note("Theo thứ tự: robot chỉ vào vùng khi robot trước đã ra. Theo giờ cố định: mỗi robot giữ lịch của mình. Va chạm: hai tâm gần nhau dưới 0,5 m.")
    rows = []
    for eid, tag, name in DELAY_LEVELS:
        for c in ("M3", "M5"):
            pl = [r for r in p2 if r["code"] == c and r["planned"] and r["order_sum_" + tag] is not None]
            sm = lambda k, xs=pl: sum(r[k] or 0 for r in xs)
            rows.append(["%s: %s, %s" % (eid, name, c), len(pl), sm("delayed_robots_" + tag),
                         sum(r["order_min_sep_" + tag] < COLLIDE for r in pl),
                         sum(r["time_min_sep_" + tag] < COLLIDE for r in pl) / len(pl) if pl else None,
                         (sm("order_sum_" + tag) - sm("sum_of_costs")) / sm("delay_total_" + tag) if sm("delay_total_" + tag) else None,
                         sm("order_makespan_" + tag) / sm("makespan") if sm("makespan") else None])
    s.table("Theo mức trễ", ["Mức trễ, phương pháp", "Lần chạy có kế hoạch", "Số robot bị dừng", "Va chạm theo thứ tự",
                             "Tỉ lệ va chạm theo giờ cố định", "Thời gian tăng thêm / tổng thời gian dừng", "Makespan có trễ / không trễ"],
            rows, ["text", "int", "int", "int", "pct", "ratio", "ratio"])
    tag = "p0.5_d20"
    rows = []
    for label, pred in group_keys(("all", "N", "env")):
        line = [label]
        for c in ("M3", "M5"):
            pl = [r for r in p2 if r["code"] == c and r["planned"] and pred(r)]
            n = len(pl) or 1
            line += [sum(r["order_min_sep_" + tag] < COLLIDE for r in pl) / n,
                     sum(r["time_min_sep_" + tag] < COLLIDE for r in pl) / n,
                     sum((r["min_sep_uncoordinated"] or 9) < COLLIDE for r in pl) / n]
        rows.append(line)
    s.table("Tỉ lệ lần chạy có va chạm ở mức chính (p = 0,5; d_max = 20 s)",
            ["Nhóm", "M3 theo thứ tự", "M3 theo giờ cố định", "M3 không phối hợp", "M5 theo thứ tự", "M5 theo giờ cố định", "M5 không phối hợp"],
            rows, ["text"] + ["pct"] * 6)
    m3 = {(r["env"], r["map_id"], r["scenario"], r["trial"]): r for r in p2 if r["code"] == "M3" and r["planned"]}
    pairs = [(m3[k], r) for r in p2 if r["code"] == "M5" and r["planned"]
             for k in [(r["env"], r["map_id"], r["scenario"], r["trial"])] if k in m3]
    rows = []
    for eid, tg, name in DELAY_LEVELS:
        line = ratio_block(pairs, ["order_sum_" + tg, "order_makespan_" + tg], rng, group_keys(("all",)))[0]
        line[0] = "%s: %s" % (eid, name)
        rows.append(line)
    s.table("Tỉ số M5 / M3 khi có trễ (chạy theo thứ tự)", ["Mức trễ", "Số cặp", "Sum of costs", "CI 95%", "Makespan", "CI 95%"],
            rows, ["text", "int", "ratio", "text", "ratio", "text"])


def s_local(wb, p2, rng):
    s = Sheet(wb, "9_E14E15_TimKiem", "E14, E15: tìm kiếm cục bộ trên thứ tự qua vùng, sau / trước", [20] + [12] * 10)
    metrics = [("total_wait", "Tổng thời gian chờ"), ("sum_of_costs", "Sum of costs"), ("makespan", "Makespan")]
    for tag, limit, dims in (("ls300", 300, ("all", "map_id", "N", "env", "kind")), ("ls1000", 1000, ("all", "N"))):
        for c in ("M3", "M5"):
            own = [(r, r) for r in p2 if r["code"] == c and r["planned"] and r[tag + "_sum_of_costs"] is not None]
            get = lambda b, a, m, tag=tag: (b[m], a[tag + "_" + m])
            rows = ratio_block(own, [m for m, _ in metrics], rng, group_keys(dims), get)
            for line, (label, pred) in zip(rows, [g for g in group_keys(dims) if any(g[1](b) for b, _ in own)]):
                g = [b for b, _ in own if pred(b)]
                line[2:2] = [sum((b[tag + "_improve_changed"] or 0) > 0 for b in g), sum((b[tag + "_improve_evals"] or 0) >= limit for b in g)]
            h, f = ratio_header("Nhóm", [n for _, n in metrics])
            h[2:2] = ["Lần chạy có đổi thứ tự", "Chạm giới hạn %d" % limit]
            f[2:2] = ["int", "int"]
            s.table("%s, giới hạn %d lần lập lịch%s" % (c, limit, " (chỉ map_0)" if limit == 1000 else ""), ["Nhóm", "Số lần chạy"] + h[2:], rows, f)
    own3 = {(r["env"], r["map_id"], r["scenario"], r["trial"]): r for r in p2 if r["code"] == "M3" and r["planned"] and r["ls300_sum_of_costs"] is not None}
    pairs = [(own3[k], r) for r in p2 if r["code"] == "M5" and r["planned"] and r["ls300_sum_of_costs"] is not None
             for k in [(r["env"], r["map_id"], r["scenario"], r["trial"])] if k in own3]
    get = lambda b, a, m: (b["ls300_" + m], a["ls300_" + m])
    h, f = ratio_header("Nhóm", [n for _, n in metrics])
    s.table("M5 / M3 khi cả hai đã tìm kiếm (giới hạn 300)", h, ratio_block(pairs, [m for m, _ in metrics], rng, group_keys(("all", "N")), get), f)


# ------------------------------------------------------------------ per-run workbook

def runs_workbook(path, p1, p2):
    wb = Workbook(write_only=True)
    ws = wb.create_sheet("Huong_dan")
    ws.column_dimensions["A"].width = 26
    ws.column_dimensions["B"].width = 110
    guide = [
        ("Dữ liệu từng lần chạy", "Mỗi dòng là một lần chạy. Dùng để kiểm tra số trong KET_QUA_TONG_HOP.xlsx hoặc lọc theo cách khác (nút lọc ở dòng đầu mỗi sheet)."),
        ("P1_LanChay", "Giai đoạn 1, E1–E9: exp, env (môi trường), map_id, scenario, kind, N, trial, code (M0–M5, +I3 = rút gọn), config (E4, E5)."),
        ("", "success; fail_class; search_time (s, tổng thời gian lập của N robot); iterations; total_length (m); turn_total (rad); n_zones; "
             "conflict_pairs; zone_length (m); overlap_fraction; head_on_zones; endpoint_zones; *_raw: trước rút gọn; reserve_dropped; soft_fallbacks."),
        ("P2_LanChay", "Giai đoạn 2, E10, nối E11–E13 (cột có hậu tố mức trễ p0.5_d5, p0.5_d20, p0.5_d60, p1_d20) và E14, E15 (tiền tố ls300_, ls1000_)."),
        ("", "planned; deadlock; repair (flip/priority); makespan, sum_of_costs, total_wait (s); *_free: khi không chờ; min_sep (m); "
             "order_*: chạy theo thứ tự khi có trễ; time_*: theo giờ cố định; min_sep < 0,5 m là va chạm."),
    ]
    for a, b in guide:
        c1, c2 = WriteOnlyCell(ws, value=a), WriteOnlyCell(ws, value=b)
        c1.font = Font(bold=True)
        c2.alignment = Alignment(wrap_text=True, vertical="top")
        ws.append([c1, c2])
    for title, rows, cols in (("P1_LanChay", p1, ["exp", "env", "map_id", "scenario", "kind", "N", "trial", "code", "method", "config"] + P1_FIELDS),
                              ("P2_LanChay", p2, list(p2[0].keys()) if p2 else [])):
        ws = wb.create_sheet(title)
        ws.freeze_panes = "A2"
        head = []
        for h in cols:
            c = WriteOnlyCell(ws, value=h)
            c.font, c.fill = HEAD_FONT, HEAD_FILL
            head.append(c)
        ws.append(head)
        for r in rows:
            line = []
            for k in cols:
                v = r.get(k)
                if isinstance(v, bool):
                    v = int(v)
                elif isinstance(v, float):
                    v = None if v != v else round(v, 4)
                line.append(v)
            ws.append(line)
    wb.save(path)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--root", default=os.path.expanduser("~/rrt_results/multi"))
    p.add_argument("--dataset-root", default="/home/huy/rrt/dataset_maps_200x200")
    p.add_argument("--out", required=True)
    p.add_argument("--runs-out", help="per-run workbook; omit to build only the summary")
    a = p.parse_args()
    rng = np.random.default_rng(20261209)
    p1 = load_p1(a.root)
    p2 = load_p2(a.root)
    p2_counts = {e: len(load_jsonl(os.path.join(a.root, folder))) for e, folder, *_ in P2_EXPS}
    wb = Workbook()
    wb.remove(wb.active)
    s_guide(wb)
    s_experiments(wb, a.root, p1, p2_counts)
    s_maps(wb, a.dataset_root, p1, p2)
    s_e2(wb, p1, rng)
    print("E2", flush=True)
    s_e3(wb, p1, rng)
    s_sweep(wb, p1, rng)
    s_rq3(wb, p1, rng)
    print("RQ3", flush=True)
    s_rq5(wb, p1, p2, rng)
    s_delay(wb, p2, rng)
    s_local(wb, p2, rng)
    wb.save(a.out)
    print("saved", a.out, flush=True)
    if a.runs_out:
        runs_workbook(a.runs_out, p1, p2)
        print("saved", a.runs_out)


if __name__ == "__main__":
    main()
