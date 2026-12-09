#!/usr/bin/env python3
"""Build one Excel workbook with the statistics of every multi-robot experiment (phase 1 and 2).

The workbook is a reference: every number comes from the raw results in --root (WSL folder
~/rrt_results/multi), nothing is typed in by hand. Sheets:
  00_Doc_truoc     how to read the workbook, conventions, column meanings
  01_Thi_nghiem    list of experiments E1..E15: date, aim, data, configuration, number of runs
  P1_ThanhCong     phase 1: runs, success, failure classes, medians, per experiment x method x group
  P1_GhepCap       phase 1: paired ratios (ratio of sums, 95% bootstrap CI over scenarios)
  P1_Sweep         phase 1: I1 parameter sweep on map_1, every config against the reserve base
  P2_TongHop       phase 2: plans, deadlocks, waits, collisions per execution, per method x group
  P2_GhepCap       phase 2: paired ratios M5 / M3 and local search after / before
  P1_LanChay       phase 1: one row per run (scenario x method x trial) of every experiment
  P2_LanChay       phase 2: one row per run, every delay level and local search joined

Run in WSL (needs numpy, openpyxl):
  python3 build_results_xlsx.py --root ~/rrt_results/multi --out docs/data/KET_QUA_TONG_HOP.xlsx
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

CODE = {"connect+independent": "M0", "fconnect+independent": "M1", "connect+reserve": "M2",
        "fconnect+reserve": "M3", "fconnect+separated": "M4", "fconnect+aware": "M5"}
COLLIDE = 0.5  # 2r: two robot centres closer than this collide

# Phase 1 experiments: id, folder (relative to --root), date, aim, what ran, configuration
P1_EXPS = [
    ("E1", "probe/results", "11/11/2026", "Thăm dò: chốt giới hạn thời gian, ước lượng thời gian chạy",
     "map_0 × 15 môi trường, 20 kịch bản/bản đồ, M0–M4", "paper_table1_final.json; 5 s/lần gọi, 60 s/cả N robot"),
    ("E2", "full/analysis/results_rezoned", "11–16/11/2026 (vùng tính lại 22/11)", "Baseline RQ1, RQ2, RQ4",
     "75 bản đồ (15 môi trường × map 0–4), 200 kịch bản/bản đồ, M0–M4 (M4 chỉ N ≤ 8)", "paper_table1_final.json; 5 s / 60 s; không rút gọn"),
    ("E3", "i3/results_rezoned", "21/11/2026 (vùng tính lại 22/11)", "I3 rút gọn đường: so trước/sau trên cùng đường",
     "map_0 × 15 môi trường, M0–M3, --shortcut", "Như E2 + shortcut. Máy chậm ×2,5: chỉ dùng số liệu hình học"),
    ("E4", "i1_sweep", "29/11/2026", "I1 quét tham số, vòng 1 (chưa có soft_push_safe)",
     "map_1 × 4 môi trường (blobs_20, flappy_10, narrow_10, rooms_10), 40 kịch bản", "soft_cost c, soft_push p, soft_radius r theo tên cấu hình"),
    ("E5", "i1_sweep_safe", "29/11/2026", "I1 quét tham số, vòng 2 (soft_push_safe) và thứ tự lập",
     "map_1 × 4 môi trường, 40 kịch bản", "Như E4 + soft_push_safe; hậu tố _short_first/_long_first là thứ tự lập"),
    ("E6", "i1_rq3/results", "29–30/11/2026", "RQ3: M5 (I1) so với M3, chưa có fallback",
     "map_0 × 15 môi trường, M3 và M5, cả hai rút gọn", "c10_p2_r0.6, safe, thứ tự index"),
    ("E7", "i1_fb_map1/results", "30/11/2026", "Kiểm soft_fallback trên map chỉnh tham số",
     "map_1, M3 và M5 + fallback", "Như E6 + soft_fallback"),
    ("E8", "i1_fbt_map1/results", "01/12/2026", "Thử soft_time_limit 1 s (không dùng)",
     "map_1, M3 và M5 + fallback + soft_time_limit", "Như E7 + soft_time_limit 1 s"),
    ("E9", "i1_rq3_fb/results", "01–05/12/2026", "RQ3 chính: M5 + fallback so với M3",
     "map 0, 2, 3, 4 × 15 môi trường, M3 và M5, cả hai rút gọn", "Như E7 (c10_p2_r0.6, safe, fallback)"),
]
# Phase 2 experiments: id, folder, date, aim, options of coordinate_multi.py
P2_EXPS = [
    ("E10", "rq5", "06/12/2026", "RQ5: giai đoạn 2 trên đường M3 và M5 của E9; mức trễ chính",
     "--check --delay-p 0.5 --delay-max 20 (eps 0,2; v_max 1; flip+priority)"),
    ("E11", "rq5_delay_p05_d5", "07/12/2026", "Độ nhạy theo mức trễ: trễ nhỏ", "--check --delay-p 0.5 --delay-max 5"),
    ("E12", "rq5_delay_p05_d60", "07/12/2026", "Độ nhạy theo mức trễ: trễ rất lớn", "--check --delay-p 0.5 --delay-max 60"),
    ("E13", "rq5_delay_p10_d20", "07/12/2026", "Độ nhạy theo mức trễ: mọi robot đều dừng", "--check --delay-p 1 --delay-max 20"),
    ("E14", "rq5_ls", "07/12/2026", "Tìm kiếm cục bộ trên thứ tự, giới hạn 300", "Như E10 + --improve local --max-evals 300"),
    ("E15", "rq5_ls1000", "07/12/2026", "Tìm kiếm cục bộ, giới hạn 1000 (chỉ map_0)", "Như E10 + --improve local --max-evals 1000"),
]
DELAY_LEVELS = [("E10", "p0.5_d20"), ("E11", "p0.5_d5"), ("E12", "p0.5_d60"), ("E13", "p1_d20")]

P1_FIELDS = ["success", "fail_class", "attempts", "reserve_dropped", "soft_fallbacks", "search_time", "map_time",
             "shortcut_time", "zone_time", "iterations", "nodes", "total_length", "max_length", "turn_total", "turn_max",
             "n_zones", "conflict_pairs", "endpoint_zones", "head_on_zones", "same_dir_zones", "zone_length",
             "overlap_fraction", "total_length_raw", "turn_total_raw", "n_zones_raw", "conflict_pairs_raw",
             "head_on_zones_raw", "zone_length_raw", "overlap_fraction_raw"]
RATIO_METRICS = ["search_time", "iterations", "total_length", "turn_total", "n_zones", "zone_length",
                 "head_on_zones", "conflict_pairs", "overlap_fraction"]


def rnd(x, k=4):
    if isinstance(x, float):
        if x != x or x in (float("inf"), float("-inf")):
            return None
        return round(x, k)
    return x


def ratio_ci(b, a, rng, n=2000):
    """Ratio of sums a / b and its 95% bootstrap interval, resampling the pairs."""
    b, a = np.asarray(b, float), np.asarray(a, float)
    if len(b) == 0 or b.sum() <= 0:
        return None, None, None
    idx = rng.integers(0, len(b), size=(n, len(b)), dtype=np.int32)
    rs = a[idx].sum(1) / np.maximum(b[idx].sum(1), 1e-12)
    return round(float(a.sum() / b.sum()), 4), round(float(np.percentile(rs, 2.5)), 4), round(float(np.percentile(rs, 97.5)), 4)


def groups_of(row, dims=("N", "env", "kind", "map_id")):
    yield ("Tất cả", "tất cả")
    for d in dims:
        yield (d, row[d])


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
        for eid, tag in DELAY_LEVELS:
            src = r if eid == "E10" else levels[eid].get(key, {})
            for k in ("delayed_robots", "delay_total", "order_makespan", "order_sum", "order_min_sep",
                      "time_makespan", "time_sum", "time_min_sep"):
                row["%s_%s" % (k, tag)] = src.get(k)
        for tag, src in (("ls300", ls.get(key, {})), ("ls1000", ls1000.get(key, {}))):
            for k in ("improve_evals", "improve_rounds", "improve_changed", "makespan", "sum_of_costs", "total_wait", "min_sep"):
                row["%s_%s" % (tag, k)] = src.get(k)
        rows.append(row)
    return rows


# ------------------------------------------------------------------ writing helpers

HEAD_FONT = Font(bold=True, color="FFFFFF")
HEAD_FILL = PatternFill("solid", fgColor="305496")
TITLE_FONT = Font(bold=True, size=13)


def sheet(wb, title, header, widths=None, freeze="A2"):
    ws = wb.create_sheet(title)
    for i, w in enumerate(widths or [], start=1):
        ws.column_dimensions[_col(i)].width = w
    ws.freeze_panes = freeze
    cells = []
    for h in header:
        c = WriteOnlyCell(ws, value=h)
        c.font, c.fill = HEAD_FONT, HEAD_FILL
        c.alignment = Alignment(wrap_text=True, vertical="top")
        cells.append(c)
    ws.append(cells)
    return ws


def _col(i):
    s = ""
    while i:
        i, r = divmod(i - 1, 26)
        s = chr(65 + r) + s
    return s


# ------------------------------------------------------------------ phase 1 statistics

def p1_success(wb, rows):
    head = ["Thí nghiệm", "Mã PP", "Phương pháp (tên trong code)", "Cấu hình", "Nhóm theo", "Giá trị nhóm", "Số lần chạy",
            "Thành công", "Tỉ lệ thành công", "planner_limit", "time_total", "blocked", "no_path",
            "Trung vị thời gian lập (s)", "Trung vị tổng độ dài (m)", "Trung vị số vùng", "Trung vị độ dài vùng (m)",
            "Trung vị tỉ lệ chồng chéo", "Trung vị số cặp xung đột", "Số lần chạy có vùng chứa đầu/đích", "Số lần bỏ giữ chỗ",
            "Số lần fallback (M5)"]
    ws = sheet(wb, "P1_ThanhCong", head, [8, 9, 22, 18, 9, 16] + [11] * 16)
    agg = defaultdict(list)
    for r in rows:
        for g, v in groups_of(r):
            agg[(r["exp"], r["code"], r["method"], r["config"], g, v)].append(r)

    def order(k):
        e, code, m, cfg, g, v = k
        gi = ["Tất cả", "N", "env", "kind", "map_id"].index(g)
        return (int(e[1:]), cfg, code, gi, str(v).zfill(4) if g == "N" else str(v))

    for k in sorted(agg, key=order):
        rs = agg[k]
        ok = [r for r in rs if r["success"]]
        fc = defaultdict(int)
        for r in rs:
            if not r["success"]:
                fc[r["fail_class"] or "?"] += 1

        def med(f):
            v = [r[f] for r in ok if r[f] is not None]
            return rnd(float(np.median(v))) if v else None

        ws.append(list(k) + [len(rs), len(ok), rnd(len(ok) / len(rs)), fc["planner_limit"], fc["time_total"], fc["blocked"],
                             fc["no_path"], med("search_time"), med("total_length"), med("n_zones"), med("zone_length"),
                             med("overlap_fraction"), med("conflict_pairs"), sum(1 for r in ok if (r["endpoint_zones"] or 0) > 0),
                             sum(1 for r in rs if (r["reserve_dropped"] or 0) > 0), sum(r["soft_fallbacks"] or 0 for r in rs)])


P1_PAIRS = [("E1", "M1", "M0"), ("E1", "M3", "M1"), ("E1", "M4", "M3"),
            ("E2", "M1", "M0"), ("E2", "M2", "M0"), ("E2", "M3", "M1"), ("E2", "M3", "M2"), ("E2", "M4", "M3"),
            ("E6", "M5+I3", "M3+I3"), ("E7", "M5+I3", "M3+I3"), ("E8", "M5+I3", "M3+I3"), ("E9", "M5+I3", "M3+I3")]


def paired_rows(rs_a, rs_b, key):
    a = {key(r): r for r in rs_a if r["success"]}
    return [(b, a[key(b)]) for b in rs_b if b["success"] and key(b) in a]


def p1_pairs(wb, rows, rng):
    head = ["So sánh", "Thí nghiệm", "Nhóm theo", "Giá trị nhóm", "Số cặp (cả hai thành công)"]
    for m in RATIO_METRICS:
        head += [m + " (tỉ số)", "CI thấp", "CI cao"]
    ws = sheet(wb, "P1_GhepCap", head, [22, 8, 9, 16, 10] + [10] * (3 * len(RATIO_METRICS)))
    by = defaultdict(list)
    for r in rows:
        by[(r["exp"], r["code"], r["config"])].append(r)
    key = lambda r: (r["env"], r["map_id"], r["scenario"], r["trial"])
    for exp, ca, cb in P1_PAIRS:
        pairs = paired_rows(by[(exp, ca, "")], by[(exp, cb, "")], key)
        _write_pair_groups(ws, "%s / %s" % (ca, cb), exp, pairs, rng,
                           lambda b, a, m: (b[m], a[m]))
    # I3: after / before on the same run
    for code in ("M0+I3", "M1+I3", "M2+I3", "M3+I3"):
        pairs = [(r, r) for r in by[("E3", code, "")] if r["success"]]
        _write_pair_groups(ws, "%s: sau / trước rút gọn" % code, "E3", pairs, rng, _raw_vs_final)


def _raw_vs_final(b, a, m):
    if m in ("search_time", "iterations"):
        return None, None
    raw = b.get(m + "_raw")
    return raw, a[m]


def _write_pair_groups(ws, name, exp, pairs, rng, get):
    groups = defaultdict(list)
    for b, a in pairs:
        for g, v in groups_of(b):
            groups[(g, v)].append((b, a))
    order = lambda k: (["Tất cả", "N", "env", "kind", "map_id"].index(k[0]), str(k[1]).zfill(4) if k[0] == "N" else str(k[1]))
    for gk in sorted(groups, key=order):
        ps = groups[gk]
        line = [name, exp, gk[0], gk[1], len(ps)]
        for m in RATIO_METRICS:
            vb, va = [], []
            for b, a in ps:
                x, y = get(b, a, m)
                if x is None or y is None:
                    break
                vb.append(x)
                va.append(y)
            line += list(ratio_ci(vb, va, rng)) if len(vb) == len(ps) and ps else [None, None, None]
        ws.append(line)


def p1_sweep(wb, rows, rng):
    head = ["Thí nghiệm", "Cấu hình", "Môi trường", "Lần chạy base / cấu hình", "Thành công base", "Thành công cấu hình",
            "Số cặp", "Độ dài vùng (tỉ số)", "CI thấp", "CI cao", "Tổng độ dài (tỉ số)", "CI thấp", "CI cao",
            "Thời gian lập (tỉ số)", "CI thấp", "CI cao", "Số vòng lặp (tỉ số)", "Số vùng (tỉ số)", "Số cặp xung đột (tỉ số)"]
    ws = sheet(wb, "P1_Sweep", head, [8, 26, 12] + [11] * 16)
    by = defaultdict(list)
    for r in rows:
        if r["exp"] in ("E4", "E5"):
            by[(r["exp"], r["config"], r["env"])].append(r)
    key = lambda r: (r["scenario"], r["trial"])
    for (exp, cfg, env) in sorted(by):
        if cfg == "base":
            continue
        base = by.get((exp, "base", env), [])
        rs = by[(exp, cfg, env)]
        pairs = paired_rows(rs, base, key)
        line = [exp, cfg, env, "%d / %d" % (len(base), len(rs)), sum(r["success"] for r in base), sum(r["success"] for r in rs), len(pairs)]
        for m in ("zone_length", "total_length", "search_time"):
            line += list(ratio_ci([b[m] for b, _ in pairs], [a[m] for _, a in pairs], rng))
        for m in ("iterations", "n_zones", "conflict_pairs"):
            line.append(ratio_ci([b[m] for b, _ in pairs], [a[m] for _, a in pairs], rng, n=10)[0])
        ws.append(line)


# ------------------------------------------------------------------ phase 2 statistics

def p2_summary(wb, rows):
    head = ["Mã PP", "Nhóm theo", "Giá trị nhóm", "Số lần chạy", "Có kế hoạch", "Deadlock với thứ tự mặc định",
            "Gỡ bằng đổi thứ tự", "Gỡ bằng thứ tự ưu tiên chung", "Ràng buộc đầu/đích ngược nhau",
            "Tổng makespan (s)", "Tổng sum of costs (s)", "Tổng thời gian chờ (s)", "Phần chờ trong sum of costs",
            "Makespan / makespan khi không chờ", "Khoảng cách nhỏ nhất theo kế hoạch (m)", "Va chạm: không phối hợp"]
    for _, tag in DELAY_LEVELS:
        head += ["Va chạm theo thứ tự, %s" % tag, "Va chạm theo giờ cố định, %s" % tag,
                 "Sum of costs tăng thêm / tổng thời gian dừng, %s" % tag]
    head += ["LS300: số lần chạy đổi thứ tự", "LS300: chạm giới hạn 300", "LS300: chờ sau/trước", "LS300: sum sau/trước",
             "LS300: makespan sau/trước", "LS300: va chạm"]
    ws = sheet(wb, "P2_TongHop", head, [7, 9, 16] + [12] * (len(head) - 3))
    agg = defaultdict(list)
    for r in rows:
        for g, v in groups_of(r):
            agg[(r["code"], g, v)].append(r)
    order = lambda k: (k[0], ["Tất cả", "N", "env", "kind", "map_id"].index(k[1]), str(k[2]).zfill(4) if k[1] == "N" else str(k[2]))
    for k in sorted(agg, key=order):
        rs = agg[k]
        pl = [r for r in rs if r["planned"]]
        s = lambda f, xs=pl: sum(r[f] or 0 for r in xs)
        line = list(k) + [len(rs), len(pl), sum(bool(r["deadlock"]) for r in rs), sum(r["repair"] == "flip" for r in rs),
                          sum(r["repair"] == "priority" for r in rs), sum((r["endpoint_conflicts"] or 0) > 0 for r in rs),
                          rnd(s("makespan")), rnd(s("sum_of_costs")), rnd(s("total_wait")),
                          rnd(s("total_wait") / s("sum_of_costs")) if s("sum_of_costs") else None,
                          rnd(s("makespan") / s("makespan_free")) if s("makespan_free") else None,
                          rnd(min((r["min_sep"] for r in pl), default=None)),
                          sum((r["min_sep_uncoordinated"] or 9) < COLLIDE for r in pl)]
        for _, tag in DELAY_LEVELS:
            have = [r for r in pl if r["order_sum_" + tag] is not None]
            extra = s("order_sum_" + tag, have) - s("sum_of_costs", have)
            stop = s("delay_total_" + tag, have)
            line += [sum(r["order_min_sep_" + tag] < COLLIDE for r in have), sum(r["time_min_sep_" + tag] < COLLIDE for r in have),
                     rnd(extra / stop) if stop else None]
        ls = [r for r in pl if r["ls300_sum_of_costs"] is not None]
        line += [sum((r["ls300_improve_changed"] or 0) > 0 for r in ls), sum((r["ls300_improve_evals"] or 0) >= 300 for r in ls),
                 rnd(s("ls300_total_wait", ls) / s("total_wait", ls)) if s("total_wait", ls) else None,
                 rnd(s("ls300_sum_of_costs", ls) / s("sum_of_costs", ls)) if ls else None,
                 rnd(s("ls300_makespan", ls) / s("makespan", ls)) if ls else None,
                 sum((r["ls300_min_sep"] or 9) < COLLIDE for r in ls)]
        ws.append(line)


def p2_pairs(wb, rows, rng):
    metrics = [("total_wait", "Tổng thời gian chờ"), ("makespan", "Makespan"), ("sum_of_costs", "Sum of costs")]
    metrics += [("order_sum_" + tag, "Sum of costs theo thứ tự, trễ " + tag) for _, tag in DELAY_LEVELS]
    metrics += [("ls300_total_wait", "Chờ sau LS300"), ("ls300_makespan", "Makespan sau LS300"), ("ls300_sum_of_costs", "Sum sau LS300")]
    head = ["So sánh", "Nhóm theo", "Giá trị nhóm", "Số cặp"]
    for _, name in metrics:
        head += [name, "CI thấp", "CI cao"]
    ws = sheet(wb, "P2_GhepCap", head, [26, 9, 16, 9] + [10] * (3 * len(metrics)))
    m3 = {(r["env"], r["map_id"], r["scenario"], r["trial"]): r for r in rows if r["code"] == "M3" and r["planned"]}
    pairs = [(m3[k], r) for r in rows if r["code"] == "M5" and r["planned"]
             for k in [(r["env"], r["map_id"], r["scenario"], r["trial"])] if k in m3]
    _p2_groups(ws, "M5 / M3 (ghép cặp kịch bản)", pairs, metrics, rng, lambda b, a, m: (b[m], a[m]))
    # local search: each method against its own start
    ls_metrics = [("total_wait", "ls300_total_wait"), ("makespan", "ls300_makespan"), ("sum_of_costs", "ls300_sum_of_costs")]
    for code in ("M3", "M5"):
        own = [(r, r) for r in rows if r["code"] == code and r["planned"] and r["ls300_sum_of_costs"] is not None]
        _p2_groups(ws, "%s: sau LS300 / thứ tự ban đầu" % code, own,
                   [(after, before) for before, after in ls_metrics], rng, lambda b, a, m: (b[m[1]], a[m[0]]), single=True)
        own1000 = [(r, r) for r in rows if r["code"] == code and r["planned"] and r["ls1000_sum_of_costs"] is not None]
        _p2_groups(ws, "%s: sau LS1000 / thứ tự ban đầu (map_0)" % code, own1000,
                   [("ls1000_total_wait", "total_wait"), ("ls1000_makespan", "makespan"), ("ls1000_sum_of_costs", "sum_of_costs")],
                   rng, lambda b, a, m: (b[m[1]], a[m[0]]), single=True)


def _p2_groups(ws, name, pairs, metrics, rng, get, single=False):
    groups = defaultdict(list)
    for b, a in pairs:
        for g, v in groups_of(b):
            groups[(g, v)].append((b, a))
    order = lambda k: (["Tất cả", "N", "env", "kind", "map_id"].index(k[0]), str(k[1]).zfill(4) if k[0] == "N" else str(k[1]))
    for gk in sorted(groups, key=order):
        ps = groups[gk]
        line = [name, gk[0], gk[1], len(ps)]
        for m in metrics:
            key = m if single else m[0]
            vb, va = zip(*[get(b, a, key) for b, a in ps])
            if any(x is None for x in vb + va):
                line += [None, None, None]
            else:
                line += list(ratio_ci(vb, va, rng))
        ws.append(line)


# ------------------------------------------------------------------ run sheets and front matter

def write_runs(wb, title, rows, cols):
    ws = sheet(wb, title, cols, [11] * len(cols))
    for r in rows:
        ws.append([rnd(r.get(c)) if not isinstance(r.get(c), bool) else int(r.get(c)) for c in cols])


def front(wb, p1_rows, p2_rows):
    ws = wb.create_sheet("00_Doc_truoc")
    ws.column_dimensions["A"].width = 30
    ws.column_dimensions["B"].width = 120
    lines = [
        ("Thống kê toàn bộ kết quả thí nghiệm đa robot (giai đoạn 1 và 2)", None),
        ("Tạo bằng", "build_results_xlsx.py, từ dữ liệu thô trong WSL ~/rrt_results/multi. Không có số nào gõ tay. Chạy lại script là có lại đúng file này."),
        ("Số dòng", "P1_LanChay: %d lần chạy giai đoạn 1. P2_LanChay: %d lần chạy giai đoạn 2." % (len(p1_rows), len(p2_rows))),
        ("", ""),
        ("CÁC SHEET", None),
        ("01_Thi_nghiem", "Danh sách thí nghiệm E1–E15: ngày, mục đích, dữ liệu, cấu hình, thư mục kết quả."),
        ("P1_ThanhCong", "Giai đoạn 1: số lần chạy, thành công, loại thất bại, trung vị các chỉ số; theo thí nghiệm × phương pháp × nhóm."),
        ("P1_GhepCap", "Giai đoạn 1: tỉ số ghép cặp giữa hai phương pháp (hoặc sau/trước rút gọn), kèm CI 95%."),
        ("P1_Sweep", "Giai đoạn 1: quét tham số I1 trên map_1, mỗi cấu hình so với base (M3) cùng môi trường."),
        ("P2_TongHop", "Giai đoạn 2: kế hoạch, deadlock, thời gian chờ, va chạm theo từng cách chạy và mức trễ, tìm kiếm cục bộ."),
        ("P2_GhepCap", "Giai đoạn 2: tỉ số M5/M3 ghép cặp; tìm kiếm cục bộ sau/trước của từng phương pháp."),
        ("P1_LanChay", "Mỗi dòng là một lần chạy giai đoạn 1 (một kịch bản × một phương pháp × một lần thử) của mọi thí nghiệm E1–E9. Lọc bằng nút lọc ở dòng đầu."),
        ("P2_LanChay", "Mỗi dòng là một lần chạy giai đoạn 2 (E10), nối thêm các mức trễ E11–E13 và tìm kiếm cục bộ E14, E15 theo khoá (bản đồ, kịch bản, lần thử, phương pháp)."),
        ("", ""),
        ("QUY ƯỚC", None),
        ("Mã phương pháp", "M0 connect+independent (RRT-Connect, mỗi robot độc lập); M1 fconnect+independent (RRT-FConnect độc lập); "
                            "M2 connect+reserve (RRT-Connect + giữ chỗ đầu/đích); M3 fconnect+reserve (RRT-FConnect + giữ chỗ, phương pháp chuẩn); "
                            "M4 fconnect+separated (tách hẳn: đường đã lập thành vật cản); M5 fconnect+aware (M3 + I1, planner biết đường robot trước). "
                            "Hậu tố +I3: có rút gọn đường (cờ --shortcut)."),
        ("Robot, khoảng cách", "Robot là đĩa bán kính r = 0,25 m; lề m = 0,1 m; D = 2r + m = 0,6 m. Vùng giao nhau: chỗ hai đường cách nhau dưới D. Va chạm (giai đoạn 2): hai tâm robot gần nhau dưới 2r = 0,5 m."),
        ("Bản đồ", "200 × 200 m, ô 0,5 m. env = môi trường (blobs/narrow/flappy/rooms + mật độ, _gapW = khe rộng W m). map_id 0–4. map_1 dùng để chỉnh tham số I1, không dùng để đánh giá RQ3, RQ5."),
        ("Kịch bản", "kind: random_50, random_150 (đầu-đích ngẫu nhiên, cách ≥ 50/150 m), parallel (dải dưới lên dải trên, cùng thứ tự), "
                     "crossing (đích đảo thứ tự, đường buộc cắt nhau), swap (xen kẽ robot đi ngược chiều). N = 2, 4, 8, 16. "
                     "Số kịch bản: mỗi loại 40 số liên tiếp (random_50 0–39, random_150 40–79, parallel 80–119, crossing 120–159, swap 160–199); trong một loại, mỗi N 10 số."),
        ("Thành công (giai đoạn 1)", "Mọi robot có đường trong giới hạn: 5 s mỗi lần gọi planner, 60 s cho cả N robot. Dữ liệu E2, E3 đã tính lại vùng (22/11) và qua kiểm tra độc lập với 0 vi phạm."),
        ("Loại thất bại", "planner_limit: BFS xác nhận có đường nhưng planner hết 5 s. time_total: hết 60 s cho cả N robot. blocked: chỉ M4, đường đã lập chặn hết lối. no_path: BFS không nối được (không được xảy ra)."),
        ("Đơn vị", "Thời gian lập: giây (tổng các lần gọi planner của N robot). Độ dài: mét, đo trên mặt phẳng XY. Giai đoạn 2: v_max = 1 m/s nên giây = mét đi được."),
        ("Chỉ số vùng", "n_zones: số vùng; conflict_pairs: số cặp robot có ít nhất một vùng; zone_length: tổng độ dài vùng (trung bình trên hai đường của mỗi vùng); "
                        "overlap_fraction: phần tổng độ dài đường nằm trong ít nhất một vùng; head_on_zones: vùng đối đầu (dài ≥ 5D, hai robot đi ngược chiều); "
                        "endpoint_zones: vùng chứa điểm đầu hoặc đích. Hậu tố _raw: đường trước khi rút gọn (chỉ khi có I3)."),
        ("Tỉ số ghép cặp", "Tỉ số = tổng của phương pháp A / tổng của phương pháp B, chỉ trên các kịch bản (bản đồ, kịch bản, lần thử) mà cả hai thành công. "
                           "Dưới 1 nghĩa là A nhỏ hơn B. CI 95% bằng bootstrap 2000 lần trên các cặp; tính lại trong script này nên có thể lệch vài phần nghìn so với bảng trong tài liệu, giá trị tỉ số thì trùng."),
        ("Nhóm theo", "Tất cả; N (số robot); env (môi trường); kind (loại kịch bản); map_id (bản đồ)."),
        ("Giai đoạn 2", "planned: có kế hoạch. deadlock: thứ tự mặc định ('ai tới trước đi trước') tạo chu trình. repair: flip (đổi thứ tự trong chu trình) hoặc priority (thứ tự ưu tiên chung). "
                        "makespan: lúc robot cuối tới đích; sum_of_costs: tổng thời gian tới đích của mọi robot; total_wait = sum_of_costs − tổng độ dài/v_max. "
                        "*_free: khi không ai phải chờ."),
        ("Mức trễ", "Mỗi robot, với xác suất p, dừng một lần U(0, d_max) giây ở điểm ngẫu nhiên. Tag: p0.5_d20 (mức chính, E10), p0.5_d5 (E11), p0.5_d60 (E12), p1_d20 (E13)."),
        ("Cách chạy khi có trễ", "order_*: theo thứ tự (robot chỉ vào vùng khi robot trước đã ra). time_*: theo giờ cố định (robot giữ lịch của mình, chỉ lùi phần sau lần dừng). "
                                 "min_sep_uncoordinated: mọi robot cùng xuất phát, không chờ. Cột *_min_sep < 0,5 m là va chạm."),
        ("Tìm kiếm cục bộ", "ls300_* (E14), ls1000_* (E15, chỉ map_0): kế hoạch sau leo đồi trên thứ tự; improve_evals: số lần lập lịch đã dùng; improve_changed: số vùng đổi thứ tự."),
        ("Dữ liệu trống", "Ô trống: không áp dụng (ví dụ chỉ số đường khi lần chạy thất bại; _raw khi không rút gọn; ls1000 ngoài map_0)."),
    ]
    for a, b in lines:
        c1 = WriteOnlyCell(ws, value=a)
        if b is None:
            c1.font = TITLE_FONT
        c2 = WriteOnlyCell(ws, value=b)
        c2.alignment = Alignment(wrap_text=True, vertical="top")
        ws.append([c1, c2])


def exp_sheet(wb, root, p1_rows, p2_rows):
    head = ["Mã", "Giai đoạn", "Ngày", "Mục đích", "Dữ liệu và phương pháp", "Cấu hình", "Thư mục kết quả (trong ~/rrt_results/multi)", "Số lần chạy", "Thành công / có kế hoạch"]
    ws = sheet(wb, "01_Thi_nghiem", head, [6, 9, 18, 40, 45, 40, 30, 11, 14])
    cnt, ok = defaultdict(int), defaultdict(int)
    for r in p1_rows:
        cnt[r["exp"]] += 1
        ok[r["exp"]] += bool(r["success"])
    for eid, folder, date, aim, what, cfg in P1_EXPS:
        ws.append([eid, 1, date, aim, what, cfg, folder, cnt[eid], ok[eid]])
    for eid, folder, date, aim, cfg in P2_EXPS:
        n = len(load_jsonl(os.path.join(root, folder)))
        what = "Mọi lần chạy thành công của M3 và M5 ở E9" if eid != "E15" else "Như E10, chỉ map_0"
        ws.append([eid, 2, date, aim, what, "coordinate_multi.py " + cfg, folder, n, n])


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--root", default=os.path.expanduser("~/rrt_results/multi"))
    p.add_argument("--out", required=True)
    a = p.parse_args()
    rng = np.random.default_rng(20261209)
    p1 = load_p1(a.root)
    p2 = load_p2(a.root)
    wb = Workbook(write_only=True)
    front(wb, p1, p2)
    exp_sheet(wb, a.root, p1, p2)
    p1_success(wb, p1)
    print("P1_ThanhCong", flush=True)
    p1_pairs(wb, p1, rng)
    print("P1_GhepCap", flush=True)
    p1_sweep(wb, p1, rng)
    p2_summary(wb, p2)
    p2_pairs(wb, p2, rng)
    print("P2 done", flush=True)
    write_runs(wb, "P1_LanChay", p1, ["exp", "env", "map_id", "scenario", "kind", "N", "trial", "code", "method", "config"] + P1_FIELDS)
    cols2 = list(p2[0].keys()) if p2 else []
    write_runs(wb, "P2_LanChay", p2, cols2)
    wb.save(a.out)
    print("saved", a.out)


if __name__ == "__main__":
    main()
