#!/usr/bin/env python3
"""Create reproducible M0-M4 Markdown tables, JSON summaries and report figures.

Raw paths remain in the results folder. Summaries retain scalar metrics only.
All paired ratios use jointly successful runs on the same map/scenario/trial.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import gzip
import json
from pathlib import Path
import platform

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from analyze_multi import load_runs
import multi_common as mc
from plot_multi_paths import piece

METHODS = ['connect+independent', 'fconnect+independent', 'connect+reserve',
           'fconnect+reserve', 'fconnect+separated']
CODES = dict(zip(METHODS, ['M0', 'M1', 'M2', 'M3', 'M4']))
COLORS = ['#4477aa', '#ee6677', '#228833', '#aa3377', '#ccbb44']
FIELDS = ['total_length', 'n_zones', 'conflict_pairs', 'overlap_fraction',
          'endpoint_zones', 'head_on_zones', 'search_time', 'map_time', 'zone_time', 'planning_time', 'stage1_time']
COMPARISONS = [('M1/M0', METHODS[1], METHODS[0]), ('M3/M1', METHODS[3], METHODS[1]),
               ('M3/M2', METHODS[3], METHODS[2]), ('M4/M3', METHODS[4], METHODS[3])]


def quantiles(rows, field):
    v = [r[field] for r in rows if field in r]
    return [float(x) for x in np.percentile(v, [25, 50, 75])] if v else None


def summary(rows, rng, samples):
    ok = [r for r in rows if r['success']]
    n, k = len(rows), len(ok)
    ci = np.percentile(rng.binomial(n, k / n, samples) / n, [2.5, 97.5]) if n else [np.nan, np.nan]
    return dict(n=n, ok=k, success=k/n if n else None, success_ci=ci.tolist(),
                planner_ok=sum(r.get('planner_success',r['success']) for r in rows),
                costs={f: quantiles(ok, f) for f in FIELDS},
                search_all=quantiles(rows, 'search_time'),
                endpoint_positive=sum(r.get('endpoint_zones', 0) > 0 for r in ok),
                reserve_dropped=sum(r.get('reserve_dropped', 0) for r in rows),
                failures=dict(Counter(r['fail_class'] for r in rows if not r['success'])))


def paired(rows, a, b, rng, samples):
    lookup = {(r['scenario_key'], r['trial'], r['method']): r for r in rows}
    pairs = []
    for r in rows:
        if r['method'] != a or not r['success']:
            continue
        base = lookup.get((r['scenario_key'], r['trial'], b))
        if base and base['success']:
            pairs.append((r, base))
    fields = ['search_time', 'total_length', 'n_zones', 'overlap_fraction', 'planning_time']
    out = dict(n=len(pairs))
    if not pairs:
        return out
    x = np.array([[p[0][f] for f in fields] for p in pairs])
    y = np.array([[p[1][f] for f in fields] for p in pairs])
    ratio = np.divide(x.sum(0), y.sum(0), out=np.full(len(fields), np.nan), where=y.sum(0) > 0)
    values = []
    # Resample entire scenarios. There is exactly one trial per scenario in this study.
    for start in range(0, samples, 32):
        idx = rng.randint(len(pairs), size=(min(32, samples-start), len(pairs)))
        sx, sy = x[idx].sum(1), y[idx].sum(1)
        values.append(np.divide(sx, sy, out=np.full(sx.shape, np.nan), where=sy > 0))
    values = np.concatenate(values)
    for i, f in enumerate(fields):
        v = values[:, i]
        v = v[np.isfinite(v)]
        out[f] = dict(ratio=float(ratio[i]) if np.isfinite(ratio[i]) else None,
                      ci=np.percentile(v, [2.5, 97.5]).tolist() if len(v) else None)
    return out


def qtext(q, scale=1, digits=1):
    if q is None:
        return '—'
    return ('{1:.'+str(digits)+'f} [{0:.'+str(digits)+'f}; {2:.'+str(digits)+'f}]').format(*(x*scale for x in q))


def rtext(p, field):
    v = p.get(field, {})
    if v.get('ratio') is None:
        return '—'
    return '{:.3f} [{:.3f}; {:.3f}]'.format(v['ratio'], *v['ci'])


def sha256_file(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as raw:
        for block in iter(lambda: raw.read(8*1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('results')
    p.add_argument('--out', required=True)
    p.add_argument('--bootstrap', type=int, default=2000)
    p.add_argument('--dataset-root', default='/home/huy/rrt/dataset_maps_200x200')
    p.add_argument('--planner-workspace', default='/home/phwq_bnq/hgb_multi')
    p.add_argument('--validation-report', help='JSON from check_multi_paths.py; violating runs count as failures')
    p.add_argument('--workers', type=int, default=1, help='processes for reading maps; statistics keep deterministic file order')
    p.add_argument('--cache', help='optional gzip scalar cache, validated against SHA-256 of all input results')
    args = p.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    figdir = out / 'figures'
    figdir.mkdir(exist_ok=True)
    print('Reading scalar results map by map...', flush=True)
    input_hashes = {str(f.relative_to(args.results)): sha256_file(f)
                    for f in sorted(Path(args.results).glob('*/map_*_result.json'))} if args.cache else None
    cached = None
    if args.cache and Path(args.cache).exists():
        with gzip.open(args.cache,'rt',encoding='utf-8') as f:
            candidate=json.load(f)
        if candidate.get('inputs') == input_hashes:
            cached=candidate['runs']
            for r in cached:
                r['scenario_key']=tuple(r['scenario_key'])
    runs = cached if cached is not None else load_runs(args.results, workers=args.workers)
    if args.cache and cached is None:
        with gzip.open(args.cache,'wt',encoding='utf-8',compresslevel=1) as f:
            json.dump(dict(inputs=input_hashes,runs=runs),f)
    print('Loaded {} scalar records.'.format(len(runs)),flush=True)
    badkeys = set()
    validation = None
    if args.validation_report:
        validation = mc.load_json(args.validation_report)
        assert len(validation['maps']) == 75, 'validation must cover all maps'
        assert validation['checked'] + validation['skipped'] == sum(r['success'] for r in runs), 'validation count mismatch'
        assert {(v['env'],v['map']) for v in validation['maps']} == {r['scenario_key'][:2] for r in runs}, 'validation map mismatch'
        badkeys = {(v['env'],v['map'],v['scenario'],v['trial'],v['method'])
                   for v in validation['violations'] + validation['skipped_runs']}
        assert len(badkeys) == validation['bad'] + validation['skipped'], 'duplicate validation records'
    for r in runs:
        r['planner_success'] = r['success']
        if (r['env'],r['scenario_key'][1],r['scenario'],r['trial'],r['method']) in badkeys:
            assert r['success']
            r['success'] = False
            r['fail_class'] = 'independent_check'
        r['planning_time'] = r['search_time'] + r['map_time']
        r['stage1_time'] = r['planning_time'] + r.get('zone_time', 0.)
    assert len({(r['scenario_key'], r['trial'], r['method']) for r in runs}) == len(runs), 'duplicate runs'
    assert all(r['trial'] == 0 for r in runs), 'bootstrap assumes one trial per scenario'
    envs = sorted({r['env'] for r in runs})
    assert len(envs) == 15
    assert len({r['scenario_key'][:2] for r in runs}) == 75
    # Check the exact expected method/scenario combinations, including the N cap.
    expected = set()
    scenario_root = Path(args.results).resolve().parent / 'scenarios'
    for f in scenario_root.glob('*/map_*.json'):
        for s in mc.load_json(str(f))['scenarios']:
            for m in METHODS:
                if m == METHODS[4] and len(s['starts']) > 8:
                    continue
                expected.add(((f.parent.name, f.stem, s['id']), 0, m))
    observed = {(r['scenario_key'], r['trial'], r['method']) for r in runs}
    assert observed == expected, 'missing or unexpected method/scenario combinations'
    assert all(r['seed'] == 1 + 1000003*r['scenario'] for r in runs), 'seed mismatch'
    rng = np.random.RandomState(20261116)
    groups = defaultdict(list)
    kind_groups = defaultdict(list)
    for r in runs:
        groups[(r['env'], r['method'], r['N'])].append(r)
        kind_groups[(r['env'], r['kind'], r['method'], r['N'])].append(r)
    detailed = {}
    for (env, method, n), rows in sorted(groups.items()):
        detailed['{}|{}|{}'.format(env, CODES[method], n)] = summary(rows, rng, args.bootstrap)
    by_kind = {}
    for (env, kind, method, n), rows in sorted(kind_groups.items()):
        by_kind['{}|{}|{}|{}'.format(env, kind, CODES[method], n)] = summary(rows, rng, args.bootstrap)
    common = [r for r in runs if r['N'] <= 8]
    overall = {CODES[m]: summary([r for r in common if r['method'] == m], rng, args.bootstrap) for m in METHODS}
    by_env = {env: {CODES[m]: summary([r for r in runs if r['env'] == env and r['method'] == m], rng, args.bootstrap)
                    for m in METHODS} for env in envs}
    comparisons = {}
    for env in ['all'] + envs:
        rows = runs if env == 'all' else [r for r in runs if r['env'] == env]
        comparisons[env] = {}
        for label, a, b in COMPARISONS:
            comparisons[env][label] = paired(rows, a, b, rng, args.bootstrap)
    metadata = dict(results=str(Path(args.results).resolve()), maps=75, environments=envs,
                    runs=len(runs), scenarios=len({r['scenario_key'] for r in runs}),
                    bootstrap=args.bootstrap, bootstrap_seed=20261116,
                    method_codes=CODES, common_n=[2, 4, 8],
                    python=platform.python_version(), numpy=np.__version__, matplotlib=matplotlib.__version__,
                    validation_report=args.validation_report, independent_rejected=len(badkeys),
                    inference='scenario bootstrap conditional on the 75 fixed maps; one trial per scenario')
    manifest = []
    for f in sorted(Path(args.results).glob('*/map_*_result.json')):
        scenario = scenario_root/f.parent.name/f.name.replace('_result.json','.json')
        dataset = Path(args.dataset_root)/f.parent.name/f.name.replace('_result.json','.pcd')
        manifest.append(dict(path=str(f.relative_to(args.results)), bytes=f.stat().st_size,
                             sha256=sha256_file(f), scenario_sha256=sha256_file(scenario), map_sha256=sha256_file(dataset)))
    source_manifest = {}
    planner_root = Path(args.planner_workspace)
    for pattern in ['src/path_finder/src/multi_robot_node.cpp', 'src/path_finder/config/paper_table1_final.json',
                    'src/path_finder/include/path_finder/brrt.h', 'src/path_finder/include/path_finder/SOF_brrt_simple_case3.h',
                    'src/path_finder/include/path_finder/multi/*.h', 'devel/lib/path_finder/multi_robot_node']:
        for source in planner_root.glob(pattern):
            source_manifest[str(source)] = sha256_file(source)
    for name in ['report_multi_results.py', 'analyze_multi.py', 'check_multi_paths.py', 'multi_check_native.py',
                 'multi_check_native.cpp', 'validate_multi_check_native.py', 'multi_common.py']:
        source_manifest[name] = sha256_file(Path(__file__).resolve().parent/name)
    payload = dict(metadata=metadata, manifest=manifest, overall_common_n=overall, by_env=by_env,
                   by_env_method_n=detailed, by_env_kind_method_n=by_kind,
                   paired_comparisons=comparisons, source_manifest=source_manifest)
    (out / 'summary.json').write_text(json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    lines = ['# Bảng số liệu M0–M4', '',
             'Tự sinh bằng `report_multi_results.py`; số trong ngoặc vuông của chi phí là [Q1; Q3], của tỉ lệ là CI 95%. Nếu có báo cáo kiểm tra, các bản ghi vi phạm tính là thất bại và bị loại khỏi thống kê chi phí thành công.', '',
             '## Cùng tập N = 2, 4, 8', '',
             '| Mã | Thành công (CI 95%) | Tổng độ dài m | Vùng | Cặp xung đột | Chồng chéo % | Search ms, thành công | Search ms, mọi lần |',
             '|---|---|---|---|---|---|---|---|']
    for code, s in overall.items():
        c = s['costs']
        lines.append('| {} | {}/{} = {:.2%} [{:.2%}; {:.2%}] | {} | {} | {} | {} | {} | {} |'.format(
            code, s['ok'], s['n'], s['success'], *s['success_ci'], qtext(c['total_length']), qtext(c['n_zones']),
            qtext(c['conflict_pairs']), qtext(c['overlap_fraction'], 100), qtext(c['search_time'], 1000), qtext(s['search_all'], 1000)))
    lines += ['', '## Tỉ lệ thành công theo môi trường', '',
              'M0–M3 gồm N = 2,4,8,16; M4 chỉ N = 2,4,8. Mẫu số được ghi ở từng ô.', '',
              '| Môi trường | M0 | M1 | M2 | M3 | M4 |', '|---|---|---|---|---|---|']
    for env in envs:
        lines.append('| '+env+' | '+' | '.join('{}/{} ({:.1%})'.format(by_env[env][c]['ok'], by_env[env][c]['n'], by_env[env][c]['success']) for c in ['M0','M1','M2','M3','M4'])+' |')
    lines += ['', '## So sánh ghép cặp', '',
              'Tỉ lệ là tổng chỉ số của phương pháp ở tử chia tổng ở mẫu trên đúng các ca cả hai thành công; <1 là giảm. M4/M3 chỉ N≤8. Các cặp còn lại gồm N=2–16.', '',
              '| Môi trường | Cặp | Ca chung | Search time (CI 95%) | Độ dài (CI 95%) | Số vùng (CI 95%) | Chồng chéo (CI 95%) | Search + map (CI 95%) |',
              '|---|---|---|---|---|---|---|---|']
    for env, cs in comparisons.items():
        for label, pair in cs.items():
            lines.append('| {} | {} | {} | {} | {} | {} | {} | {} |'.format(env, label, pair['n'], *(rtext(pair, f) for f in ['search_time','total_length','n_zones','overlap_fraction','planning_time'])))
    lines += ['', '## Theo môi trường, phương pháp và N', '',
              '| Môi trường | Mã | N | Thành công (CI 95%) | Độ dài m | Vùng | Chồng chéo % | Endpoint TB | Head-on TB | Search ms, thành công | Map ms, thành công | Zone ms, thành công | Search+map ms, thành công | Search ms, mọi lần |',
              '|' + '---|' * 14]
    for key, s in detailed.items():
        env, code, n = key.split('|')
        c = s['costs']
        rows = groups[(env, METHODS[int(code[1])], int(n))]
        ok = [r for r in rows if r['success']]
        endpoint = '{:.2f}'.format(np.mean([r['endpoint_zones'] for r in ok])) if ok else '—'
        headon = '{:.2f}'.format(np.mean([r['head_on_zones'] for r in ok])) if ok else '—'
        lines.append('| {} | {} | {} | {}/{} {:.1%} [{:.1%}; {:.1%}] | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} |'.format(
            env, code, n, s['ok'], s['n'], s['success'], *s['success_ci'], qtext(c['total_length']), qtext(c['n_zones']),
            qtext(c['overlap_fraction'],100), endpoint, headon, qtext(c['search_time'],1000),
            qtext(c['map_time'],1000), qtext(c['zone_time'],1000), qtext(c['planning_time'],1000), qtext(s['search_all'],1000)))
    lines += ['', '## Thất bại và giữ chỗ', '', '| Mã | planner_limit | blocked | no_path | time_total | independent_check | reserve_dropped | Ca thành công có endpoint zones |', '|---|---|---|---|---|---|---|---|']
    for m in METHODS:
        s = summary([r for r in runs if r['method'] == m], rng, args.bootstrap)
        lines.append('| {} | {} | {} | {} | {} | {} | {} | {} |'.format(CODES[m], *(s['failures'].get(f,0) for f in ['planner_limit','blocked','no_path','time_total','independent_check']), s['reserve_dropped'], s['endpoint_positive']))
    (out / 'tables.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    kind_lines = ['# Chi tiết theo loại kịch bản', '',
                  'Thành công đã qua kiểm tra độc lập nếu có báo cáo kiểm tra. Chi phí là trung vị [Q1; Q3] trên các ca thành công; CI của success là bootstrap 95%.', '',
                  '| Môi trường | Loại | Mã | N | Thành công (CI 95%) | Độ dài m | Vùng | Cặp | Chồng chéo % | Endpoint TB | Head-on TB | Search ms | Map ms | Zone ms | Search+map ms |',
                  '|' + '---|' * 15]
    for key, s in by_kind.items():
        env,kind,code,n = key.split('|')
        c = s['costs']
        ok = [r for r in kind_groups[(env,kind,METHODS[int(code[1])],int(n))] if r['success']]
        endpoint = '{:.2f}'.format(np.mean([r['endpoint_zones'] for r in ok])) if ok else '—'
        headon = '{:.2f}'.format(np.mean([r['head_on_zones'] for r in ok])) if ok else '—'
        kind_lines.append('| {} | {} | {} | {} | {}/{} {:.1%} [{:.1%}; {:.1%}] | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} |'.format(
            env,kind,code,n,s['ok'],s['n'],s['success'],*s['success_ci'],qtext(c['total_length']),qtext(c['n_zones']),qtext(c['conflict_pairs']),
            qtext(c['overlap_fraction'],100),endpoint,headon,*(qtext(c[f],1000) for f in ['search_time','map_time','zone_time','planning_time'])))
    (out/'tables_by_kind.md').write_text('\n'.join(kind_lines)+'\n',encoding='utf-8')
    print('Tables and JSON written; drawing figures...', flush=True)
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False})
    # Heatmap with explicit unequal N coverage in labels.
    values = np.array([[by_env[e][c]['success']*100 for c in ['M0','M1','M2','M3','M4']] for e in envs])
    fig, ax = plt.subplots(figsize=(8.5,8))
    im = ax.imshow(values, vmin=0, vmax=100, cmap='YlGnBu', aspect='auto')
    for i in range(len(envs)):
        for j in range(5):
            ax.text(j,i,'{:.1f}'.format(values[i,j]),ha='center',va='center',color='white' if values[i,j]>65 else '#222222')
    ax.set_yticks(range(len(envs))); ax.set_yticklabels(envs)
    ax.set_xticks(range(5)); ax.set_xticklabels(['M0\nN=2–16','M1\nN=2–16','M2\nN=2–16','M3\nN=2–16','M4\nN=2–8'])
    ax.set_title('Verified success rate on 75 maps (%)')
    fig.colorbar(im, ax=ax, label='Success (%)', shrink=.8)
    fig.tight_layout(); fig.savefig(figdir/'success_by_env.png',dpi=180); plt.close(fig)
    # Common N strata: costs are conditional on success, therefore separate from success.
    fig, axes = plt.subplots(2,2,figsize=(11,8))
    for j,m in enumerate(METHODS):
        ns = [2,4,8] if j==4 else [2,4,8,16]
        stats = [summary([r for r in runs if r['method']==m and r['N']==n],rng,args.bootstrap) for n in ns]
        axes[0,0].plot(ns,[s['success']*100 for s in stats],'-o',color=COLORS[j],label=CODES[m])
        for ax,field,scale in [(axes[0,1],'n_zones',1),(axes[1,0],'overlap_fraction',100),(axes[1,1],'search_time',1000)]:
            med=np.array([s['costs'][field][1]*scale for s in stats])
            lo=np.array([s['costs'][field][0]*scale for s in stats])
            hi=np.array([s['costs'][field][2]*scale for s in stats])
            ax.plot(ns,med,'-o',color=COLORS[j],label=CODES[m]); ax.fill_between(ns,lo,hi,color=COLORS[j],alpha=.09)
    for ax,title,y in zip(axes.flat,['Verified success','Conflict zones | verified success','Overlap | verified success','Planner search | verified success'],['%','Count','% of total length','ms (log scale)']):
        ax.set_title(title); ax.set_xlabel('Number of robots N'); ax.set_ylabel(y)
        # The x positions remain log-spaced with the default base on older Matplotlib too.
        ax.set_xscale('log'); ax.set_xticks([2,4,8,16]); ax.set_xticklabels([2,4,8,16]); ax.grid(alpha=.2)
    axes[1,1].set_yscale('log'); axes[0,0].set_ylim(-3,103); axes[0,0].legend(ncol=3)
    fig.suptitle('M0–M4 by team size; cost bands = IQR among successful runs')
    for ax in axes.flat:
        ax.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    fig.tight_layout(rect=(0,0,1,.94)); fig.savefig(figdir/'metrics_by_n.png',dpi=180); plt.close(fig)
    # Paired time/length comparisons by environment, with scenario bootstrap intervals.
    fig,axes=plt.subplots(1,2,figsize=(12,8),sharey=True)
    for ax,field,title in [(axes[0],'search_time','Planner search ratio'),(axes[1],'total_length','Path length ratio')]:
        for j,label in enumerate(['M1/M0','M3/M1']):
            vals=[comparisons[e][label][field] for e in envs]
            med=np.array([v['ratio'] for v in vals]); low=np.array([v['ci'][0] for v in vals]); hi=np.array([v['ci'][1] for v in vals])
            ax.errorbar(med,np.arange(len(envs))+(j-.5)*.18,xerr=np.maximum(0,np.array([med-low,hi-med])),fmt='o',capsize=2,label=label,color=COLORS[j])
        ax.axvline(1,color='#555555',ls='--',lw=1); ax.set_title(title); ax.grid(axis='x',alpha=.2); ax.set_xlabel('Ratio of paired sums (95% CI)')
    axes[0].set_yticks(range(len(envs))); axes[0].set_yticklabels(envs); axes[0].invert_yaxis(); axes[0].legend()
    fig.suptitle('Joint verified successes only; bootstrap over scenarios')
    fig.tight_layout(rect=(0,0,1,.94)); fig.savefig(figdir/'paired_ratios.png',dpi=180); plt.close(fig)
    # Gap width: same family, stratified N, only M3 and M4 to avoid visual clutter.
    fig,axes=plt.subplots(2,2,figsize=(11,8))
    for row,family in enumerate(['flappy','rooms']):
        for j,m in [(3,METHODS[3]),(4,METHODS[4])]:
            for n,style in [(2,'-'),(4,'--'),(8,':')]:
                ss=[]
                for gap in [2,4,6,20]:
                    env=family+'_10'+('_gap'+str(gap) if gap!=20 else '')
                    ss.append(detailed['{}|{}|{}'.format(env,CODES[m],n)])
                label='{} N={}'.format(CODES[m],n)
                axes[row,0].plot([2,4,6,20],[s['success']*100 for s in ss],style+'o',color=COLORS[j],label=label)
                axes[row,1].plot([2,4,6,20],[s['costs']['n_zones'][1] if s['costs']['n_zones'] else np.nan for s in ss],style+'o',color=COLORS[j],label=label)
        for col,title in [(0,'Success (%)'),(1,'Median zones | success')]:
            axes[row,col].set_title(family+': '+title); axes[row,col].set_xlabel('Gap width (m)'); axes[row,col].set_xticks([2,4,6,20]); axes[row,col].grid(alpha=.2)
        axes[row,0].set_ylim(-3,103)
    axes[0,0].legend(fontsize=8,ncol=2)
    fig.suptitle('Gap variants; disconnected maps retain only feasible scenario types')
    fig.tight_layout(rect=(0,0,1,.94)); fig.savefig(figdir/'gap_width.png',dpi=180); plt.close(fig)
    # One explicit shared scenario, selected only for illustration.
    candidates = []
    for env in ['blobs_10', 'rooms_10']:
        f = Path(args.results) / env / 'map_0_result.json'
        data = mc.load_json(str(f))
        scgroups = defaultdict(dict)
        for r in data['runs']:
            if r['N'] == 4:
                scgroups[r['scenario']][r['method']] = r
        for sid, rs in scgroups.items():
            if len(rs) == 5 and all(r['success'] and (env,'map_0',sid,r['trial'],r['method']) not in badkeys for r in rs.values()):
                candidates.append((rs[METHODS[3]]['n_zones'], env, sid, rs, data['D']))
        del data
    if candidates:
        _, env, sid, rs, diameter = max(candidates, key=lambda x: x[0])
        grid = mc.load_occupancy(str(Path(args.dataset_root)/env/'map_0.pcd'))
        shade = np.ones(grid.shape); shade[mc.inflate(grid,diameter/2)] = .84; shade[grid] = .28
        fig,axes=plt.subplots(2,3,figsize=(13,9),sharex=True,sharey=True)
        palette=np.array(plt.cm.tab10.colors)[[0,1,2,4]]
        for ax,m in zip(axes.flat,METHODS):
            r=rs[m]
            ax.imshow(shade.T,origin='lower',extent=[-100,100,-100,100],cmap='gray',vmin=0,vmax=1,interpolation='nearest')
            paths=[np.array(bot['path']) for bot in r['robots']]
            for i,path in enumerate(paths):
                ax.plot(path[:,0],path[:,1],lw=.8,color=palette[i])
                ax.plot(*path[0],'o',ms=4,mec='black',mew=.4,color=palette[i]); ax.plot(*path[-1],'*',ms=7,mec='black',mew=.4,color=palette[i])
            for z in r['zones']:
                for robot,lo,hi in [(z['a'],z['a_in'],z['a_out']),(z['b'],z['b_in'],z['b_out'])]:
                    seg=piece(paths[robot],lo,hi)
                    ax.plot(seg[:,0],seg[:,1],color='red',lw=2,alpha=.7)
            ax.set_title('{}: length {:.0f} m; {} zones\n{} endpoint zones'.format(CODES[m],r['total_length'],r['n_zones'],r['endpoint_zones']),fontsize=10)
            ax.set_xlim(-100,100); ax.set_ylim(-100,100); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
        axes[1,2].axis('off')
        axes[1,2].text(.05,.85,'Same scenario, starts, goals, seed\nN = 4; all five methods succeeded\nCircle = start; star = goal\nRed = conflict zone\n\nSelected illustration only.\nUse aggregate tables for conclusions.',transform=axes[1,2].transAxes,va='top',linespacing=1.7)
        fig.suptitle('{}/map_0, scenario {} ({}); D = {:.1f} m'.format(env,sid,rs[METHODS[0]]['kind'],diameter))
        fig.tight_layout(rect=(0,0,1,.94)); fig.savefig(figdir/'example_paths.png',dpi=180); plt.close(fig)
        (out/'example_selection.json').write_text(json.dumps(dict(environment=env,map='map_0',scenario=sid,N=4,kind=rs[METHODS[0]]['kind']),indent=2),encoding='utf-8')
    print(json.dumps(metadata,ensure_ascii=False),flush=True)


if __name__ == '__main__':
    main()
