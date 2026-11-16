#!/usr/bin/env python3
"""Archive/restore the exact 75-map results, inputs, logs and planner snapshot.

Lossless gzip parts contain at most 64 MiB of original bytes each, so they can
be committed to ordinary Git. SHA-256 checks cover each part and restored file.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import gzip
import hashlib
import json
import os
from pathlib import Path

CHUNK = 64 * 1024 * 1024


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def safe_path(root, name):
    root = Path(root).resolve()
    out = (root / name).resolve()
    if root not in out.parents:
        raise ValueError('Path outside archive/output: ' + name)
    return out


def pack_one(job):
    source, name, expected, out = job
    source_stat = source.stat()
    h = hashlib.sha256()
    parts = []
    total = 0
    with source.open('rb') as f:
        index = 0
        while True:
            block = f.read(CHUNK)
            if not block:
                break
            index += 1
            total += len(block)
            h.update(block)
            part_name = name + '.part{:03d}.gz'.format(index)
            dest = safe_path(out, part_name)
            dest.parent.mkdir(parents=True, exist_ok=True)
            with dest.open('wb') as raw:
                with gzip.GzipFile(filename='', fileobj=raw, mode='wb', compresslevel=6, mtime=0) as z:
                    z.write(block)
            parts.append(dict(path=part_name, bytes=dest.stat().st_size, sha256=sha(dest)))
    digest = h.hexdigest()
    if expected and digest != expected:
        raise ValueError('Source differs from report manifest: ' + name)
    return dict(path=name, bytes=total, sha256=digest, parts=parts,
                mode=source_stat.st_mode & 0o777, mtime_ns=source_stat.st_mtime_ns)


def restore_metadata(dest, entry):
    if os.name == 'posix' and 'mode' in entry:
        dest.chmod(entry['mode'])
    if 'mtime_ns' in entry:
        os.utime(dest,ns=(entry['mtime_ns'],entry['mtime_ns']))


def restore_one(entry, archive, out=None):
    h = hashlib.sha256()
    size = 0
    dest = safe_path(out, entry['path']) if out else None
    if dest:
        dest.parent.mkdir(parents=True, exist_ok=True)
        if dest.exists():
            if sha(dest) == entry['sha256']:
                restore_metadata(dest,entry)
                return
            raise FileExistsError('Refusing to overwrite different file: ' + str(dest))
    stream = dest.open('xb') if dest else None
    try:
        for part in entry['parts']:
            p = safe_path(archive, part['path'])
            if sha(p) != part['sha256']:
                raise ValueError('Damaged compressed part: ' + str(p))
            with gzip.open(p, 'rb') as z:
                for block in iter(lambda: z.read(1024 * 1024), b''):
                    h.update(block)
                    size += len(block)
                    if stream:
                        stream.write(block)
    finally:
        if stream:
            stream.close()
    if size != entry['bytes'] or h.hexdigest() != entry['sha256']:
        raise ValueError('Restored bytes do not match: ' + entry['path'])
    if dest:
        restore_metadata(dest,entry)


def pack(args):
    full, dataset, planner, out = map(Path, [args.full_root, args.dataset_root, args.planner_workspace, args.out])
    summary = json.loads(Path(args.summary).read_text(encoding='utf-8'))
    out.mkdir(parents=True, exist_ok=True)
    jobs = []
    for m in summary['manifest']:
        rel = Path(m['path'])
        env = rel.parent
        stem = rel.name.replace('_result.json', '')
        jobs += [(full/'analysis/results'/rel, 'results/'+rel.as_posix(), m['sha256'], out),
                 (full/'scenarios'/env/(stem+'.json'), 'scenarios/'+(env/(stem+'.json')).as_posix(), m['scenario_sha256'], out),
                 (dataset/env/(stem+'.pcd'), 'dataset_maps_200x200/'+(env/(stem+'.pcd')).as_posix(), m['map_sha256'], out)]
        log = full/'results'/env/(stem+'.log')
        if rel.as_posix() == 'blobs_20/map_0_result.json':
            log = full/'rerun_blobs20_map0/results'/env/(stem+'.log')
        if log.exists():
            jobs.append((log, 'logs/'+(env/(stem+'.log')).as_posix(), None, out))
    for name in ['map_0_result.json', 'map_0.log']:
        source = full/'rerun_blobs20_map0/archive'/name
        jobs.append((source, 'original_blobs_20_map_0/'+name, None, out))
    for name in ['run.log','generate.log','run_full.sh','run_full_logged.sh','wait_run.sh']:
        if (full/name).exists():
            jobs.append((full/name,'pipeline/'+name,None,out))
    for source in sorted((planner/'src').rglob('*')):
        if source.is_file() and not source.is_symlink():
            jobs.append((source,'runtime_snapshot/'+source.relative_to(planner).as_posix(),None,out))
    binary = planner/'devel/lib/path_finder/multi_robot_node'
    if binary.exists():
        jobs.append((binary,'runtime_snapshot/devel/lib/path_finder/multi_robot_node',None,out))
    records = []
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        for record in pool.map(pack_one, jobs):
            records.append(record)
            print('packed',len(records),'/',len(jobs),record['path'],flush=True)
    manifest = dict(format='gzip-parts-v1', chunk_bytes=CHUNK, selected_maps=75,
                    selection='74 original maps plus rerun blobs_20/map_0; original map_0 also retained',
                    files=records, original_bytes=sum(r['bytes'] for r in records),
                    stored_bytes=sum(p['bytes'] for r in records for p in r['parts']))
    (out/'MANIFEST.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    verify(out,args.workers)


def verify(archive, workers, out=None):
    manifest = json.loads((Path(archive)/'MANIFEST.json').read_text(encoding='utf-8'))
    with ThreadPoolExecutor(max_workers=workers) as pool:
        list(pool.map(lambda e: restore_one(e,archive,out), manifest['files']))
    print('PASS: {} files, {} selected maps, every restored byte verified by SHA-256; original {} bytes, stored {} bytes'.format(
        len(manifest['files']),manifest['selected_maps'],manifest['original_bytes'],manifest['stored_bytes']),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    sub=p.add_subparsers(dest='command',required=True)
    a=sub.add_parser('pack')
    a.add_argument('--full-root',required=True)
    a.add_argument('--dataset-root',default='/home/huy/rrt/dataset_maps_200x200')
    a.add_argument('--planner-workspace',default='/home/phwq_bnq/hgb_multi')
    a.add_argument('--summary',default='docs/data/multi_full/summary.json')
    a.add_argument('--out',default='docs/data/multi_full/raw')
    a.add_argument('--workers',type=int,default=2)
    for command in ['verify','restore']:
        a=sub.add_parser(command)
        a.add_argument('--archive',default='docs/data/multi_full/raw')
        a.add_argument('--workers',type=int,default=2)
        if command=='restore':
            a.add_argument('--out',required=True)
    args=p.parse_args()
    if args.command=='pack': pack(args)
    else: verify(args.archive,args.workers,getattr(args,'out',None))


if __name__=='__main__': main()
