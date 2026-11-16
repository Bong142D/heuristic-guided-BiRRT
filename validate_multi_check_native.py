#!/usr/bin/env python3
"""Compare optional native distances with the independent NumPy implementation."""
import argparse
import json
from pathlib import Path

import numpy as np
import check_multi_paths as checker
import multi_check_native


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--library', required=True)
    p.add_argument('--results', help='also compare one saved successful run per method per environment')
    p.add_argument('--scenarios')
    p.add_argument('--dataset-root', default='/home/huy/rrt/dataset_maps_200x200')
    args = p.parse_args()
    reference_distance, reference_clearance = checker.paths_min_distance, checker.clearance
    multi_check_native.install(checker, Path(args.library).resolve())
    native_distance, native_clearance = checker.paths_min_distance, checker.clearance
    rng = np.random.RandomState(17)
    tests = [([[0, 0], [1, 1]], [[0, 1], [1, 0]]),
             ([[0, 0], [2, 0]], [[1, 0], [3, 0]]),
             ([[0, 0], [1, 0]], [[1, 0], [2, 1]]),
             ([[0, 0], [0, 0]], [[1, 0], [2, 0]])]
    for _ in range(300):
        a = rng.normal(size=(rng.randint(2, 30), 2)).cumsum(axis=0)
        b = rng.normal(size=(rng.randint(2, 30), 2)).cumsum(axis=0) + rng.uniform(-20, 20, 2)
        tests.append((a, b))
    for a, b in tests:
        a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
        np.testing.assert_allclose(native_distance(a, b), reference_distance(a, b), atol=1e-10, rtol=1e-10)
    for _ in range(100):
        grid = np.zeros((400, 400), dtype=bool)
        grid[180:220, 180:220] = rng.uniform(size=(40, 40)) < .005
        a = rng.normal(size=(rng.randint(2, 20), 2)).cumsum(0) + rng.uniform(-10,10,2)
        np.testing.assert_allclose(native_clearance(a, grid, .8), reference_clearance(a, grid, .8), atol=1e-10)
    grid = np.zeros((400,400),dtype=bool)
    grid[200,200] = True
    for a in [[[-.5,-2],[-.5,2]], [[0,-2],[0,2]], [[.1,.1],[.2,.2]], [[-2,-2],[-1,-1]], [[-.2,-.2],[-.1,-.1]]]:
        a = np.asarray(a,dtype=float)
        np.testing.assert_allclose(native_clearance(a,grid,.8),reference_clearance(a,grid,.8),atol=1e-10)
    print('PASS: 304 polyline pairs (including crossing, collinear, touching, degenerate); 105 obstacle-clearance cases', flush=True)
    count = 0
    if args.results:
        for env in sorted(Path(args.results).iterdir()):
            files = sorted(env.glob('map_*_result.json'))
            if not files:
                continue
            data = json.loads(files[0].read_text())
            sc_path = Path(args.scenarios) / env.name / files[0].name.replace('_result.json', '.json')
            scenarios = {s['id']: s for s in json.loads(sc_path.read_text())['scenarios']}
            grid = checker.mc.load_occupancy(str(Path(args.dataset_root) / env.name / files[0].name.replace('_result.json', '.pcd')))
            chosen = set()
            # Include N=2,4,8,16 for every available method.
            for run in data['runs']:
                key = run['method'], run['N']
                if not run['success'] or key in chosen:
                    continue
                chosen.add(key)
                checker.paths_min_distance, checker.clearance = reference_distance, reference_clearance
                ref = checker.check_run(run, scenarios[run['scenario']], grid, data['D'])
                checker.paths_min_distance, checker.clearance = native_distance, native_clearance
                got = checker.check_run(run, scenarios[run['scenario']], grid, data['D'])
                assert ref[0] == got[0], (env.name, key, ref, got)
                np.testing.assert_allclose(list(ref[1].values()), list(got[1].values()), atol=1e-10, rtol=1e-10)
                count += 1
            print('PASS:', env.name, len(chosen), 'saved runs', flush=True)
            del data
    print('PASS: {} saved runs; same violation lists and distances as NumPy'.format(count), flush=True)


if __name__ == '__main__':
    main()
