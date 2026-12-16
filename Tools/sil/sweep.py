#!/usr/bin/env python3
"""Parameter sweep on the SIL. Reports feasible (no off-track) bests."""
import itertools
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim import Sil, build_track, base_cfg

HERE = os.path.dirname(os.path.abspath(__file__))
VARIANTS = {
    'fe050': os.path.join(HERE, 'libtrack_lead050.dll'),
    'fe085': os.path.join(HERE, 'libtrack_lead085.dll'),
    'fe100': os.path.join(HERE, 'libtrack_lead100.dll'),
    'nofe': os.path.join(HERE, 'libtrack_nofe.dll'),
}


def main():
    track = build_track()
    libs = {k: Sil(v) for k, v in VARIANTS.items()}
    rows = []
    grid = list(itertools.product(VARIANTS, (140, 160, 180, 200),
                                  (1.60, 1.80, 2.00), (4.5, 5.5, 6.5),
                                  (1.5, 2.0), (True, False)))
    for fe, la, ay, dec, acc, far in grid:
        cfg = base_cfg()
        cfg.update(lookahead=la, ay=ay, decel=dec, accel=acc, use_far=far)
        r = libs[fe].run(cfg, track)
        rows.append(dict(fe=fe, la=la, ay=ay, dec=dec, acc=acc, far=far, **r))
    out = os.path.join(HERE, 'sweep_results.json')
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(rows, f)
    feasible = [r for r in rows if r['off'] == 0]
    print('feasible', len(feasible), '/', len(rows), '->', out)
    for slip_cap, e_cap in ((60, 0.10), (120, 0.10), (200, 0.12)):
        good = sorted((r for r in feasible if r['slip'] <= slip_cap and r['max_e'] <= e_cap),
                      key=lambda r: r['finish'])
        print(f'--- slip<={slip_cap} max_e<={e_cap}: {len(good)} ---')
        for r in good[:6]:
            print(json.dumps(r, ensure_ascii=False))


if __name__ == '__main__':
    main()
