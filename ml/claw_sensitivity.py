"""Claw-parameter sensitivity (result.md section 21): do the section 19-20 findings hold when the
estimated jaw torque limit / servo stiffness change by +-30 %?

Per variant (one session each, tagged by sensitivity.json; 'stock' = the section 19 sessions):
lift failure rates, pad-force fall timing vs slip onset / drop (failed grasps), within-scenario
AUC of the drone channels and the ideal pad force at 0.4 / 0.8 / 1.0 s and over the closing
window, and the grasp offset as a predictor (AUC, lower offset holds). AUCs are only computed
where both classes have >= 4 trials; with ~18 trials per scenario their SE is about 0.13.

usage (repo root): python3 -m ml.claw_sensitivity --stock <dir> [...] --variants <dir> [...]
"""
import argparse
import json
import os
import warnings

import numpy as np
from sklearn.metrics import roc_auc_score

from ml.claw_fsr import RATE, first_fall, load
from ml.claw_jaw_stable import auc_cv
from ml.run_baselines import features

warnings.filterwarnings('ignore')
ENDS = [0.4, 0.8, 1.0]
MIN_CLASS = 4


def summarise(sessions):
    xd, f_sl, f_cg, lab = load(sessions)
    y = lab.y_success.astype(int).to_numpy(); sc = lab.scenario.to_numpy()
    off = lab.grasp_offset_actual_m.to_numpy()
    out = {'n': len(y)}
    fail = y == 0
    fall = first_fall(f_sl[fail]); on = lab.t_onset_s.to_numpy()[fail]; dr = lab.t_drop_s.to_numpy()[fail]
    ok = ~np.isnan(fall) & ~np.isnan(on) & ~np.isnan(dr)
    out['timing'] = dict(n_failed=int(fail.sum()), n_with_fall=int(ok.sum()),
                         held_with_fall=int(np.sum(~np.isnan(first_fall(f_sl[~fail])))), n_held=int((~fail).sum()),
                         fall_before_onset_frac=round(float(np.mean(fall[ok] < on[ok])), 2) if ok.any() else None,
                         lead_before_drop_s=round(float(np.median(dr[ok] - fall[ok])), 3) if ok.any() else None)
    for s in ('A', 'B'):
        m = sc == s; ys = y[m]
        r = {'n': int(m.sum()), 'fail_rate': round(float(1 - ys.mean()), 2),
             'pad_force_t0_n': round(float(f_sl[m, 0].sum(1).mean()), 2)}
        if min(ys.sum(), len(ys) - ys.sum()) >= MIN_CLASS:
            for e in ENDS:
                n = int(round(e * RATE))
                r[f'drone|{e}'] = auc_cv(features(xd[m, :n]), ys)[0]
                r[f'fsr|{e}'] = auc_cv(features(f_sl[m, :n]), ys)[0]
            r['fsr|closing'] = auc_cv(features(f_cg[m]), ys)[0]
            r['offset_auc'] = round(float(roc_auc_score(ys, -off[m])), 2)
        out[s] = r
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--stock', nargs='+', required=True)
    ap.add_argument('--variants', nargs='+', required=True)
    ap.add_argument('--out', default='ml/results/claw_sensitivity.json')
    a = ap.parse_args()
    res = {'stock': dict(summarise(a.stock), params={'torque': 0.15, 'p_gain': 0.6})}
    for d in a.variants:
        meta = json.load(open(os.path.join(d, 'sensitivity.json')))
        res[meta['variant']] = dict(summarise([d]), params={'torque': meta['jaw_torque_limit_nm'],
                                                            'p_gain': meta['jaw_p_gain_nm_per_rad']},
                                    session=os.path.basename(d.rstrip('/')))
    cols = [f'{k}|{e}' for e in ENDS for k in ('drone', 'fsr')] + ['fsr|closing', 'offset_auc']
    print(f'{"variant":10}{"sc":>3}{"n":>4}{"fail":>6}{"F_t0":>6}' + ''.join(f'{c:>12}' for c in cols))
    for v, r in res.items():
        for s in ('A', 'B'):
            q = r[s]
            print(f'{v:10}{s:>3}{q["n"]:4}{q["fail_rate"]:6.2f}{q["pad_force_t0_n"]:6.2f}'
                  + ''.join(f'{q[c]:12.2f}' if c in q else f'{"-":>12}' for c in cols))
        print(f'{"":10} timing: {r["timing"]}')
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    json.dump(res, open(a.out, 'w'), indent=1)
    print('wrote', a.out)


if __name__ == '__main__':
    main()
