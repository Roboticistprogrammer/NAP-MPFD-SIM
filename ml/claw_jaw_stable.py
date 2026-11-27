"""Servo-claw batch, two follow-ups to result.md section 19.

1. y_stable / stable_level within scenario B only (in A the held grasps almost never survive
   shake level 2, so pooled y_stable is the scenario). Inputs: drone channels, pad forces and
   jaw angles over the 1.5 s small-lift window (the shake comes after it), the closing window,
   and the per-trial knobs (jaw command, grasp offset).
2. Jaw angle as an input for y_success within each scenario: the measured jaw angles and the
   servo error (command - angle) per jaw, alone and with the drone channels / pad forces.
   A hobby servo at its torque limit stalls short of the command, so the error is what a
   real servo with position feedback could report.

Jaw angles come from the trial CSVs (finger_l / finger_r, rad; grip_force_cmd = jaw command,
rad), binned on the same 50 Hz grid as windows.npz (windows.csv_window).

usage (repo root): python3 -m ml.claw_jaw_stable <session dir> [...] [--out ml/results/claw_jaw_stable.json]
"""
import argparse
import json
import os
import sys
import warnings

import numpy as np
import pandas as pd
from scipy.stats import spearmanr
from sklearn.metrics import roc_auc_score
from sklearn.model_selection import RepeatedStratifiedKFold

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'Grasp_ws', 'src', 'px4_gripper_missions'))
from px4_gripper_missions.windows import csv_window  # noqa: E402

from ml.claw_fsr import ENDS, RATE, auc3, load, svm_fp  # noqa: E402
from ml.data import strata  # noqa: E402
from ml.run_baselines import cv_scores, features  # noqa: E402

warnings.filterwarnings('ignore')
JAW_COLS = ('finger_l', 'finger_r', 'grip_force_cmd')


def jaw_windows(sessions, lab, n_sl, n_cg):
    """(N, n_sl, 4) and (N, n_cg, 4): left / right jaw angle and command - angle per jaw."""
    sl, cg = [], []
    for s in sessions:
        tr = pd.read_csv(os.path.join(s, 'trials.csv')).set_index('index')
        for _, r in lab[lab.session == os.path.basename(s.rstrip('/'))].iterrows():
            path = os.path.join(s, tr.loc[r['index'], 'csv'])
            for out, t, n in ((sl, r.t0, n_sl), (cg, r.t_close, n_cg)):
                w = csv_window(path, JAW_COLS, t, n, RATE)
                ql, qr, cmd = w[:, 0], w[:, 1], w[:, 2]
                out.append(np.c_[ql, qr, cmd - ql, cmd - qr])
    return np.array(sl), np.array(cg)


def auc_cv(X, y, repeats=10, seed=0):
    """Plain repeated stratified 5-fold AUC (one group, e.g. held B grasps)."""
    aucs = []
    for k in range(repeats):
        oof = np.zeros(len(y))
        for tr, te in RepeatedStratifiedKFold(n_splits=5, n_repeats=1, random_state=seed + k).split(X, y):
            oof[te] = svm_fp(X[tr], y[tr], X[te], 0)
        aucs.append(roc_auc_score(y, oof))
    return round(float(np.mean(aucs)), 3), round(float(np.std(aucs)), 3)


def level_cv(X, lev, repeats=10):
    """Ridge regression of stable_level, 5-fold CV; Spearman(prediction, level), mean and SD."""
    from sklearn.linear_model import RidgeCV
    from sklearn.model_selection import KFold, cross_val_predict
    from sklearn.pipeline import make_pipeline
    from sklearn.preprocessing import StandardScaler
    r = [spearmanr(cross_val_predict(make_pipeline(StandardScaler(), RidgeCV(alphas=np.logspace(-2, 4, 20))),
                                     X, lev, cv=KFold(5, shuffle=True, random_state=k)), lev)[0]
         for k in range(repeats)]
    return round(float(np.mean(r)), 3), round(float(np.std(r)), 3)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('sessions', nargs='+')
    ap.add_argument('--repeats', type=int, default=5)
    ap.add_argument('--out', default='ml/results/claw_jaw_stable.json')
    a = ap.parse_args()

    xd, f_sl, f_cg, lab = load(a.sessions)
    j_sl, j_cg = jaw_windows(a.sessions, lab, f_sl.shape[1], f_cg.shape[1])
    if np.isnan(j_sl).any() or np.isnan(j_cg).any():
        raise ValueError('NaN in jaw windows')
    y = lab.y_success.astype(int).to_numpy(); sc = lab.scenario.to_numpy()
    res = {'n_trials': len(y)}

    # ---- 1. stability within B -------------------------------------------------------------
    held = (y == 1)
    lev = lab.stable_level.astype(float).to_numpy()
    st1 = {}
    for s in ('A', 'B'):
        m = held & (sc == s)
        st1[f'{s}_level_counts'] = {str(int(k)): int(v) for k, v in pd.Series(lev[m]).value_counts().sort_index().items()}
    mB = held & (sc == 'B')
    yB = (lev[mB] >= 2).astype(int)
    st1['B_n_held'] = int(mB.sum()); st1['B_y_stable_1'] = int(yB.sum())
    knobs = {'grasp_offset_actual_m': lab.grasp_offset_actual_m.to_numpy()[mB],
             'jaw_cmd_rad': lab.grip_force_n.to_numpy()[mB],
             'pad_force_t0_n': f_sl[mB, 0].sum(1),
             'jaw_err_t0_rad': j_sl[mB, 0, 2:].mean(1)}
    st1['spearman_vs_level'] = {k: dict(zip(('rho', 'p'), np.round(spearmanr(v, lev[mB]), 3).tolist()))
                                for k, v in knobs.items()}
    st1['spearman_vs_level']['abs_grasp_offset'] = dict(zip(('rho', 'p'), np.round(
        spearmanr(np.abs(knobs['grasp_offset_actual_m']), lev[mB]), 3).tolist()))
    if 3 <= yB.sum() <= len(yB) - 3:
        inp = {'drone_sl': features(xd[mB]), 'fsr_sl': features(f_sl[mB]), 'jaw_sl': features(j_sl[mB]),
               'fsr_closing': features(f_cg[mB]), 'jaw_closing': features(j_cg[mB]),
               'knobs': np.c_[tuple(knobs.values())],
               'all_sl': np.c_[features(xd[mB]), features(f_sl[mB]), features(j_sl[mB])]}
        st1['auc_y_stable_B'] = {k: auc_cv(v, yB) for k, v in inp.items()}
        # y_stable has few negatives in B: also regress stable_level (ordinal), CV Spearman
        inp['offset_only'] = knobs['grasp_offset_actual_m'][:, None]
        st1['level_cv_spearman_B'] = {k: level_cv(v, lev[mB]) for k, v in inp.items()}
    # grasp offset (lever arm along the cylinder axis) vs lift outcome, per scenario
    off = lab.grasp_offset_actual_m.to_numpy()
    st1['offset_vs_y_success'] = {s: dict(
        median_held_mm=round(1e3 * float(np.median(off[(sc == s) & (y == 1)])), 1),
        median_failed_mm=round(1e3 * float(np.median(off[(sc == s) & (y == 0)])), 1),
        auc_lower_offset_holds=round(float(roc_auc_score(y[sc == s], -off[sc == s])), 3)) for s in ('A', 'B')}
    res['stable_within_B'] = st1
    print('1. stability within B:', json.dumps(st1, indent=1))

    # ---- 2. jaw angle as input for y_success --------------------------------------------------
    stt = strata(lab, 'y_success')
    cv = lambda X: auc3(cv_scores(X, y, sc, stt, svm_fp, a.repeats))
    t = {}
    for e in ENDS:
        n = int(round(e * RATE))
        fj, fd, ff = features(j_sl[:, :n]), features(xd[:, :n]), features(f_sl[:, :n])
        t[f'jaw|{e}'] = cv(fj)
        t[f'jaw_err|{e}'] = cv(features(j_sl[:, :n, 2:]))
        t[f'drone+jaw|{e}'] = cv(np.c_[fd, fj])
        t[f'fsr+jaw|{e}'] = cv(np.c_[ff, fj])
        t[f'drone|{e}'] = cv(fd)
        t[f'fsr_ideal|{e}'] = cv(ff)
    t['jaw|closing'] = cv(features(j_cg))
    t['jaw_err|closing'] = cv(features(j_cg[:, :, 2:]))
    res['auc_y_success'] = t
    names = ['drone', 'fsr_ideal', 'jaw', 'jaw_err', 'drone+jaw', 'fsr+jaw']
    print(f'\n2. y_success AUC within A / B\n{"input":12}' + ''.join(f'{e:>12}' for e in ENDS))
    for nm in names:
        print(f'{nm:12}' + ''.join(f'{t[f"{nm}|{e}"]["A"]:6.2f}/{t[f"{nm}|{e}"]["B"]:<5.2f}' for e in ENDS))
    for nm in ('jaw', 'jaw_err'):
        print(f'{nm} closing: A {t[nm + "|closing"]["A"]:.2f} B {t[nm + "|closing"]["B"]:.2f}')
    # jaw error at t0 vs outcome, per scenario (descriptive)
    res['jaw_err_t0'] = {s: {f'held_{k}': round(float(j_sl[(sc == s) & (y == k), 0, 2:].mean()), 4) for k in (0, 1)}
                         for s in ('A', 'B')}
    res['jaw_err_t0'].update({f'{s}_sd': round(float(j_sl[sc == s, 0, 2:].mean(1).std()), 4) for s in ('A', 'B')})
    print('jaw error at t0 [rad]:', res['jaw_err_t0'])
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    json.dump(res, open(a.out, 'w'), indent=1)
    print('wrote', a.out)


if __name__ == '__main__':
    main()
