"""Replay the Phase 5 bearing measurements using Lecture 14B, appendix A4."""
from pathlib import Path
import math
import json
import pandas as pd
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'measurements'
OUT = ROOT / 'results'
TAPE_MM = {'12': 377., '13': 273., '23': 650.}


def update(y, variance, z, depth, noise):
    h = math.atan2(y, depth)
    H = depth / (depth**2 + y**2)
    e = z - h
    S = H**2 * variance + noise
    K = variance * H / S
    score = e**2 / S
    accepted = score <= 3.84
    new_y = y + K * e if accepted else y
    new_var = variance * noise / S if accepted else variance
    if accepted and not 0 < new_var < variance:
        raise ArithmeticError('Accepted observation must reduce variance')
    return dict(y=new_y, P=new_var, h=h, H=H, e=e, S=S, K=K, d2=score,
                accepted=accepted, after_residual=z-math.atan2(new_y, depth))


def analyze():
    calib = pd.read_csv(DATA / 'calibration/bearing_halfway.csv')
    sigma = calib[['z2_rad', 'z3_rad']].std(ddof=1).to_numpy()
    traces, pairs, drives = [], [], []
    for folder in sorted(DATA.glob('trial*')):
        trial = int(folder.name[-2:])
        start = json.loads((folder / 'start.json').read_text())
        motion = json.loads((folder / 'motion.json').read_text())
        D = start['range_camera_m']
        drives.append(dict(trial=trial, D=D, target=D/2, forward=motion['odom_forward_m'],
                           lateral=motion['odom_lateral_m'], yaw_deg=np.degrees(motion['heading_change_rad'])))
        states = {2: (.30,.09), 3: (-.30,.09)}
        for stop, depth in [('start', D), ('halfway', D/2)]:
            readings = pd.read_csv(folder / f'{stop}_bearings.csv')
            for frame, row in readings.iterrows():
                for tag in states:
                    z = row[f'beta{tag}_rad'] - row['beta1_rad']
                    if not np.isclose(z, row[f'z{tag}_rad'], atol=1e-10, rtol=0):
                        raise ValueError('Relative bearing mismatch')
                    rec = update(*states[tag], z, depth, sigma[tag-2]**2)
                    states[tag] = rec['y'], rec['P']
                    traces.append(dict(trial=trial, stop=stop, frame=frame+1, tag=tag, z=z, **rec))
        (y2,p2),(y3,p3) = states.values()
        for pair, distance, var in [('12',abs(y2),p2),('13',abs(y3),p3),('23',abs(y2-y3),p2+p3)]:
            mm = distance*1000
            pairs.append(dict(trial=trial, D_m=D, pair=pair, estimate_mm=mm, tape_mm=TAPE_MM[pair],
                              error_mm=mm-TAPE_MM[pair], sd_mm=1000*math.sqrt(var)))
    OUT.mkdir(exist_ok=True)
    for name, rows in [('updates',traces),('distances',pairs),('motion',drives)]:
        pd.DataFrame(rows).to_csv(OUT / f'{name}.csv',index=False)
    df = pd.DataFrame(pairs)
    summary = df.groupby('pair').error_mm.agg(mean='mean',mae=lambda s:s.abs().mean(),minimum='min',maximum='max')
    summary.to_csv(OUT/'error_summary_mm.csv')


if __name__ == '__main__':
    analyze()
