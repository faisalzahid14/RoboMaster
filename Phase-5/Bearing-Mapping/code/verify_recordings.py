"""Verify recorded inputs and their use in the reported four-state analysis."""
from pathlib import Path
import csv
import hashlib
import json
import numpy as np
from joint_ekf import run_joint_filter
ROOT=Path(__file__).resolve().parents[1]
def rows(p):
    with p.open() as f: return list(csv.DictReader(f))
def verify():
    trials=[]
    for folder in sorted((ROOT/'source/data').glob('trial*')):
        s=json.loads((folder/'start.json').read_text())
        m=json.loads((folder/'motion.json').read_text())
        bursts=[]; stops=[]
        for stop in ('start','halfway'):
            p=folder/f'{stop}_bearings.csv'; raw=rows(p)
            stamps=[float(r['stamp_s']) for r in raw]
            assert all(b>a for a,b in zip(stamps,stamps[1:])), p
            for r in raw:
                beta=np.arctan2(s['image']['cx_px']-np.array([float(r[f'u{i}_px']) for i in (1,2,3)]),s['image']['fx_px'])
                np.testing.assert_allclose(beta,[float(r[f'beta{i}_rad']) for i in (1,2,3)],atol=1e-14,rtol=0)
                np.testing.assert_allclose([beta[1]-beta[0],beta[2]-beta[0]], [float(r['z2_rad']),float(r['z3_rad'])],atol=1e-14,rtol=0)
            bursts.append([(float(r['z2_rad']),float(r['z3_rad'])) for r in raw])
            stops.append(dict(stop=stop,frames=len(raw),first_stamp_s=stamps[0],last_stamp_s=stamps[-1],sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
        result=run_joint_filter(*bursts,s['range_camera_m'],m['odom_forward_m'],s['sigma_range_m'],s['sigma_travel_m'],s['sigma_relative_bearing_rad'])
        saved=json.loads((ROOT/'results'/f'{folder.name}_estimate.json').read_text())
        np.testing.assert_allclose(result['state'],saved['state'],rtol=0,atol=1e-12)
        np.testing.assert_allclose(result['covariance'],saved['covariance'],rtol=0,atol=1e-12)
        assert len(result['history'])==2*sum(len(b) for b in bursts)
        for rec in result['history']:
            assert abs(rec['e']-(bursts[rec['stop']-1][rec['frame']][rec['tag']-2]-rec['h'])) < 1e-14
        trials.append(dict(trial=folder.name,stops=stops,scalar_updates=len(result['history']),results_reproduced=True))
    files=[]
    local=ROOT.parent/'Phase5/measurements'
    for p in sorted(local.rglob('*')):
        if p.is_file():
            rel=p.relative_to(local)
            target=ROOT/'source'/rel if rel.parts[0]=='calibration' else ROOT/'source/data'/rel
            assert p.read_bytes()==target.read_bytes(),rel
            files.append(str(rel))
    meta=json.loads((ROOT/'media/video_metadata.json').read_text())
    assert hashlib.sha256((ROOT/'media'/meta['filename']).read_bytes()).hexdigest()==meta['sha256']
    audit=dict(verified_on='2026-12-09',trials=trials,scalar_updates=sum(t['scalar_updates'] for t in trials),
        original_local_input_files_matched=len(files) if local.exists() else None,video_hash_matches=True,
        pipeline_check='Every correction uses a logged relative bearing; no generated, resampled or duplicated observations were added. Worked-example test values are separate from trial estimation.',
        user_confirmation='User confirms real-time physical acquisition and completion of experiment/video requirements, including the video already present on GitHub.',
        verification_scope='Checks establish input consistency and result reproduction; physical acquisition and course acceptance are user-confirmed. Exported trial bursts contain 50 frames per stop; the independent bearing calibration contains 200.')
    (ROOT/'results/recording_verification.json').write_text(json.dumps(audit,indent=2)+'\n')
    print('Verified:',len(trials),'trials,',audit['scalar_updates'],'logged corrections,',len(files),'matching input files; video hash matches.')
    return audit
if __name__=='__main__':verify()
