"""Independent regression checks on every saved real-data update and result."""
import csv
import json
from pathlib import Path

import numpy as np
import pytest
from joint_ekf import run_joint_filter

SOURCE=Path(__file__).resolve().parents[1]/'source'


@pytest.mark.parametrize('trial',[f'trial{i:02d}' for i in range(1,6)])
def test_saved_recorded_result(trial):
    folder=SOURCE/'data'/trial
    start=json.loads((folder/'start.json').read_text())
    motion=json.loads((folder/'motion.json').read_text())
    bursts=[]
    for stop in ('start','halfway'):
        with (folder/f'{stop}_bearings.csv').open() as f:
            rows=list(csv.DictReader(f))
        assert len(rows)==50
        bursts.append([(float(r['z2_rad']),float(r['z3_rad'])) for r in rows])
    result=run_joint_filter(*bursts,start['range_camera_m'],motion['odom_forward_m'],
        start['sigma_range_m'],start['sigma_travel_m'],start['sigma_relative_bearing_rad'])
    saved=json.loads((folder/'results/estimate.json').read_text())
    np.testing.assert_allclose(result['state'],[saved['state'][k] for k in ('D_m','s_m','y2_m','y3_m')],rtol=0,atol=1e-12)
    np.testing.assert_allclose(result['covariance'],saved['covariance_m2'],rtol=0,atol=1e-12)
    assert result['accepted']==200 and result['rejected']==0
    assert result['mean_accepted_d2']==pytest.approx(saved['mean_accepted_d2'],abs=1e-12)
    for pair in ('12','13','23'):
        assert result[f'd{pair}_m']==pytest.approx(saved['pair_distances_m'][pair]['estimate'],abs=1e-12)
        assert result[f'sigma{pair}_m']==pytest.approx(saved['pair_distances_m'][pair]['sigma'],abs=1e-12)
    for h in result['history']:
        assert h['symmetric'] and h['diagonal_nonincreasing']
