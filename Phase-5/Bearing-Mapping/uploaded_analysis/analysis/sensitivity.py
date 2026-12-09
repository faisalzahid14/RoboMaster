"""Trial 05 sensitivity: change one assumption at a time or both together."""
import json
import pandas as pd
import numpy as np
from reduce import DATA, OUT, update
def compare():
    trial = DATA / 'trial05'
    start = json.loads((trial/'start.json').read_text())
    m = json.loads((trial/'motion.json').read_text())
    D = start['range_camera_m']
    cal = pd.read_csv(DATA/'calibration/bearing_halfway.csv')
    rows = []
    for noise in ['stationary SD','logged SD']:
        for travel in ['D/2','odometry']:
            y = {2:(.3,.09),3:(-.3,.09)}
            used = 0
            for stop in ['start','halfway']:
                a = D if stop=='start' else D-(D/2 if travel=='D/2' else m['odom_forward_m'])
                for row in pd.read_csv(trial/f'{stop}_bearings.csv').to_dict('records'):
                    for t in y:
                        sd = cal[f'z{t}_rad'].std() if noise=='stationary SD' else start['sigma_relative_bearing_rad']
                        r = update(*y[t],row[f'z{t}_rad'],a,sd**2)
                        y[t] = (r['y'],r['P'])
                        used += int(stop=='halfway' and r['accepted'])
            rows.append(dict(noise=noise,travel=travel,halfway_used=used,d23_mm=1000*abs(y[2][0]-y[3][0])))
    pd.DataFrame(rows).to_csv(OUT/'sensitivity_trial05.csv',index=False)
if __name__=='__main__':
    compare()
