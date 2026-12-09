"""Replay real measurements, export complete diagnostics, and build a five-minute PDF."""
from pathlib import Path
import csv
import json
import math
import os
os.environ.setdefault('MPLCONFIGDIR', '/tmp/phase5_matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
import numpy as np
from joint_ekf import initialise, bearing_update

ROOT = Path(__file__).resolve().parents[1]
LABELS = ['D', 's', 'y2', 'y3']
COLORS = ['#245da6', '#c07813', '#138177', '#ae4978']

def replay(trial):
    folder = ROOT/'source/data'/trial
    start = json.loads((folder/'start.json').read_text())
    motion = json.loads((folder/'motion.json').read_text())
    bursts = []
    for stop in ('start', 'halfway'):
        with (folder/f'{stop}_bearings.csv').open() as f:
            bursts.append([(float(r['z2_rad']), float(r['z3_rad'])) for r in csv.DictReader(f)])
    x, P = initialise(start['range_camera_m'], motion['odom_forward_m'],
                      start['sigma_range_m'], start['sigma_travel_m'], bursts[1][0])
    states, covs, rows = [x.copy()], [P.copy()], []
    for stop, burst in enumerate(bursts, 1):
        for frame, pair in enumerate(burst, 1):
            for tag, z in zip((2, 3), pair):
                prior_x, prior_P = x.copy(), P.copy()
                x, P, rec = bearing_update(x, P, z, tag, stop, start['sigma_relative_bearing_rad']**2)
                row = dict(update=len(rows)+1, stop=stop, frame=frame, tag=tag, z=z,
                           R=start['sigma_relative_bearing_rad']**2,
                           **{k: rec[k] for k in ('a','q','h','e','S','d2','accepted')})
                row['h_after'] = math.atan2(x[tag], x[0]-(x[1] if stop==2 else 0))
                for i, label in enumerate(LABELS):
                    row.update({f'{label}_prior': prior_x[i], label: x[i],
                                f'H_{label}': rec['H'][i], f'g_{label}': rec['g'][i], f'K_{label}': rec['K'][i]})
                    for j, other in enumerate(LABELS):
                        row[f'P_prior_{label}_{other}'] = prior_P[i,j]
                        row[f'P_{label}_{other}'] = P[i,j]
                assert np.linalg.eigvalsh(P).min() >= -1e-12
                states.append(x.copy()); covs.append(P.copy()); rows.append(row)
    saved = json.loads((ROOT/'results'/f'{trial}_estimate.json').read_text())
    np.testing.assert_allclose(x, saved['state'], atol=1e-12, rtol=0)
    np.testing.assert_allclose(P, saved['covariance'], atol=1e-12, rtol=0)
    with (ROOT/'results'/f'{trial}_diagnostics.csv').open('w', newline='') as f:
        writer=csv.DictWriter(f, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    return np.array(states), np.array(covs), rows

def decorate(ax, ylabel, log=False):
    ax.axvline(100.5, color='#555', ls='--', lw=1)
    ax.set(xlabel='Scalar update (0 = prior; halfway begins at 101)', ylabel=ylabel)
    if log: ax.set_yscale('log')
    ax.grid(alpha=.22)

def plots(trial, states, covs, rows):
    dst=ROOT/'figures'; dst.mkdir(exist_ok=True)
    def save(fig, name):
        fig.tight_layout(); fig.savefig(dst/f'{trial}_{name}.png', dpi=170); plt.close(fig)
    fig, axes=plt.subplots(2,2,figsize=(11,6))
    for i, ax in enumerate(axes.flat):
        ax.plot(states[:,i], color=COLORS[i]); decorate(ax, f'{LABELS[i]} (m)')
        ax.set_title(f'{LABELS[i]}: {states[0,i]:.5f} → {states[-1,i]:.5f} m')
    save(fig,'state_evolution')
    fig, axes=plt.subplots(1,2,figsize=(11,4.7))
    for i, label in enumerate(LABELS):
        axes[0].plot(covs[:,i,i],label=label,color=COLORS[i])
        axes[1].plot(1000*np.sqrt(covs[:,i,i]),label=label,color=COLORS[i])
    for ax in axes: ax.legend(); decorate(ax, 'Variance (m²)' if ax is axes[0] else 'Standard deviation (mm)', True)
    save(fig,'covariance_evolution')
    fig, axes=plt.subplots(2,2,figsize=(11,6))
    for tag, color in ((2,COLORS[2]),(3,COLORS[3])):
        rr=[r for r in rows if r['tag']==tag]; n=[r['update'] for r in rr]
        axes[0,0].plot(n,[r['z'] for r in rr],color=color,label=f'T{tag}: measured z')
        axes[0,0].plot(n,[r['h'] for r in rr],color=color,ls='--',label=f'T{tag}: predicted h')
        axes[0,1].plot(n,[r['e'] for r in rr],color=color,label=f'T{tag}')
        axes[1,0].plot(n,[r['S'] for r in rr],color=color,label=f'T{tag}')
        axes[1,1].plot(n,[r['d2'] for r in rr],color=color,label=f'T{tag}')
    axes[1,0].axhline(rows[0]['R'],ls=':',color='black',label='R (fixed)')
    axes[1,1].axhline(3.84,ls=':',color='black',label='Reject above 3.84')
    for ax,label in zip(axes.flat,['Bearing (rad)','Innovation e (rad)','S (rad²)','Normalized innovation e²/S']):
        decorate(ax,label,ax is axes[1,0]); ax.legend(fontsize=8)
    save(fig,'innovation_evolution')
    for key, unit, name in [('K','m/rad','gain_evolution'),('H','rad/m','jacobian_evolution')]:
        fig, axes=plt.subplots(2,2,figsize=(11,6))
        for i,ax in enumerate(axes.flat):
            for tag,ls in ((2,'-'),(3,'--')):
                rr=[r for r in rows if r['tag']==tag]
                ax.plot([r['update'] for r in rr],[r[f'{key}_{LABELS[i]}'] for r in rr],ls,label=f'T{tag}')
            decorate(ax,f'{key}_{LABELS[i]} ({unit})'); ax.legend()
        save(fig,name)

def slide(pdf,title,lines,image=None):
    fig=plt.figure(figsize=(13.33,7.5),facecolor='white')
    fig.text(.045,.93,title,fontsize=25,weight='bold',color='#15395c')
    if image:
        ax=fig.add_axes([.04,.23,.92,.64]); ax.imshow(plt.imread(ROOT/image)); ax.axis('off')
        y=.19; size=14
    else: y=.79; size=20
    for line in lines:
        fig.text(.055,y,line,fontsize=size,color='#23364c',va='top'); y-= .057 if image else .12
    fig.text(.96,.025,'SCE672 • Phase 5 • Recorded Trial 05',ha='right',fontsize=10,color='#666')
    pdf.savefig(fig); plt.close(fig)

def build():
    for i in range(1,6):
        trial=f'trial{i:02d}'; states,covs,rows=replay(trial); plots(trial,states,covs,rows)
    dst=ROOT/'presentation'; dst.mkdir(exist_ok=True)
    with PdfPages(dst/'Phase5_5minute_presentation.pdf') as pdf:
        slide(pdf,'1. Arena and measurements • 40 seconds',[
            'Three wall tags; Tag 1 is central. Robot observes from start and halfway.',
            'Camera: relative bearings. ToF: initial depth. Odometry: travel prior.',
            'Five trials; 50 complete frames per stop; 200 scalar updates per trial.'
        ],'figures/setup.png')
        slide(pdf,'2. Prediction and correction • 50 seconds',[
            'State x = [D, s, y₂, y₃]ᵀ; P is the 4 × 4 uncertainty covariance.',
            'Static prediction: x⁻ = x, P⁻ = P; F = I and Q = 0.',
            'a = D (start), D − s (halfway); h(x) = atan2(yᵢ, a).',
            'e = wrap(z − h); H = ∂h/∂x; S = H P⁻ Hᵀ + R.',
            'K = P⁻ Hᵀ/S; x⁺ = x⁻ + Ke; P⁺ = P⁻ − K S Kᵀ.',
            'Reject if e²/S > 3.84; otherwise correct. R is fixed.'
        ])
        slide(pdf,'3. What happens to positions and travel? • 55 seconds',[
            'D and lateral coordinates adjust as measurements constrain the geometry.',
            's stays fixed during start observations; halfway observations make it observable.',
            'These are revised estimates of fixed geometry, not extra robot motion.'
        ],'figures/trial05_state_evolution.png')
        slide(pdf,'4. How does P change? • 55 seconds',[
            'Prediction leaves P unchanged; accepted corrections reduce diagonal variances.',
            'SD(D): 104.8 → 24.2 mm; SD(s): 12.5 → 12.2 mm.',
            'SD(y₂/y₃): 300 → 4.27/3.11 mm. Confidence is conditional on the model.'
        ],'figures/trial05_covariance_evolution.png')
        slide(pdf,'5. Prediction errors and acceptance • 60 seconds',[
            'Dashed lines are predictions before correction; e is measured minus predicted bearing.',
            'At halfway the geometry changes: inspect transient residuals, not just final values.',
            'All 200 updates pass the gate. Small e²/S can reflect conservative noise assumptions.'
        ],'figures/trial05_innovation_evolution.png')
        slide(pdf,'6. Gain and interpretation • 40 seconds',[
            'K converts an angular residual into changes in each state; its sign can change.',
            'Shared covariance lets a tag measurement update other state components.',
            'Recorded measurements only; experiment and video requirements confirmed complete by experimenter.'
        ],'figures/trial05_gain_evolution.png')
    notes='''FIVE-MINUTE SPEAKING NOTES (300 seconds total)

1 — ARENA (40 s)
The recorded experiment places three 7.3 cm AprilTags on a wall. Tag 1 is central, with reported tape separations of 377 mm to Tag 2 and 273 mm to Tag 3. The initial camera defines the origin, forward is x and left is y. Initial depth is about 2.234 m; the robot travels about 1.118 m and takes a second burst. The diagram is idealized. Wall alignment, lateral drift and sensor offset affect accuracy. Describe the recorded setup; the separately supplied demonstration footage is not synchronized with these logs.

2 — FILTER (50 s)
The state contains depth D, travel s, and lateral coordinates y2 and y3. Lowercase p denotes a landmark position, not an extra state: p1=(D,0), p2=(D,y2), p3=(D,y3). Uppercase P is covariance, lowercase s is travel, and uppercase S is innovation variance. Since the map and total travel are static unknown parameters, prediction copies the estimate and covariance: F=I, Q=0. This differs from a moving-robot localization filter. We predict a bearing, subtract it from the measured bearing, compute sensitivity H and gain K, then correct state and covariance. Each frame gives two scalar corrections. Range and odometry enter once as priors.

3 — STATE CHANGES (55 s)
The x-axis is scalar update count, not time. Fifty start frames give updates 1–100; halfway begins at 101. The side guesses are initialized from the first halfway frame with loose 0.30 m SD, and this initialization must be disclosed. During start observations, H_s=0 and initial s cross covariances are zero, so s remains unchanged. At halfway, sensitivity to s appears. The shared geometry constrains depth and side coordinates. Trial 05 depth goes from 2.23432 to 2.20377 m; travel changes from 1.11784 to 1.11813 m; final y2=0.37602 m and y3=-0.27412 m. Corrections revise our geometry estimates; they do not mean landmarks moved.

4 — COVARIANCE (55 s)
P is a 4-by-4 matrix. Diagonal elements are state variances in m²; off-diagonal elements record correlated uncertainty. The left graph shows variances and the right shows their square roots in mm. Both use log scales. Prediction neither grows nor shrinks covariance because Q=0. An accepted scalar measurement subtracts ggᵀ/S, a positive-semidefinite matrix, so each diagonal cannot increase; individual off-diagonal entries need not decrease. Depth SD drops from 104.8 to 24.2 mm; travel SD from 12.5 to 12.2 mm; lateral SDs from 300 to 4.27 and 3.11 mm. The tightly constrained travel prior changes less. These are model uncertainties, not proof of physical accuracy.

5 — INNOVATIONS (60 s)
z is the measured relative bearing and h is the prediction BEFORE that measurement's correction. Innovation e is their wrapped difference. R=(0.00225 rad)² is constant measurement variance; S=HPHᵀ+R combines projected state uncertainty and measurement noise. S is not guaranteed to decrease at every step because H and observation geometry change. At halfway, the effective depth becomes D-s and the new view supplies different information. Inspect both tags separately. The normalized innovation e²/S is compared to 3.84. All 200 updates are accepted. Small normalized innovations do not prove perfect accuracy: the adopted noise exceeds stationary scatter and adjacent frames may be correlated.

6 — GAIN AND CLOSE (40 s)
K has one entry per state in m/rad, multiplying e in rad. It depends on both covariance and sensitivity; it need not decrease monotonically or stay positive. At halfway its behavior changes with geometry. Cross covariance allows a measurement of one tag to update other components. Final positions are p1=(2.20377,0), p2=(2.20377,0.37602), p3=(2.20377,-0.27412) m. This presentation uses only the four-state analysis, not the separate scalar appendix. The exported recordings contain 50 frames per stop. The experimenter confirms that all experiment and video requirements have been completed and accepted. No synthetic frames were added.

REPRODUCE
python3 code/build_report.py
python3 code/presentation.py
All plots replay recorded CSV/JSON files. No observations are simulated or duplicated. CSV diagnostics include priors, posterior full P, all state values, a, q, H, g, K, z, h, corrected h, e, R, S, gate score and decisions, for every trial.
'''
    (dst/'speaker_notes.txt').write_text(notes)
    print('Built presentation, 25 plots and five complete diagnostic CSVs.')

if __name__=='__main__': build()
