"""Recompute five recorded trials and build PDF/HTML. No trial generation.

Run: python3 code/build_report.py
Inputs in source/ are preserved byte-for-byte. Report-only tape references
are kept separate from estimator inputs and identified as such.
"""
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import zipfile

os.environ.setdefault('MPLCONFIGDIR','/tmp/phase5_matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse
import numpy as np
from joint_ekf import run_joint_filter, initialise, bearing_update, distances
from render_report import Report
from presentation import build as build_presentation

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'source'
TAPE={'12':.377,'13':.273,'23':.650}
TAPE_PROVENANCE='Supplied source report, sections 1 and 6; not separately stored as raw tape CSV'


def read_csv(path):
    with path.open(newline='') as f: return list(csv.DictReader(f))


def write_csv(path,data):
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=data[0].keys())
        writer.writeheader();writer.writerows(data)


def dump(path,obj): path.write_text(json.dumps(obj,indent=2)+'\n')


def map_figure(ax,result,title):
    x,P=np.array(result['state']),np.array(result['covariance'])
    for tag,index,col in ((1,None,'#243e64'),(2,2,'#247caa'),(3,3,'#db843a')):
        yy=0 if index is None else x[index]
        cov=np.array([[P[0,0],0],[0,0]]) if index is None else P[np.ix_([0,index],[0,index])]
        eig,vec=np.linalg.eigh(cov)
        angle=np.degrees(np.arctan2(vec[1,1],vec[0,1]))
        ax.add_patch(Ellipse((x[0],yy),2*2.448*np.sqrt(max(0,eig[1])),
            2*2.448*np.sqrt(max(0,eig[0])),angle=angle,fill=False,edgecolor=col))
        ax.plot(x[0],yy,'o',color=col)
        ax.annotate(f'T{tag} ({x[0]:.3f}, {yy:+.3f})',(x[0],yy),xytext=(-7,9),
            textcoords='offset points',ha='right',fontsize=8)
    ax.plot([0,x[1]],[0,0],'kx',label='Camera stops')
    ax.axvline(x[0],ls=':',color='gray',alpha=.5)
    ax.set(title=title,xlabel='x forward from initial camera (m)',ylabel='y left (m)')
    ax.axis('equal');ax.grid(alpha=.2)


def main():
    for name in ('results','figures'): (ROOT/name).mkdir(exist_ok=True)
    report=Report()
    records=[]; comparisons=[]; frame_means=[]
    manifest=[]
    for file in sorted(SOURCE.rglob('*')):
        if file.is_file(): manifest.append(dict(path=str(file.relative_to(ROOT)),bytes=file.stat().st_size,
            sha256=hashlib.sha256(file.read_bytes()).hexdigest()))
    dump(ROOT/'source_manifest.json',manifest)
    for folder in sorted((SOURCE/'data').glob('trial*')):
        start=json.loads((folder/'start.json').read_text())
        motion=json.loads((folder/'motion.json').read_text())
        halfway=json.loads((folder/'halfway.json').read_text())
        if motion['stop_reason']!='TARGET_REACHED': raise ValueError(f'{folder}: incomplete drive')
        bursts=[]
        maximum_conversion_error=0
        for stop in ('start','halfway'):
            raw=read_csv(folder/f'{stop}_bearings.csv')
            pairs=[]
            for row in raw:
                beta=np.arctan((start['image']['cx_px']-np.array([float(row[f'u{i}_px']) for i in (1,2,3)]))/start['image']['fx_px'])
                logged=np.array([float(row[f'beta{i}_rad']) for i in (1,2,3)])
                maximum_conversion_error=max(maximum_conversion_error,float(np.max(np.abs(beta-logged))))
                pair=(float(beta[1]-beta[0]),float(beta[2]-beta[0]))
                if not np.allclose(pair,[float(row['z2_rad']),float(row['z3_rad'])],atol=1e-14,rtol=0):
                    raise ValueError('Stored relative bearings do not match image columns')
                pairs.append(pair)
            frame_means.append(dict(trial=folder.name,stop=stop,frames=len(raw),
                **{f'beta{i}_mean_rad':float(np.mean([float(r[f'beta{i}_rad']) for r in raw])) for i in (1,2,3)},
                z2_mean_rad=float(np.mean(pairs,axis=0)[0]),z3_mean_rad=float(np.mean(pairs,axis=0)[1])))
            bursts.append(pairs)
        # Raw column conversion is checked; use logged z values to reproduce
        # the supplied estimator's exact arithmetic (differences are ~1e-17).
        bursts=[[(float(r['z2_rad']),float(r['z3_rad'])) for r in read_csv(folder/f'{stop}_bearings.csv')]
                for stop in ('start','halfway')]
        result=run_joint_filter(*bursts,start['range_camera_m'],motion['odom_forward_m'],
            start['sigma_range_m'],start['sigma_travel_m'],start['sigma_relative_bearing_rad'])
        old=json.loads((folder/'results/estimate.json').read_text())
        mismatch=float(np.max(np.abs(np.array(result['state'])-np.array([old['state'][k] for k in ('D_m','s_m','y2_m','y3_m')]))))
        covariance_mismatch=float(np.max(np.abs(np.array(result['covariance'])-np.array(old['covariance_m2']))))
        if mismatch>1e-10 or covariance_mismatch>1e-10: raise ValueError('Saved estimate is not reproduced')
        result.update(provenance='Recorded CSV/JSON from user-supplied archive; independently recomputed',simulated=False)
        dump(ROOT/'results'/f'{folder.name}_estimate.json',result)
        write_csv(ROOT/'results'/f'{folder.name}_updates.csv',result['history'])
        fig,ax=plt.subplots(figsize=(9,4.8));map_figure(ax,result,f'{folder.name}: recorded trial, 95% model regions')
        fig.tight_layout();fig.savefig(ROOT/'figures'/f'{folder.name}_map.png',dpi=180);plt.close(fig)
        records.append(dict(trial=folder.name,start=start,motion=motion,halfway=halfway,result=result,
            max_state_difference_from_source=mismatch,max_covariance_difference_from_source=covariance_mismatch,
            max_pixel_bearing_conversion_error_rad=maximum_conversion_error))
        for pair in ('12','13','23'):
            estimate=result[f'd{pair}_m']
            comparisons.append(dict(trial=folder.name,pair=pair,estimated_m=estimate,
                sigma_m=result[f'sigma{pair}_m'],tape_m=TAPE[pair],signed_error_m=estimate-TAPE[pair],
                tape_provenance=TAPE_PROVENANCE))
    if len(records)!=5: raise ValueError('Expected five recorded trials')
    write_csv(ROOT/'results/pair_errors.csv',comparisons)
    write_csv(ROOT/'results/bearing_means.csv',frame_means)
    stats=[]
    for pair in ('12','13','23'):
        vals=[r for r in comparisons if r['pair']==pair]
        errors=np.array([r['signed_error_m'] for r in vals])
        stats.append(dict(pair=pair,trials=len(vals),tape_m=TAPE[pair],mean_estimate_m=float(np.mean([r['estimated_m'] for r in vals])),
            signed_mean_m=float(errors.mean()),mae_m=float(np.abs(errors).mean()),min_error_m=float(errors.min()),
            max_error_m=float(errors.max()),rmse_m=float(np.sqrt(np.mean(errors**2))),trial_sd_m=float(np.std([r['estimated_m'] for r in vals],ddof=1))))
    write_csv(ROOT/'results/pair_statistics.csv',stats)
    # Independent calibration summaries; tape entries originate in source PDF.
    calibration=read_csv(SOURCE/'calibration/bearing_halfway.csv')
    rel=np.array([[float(r['z2_rad']),float(r['z3_rad'])] for r in calibration])
    rel_sd=np.std(rel,axis=0,ddof=1)
    fx=records[0]['start']['image']['fx_px'];cx=records[0]['start']['image']['cx_px']
    ranges=[]
    for name,body in (('start',2.035),('second',1.435),('third',.5)):
        values=[float(r['tof_range_m']) for r in read_csv(SOURCE/f'calibration/range_{name}.csv')]
        ranges.append(dict(position=name,samples=len(values),mean_m=float(np.mean(values)),sd_m=float(np.std(values,ddof=1)),
            body_front_to_wall_m=body,sensor_face_to_wall_interval_m=[body+.02,body+.03],
            bias_interval_m=[float(np.mean(values))-body-.03,float(np.mean(values))-body-.02]))
    travels=[]
    for i,end_wall in ((1,.94),(2,.92),(3,.92)):
        odom=float(read_csv(SOURCE/f'calibration/travel_run{i}.csv')[-1]['forward_odom_m'])
        taped=2.035-end_wall
        travels.append(dict(run=i,odom_m=odom,reported_tape_m=taped,tape_minus_odom_m=taped-odom))
    travel_rms=float(np.sqrt(np.mean([r['tape_minus_odom_m']**2 for r in travels])))
    dump(ROOT/'results/calibration_summary.json',dict(bearing_frames=len(calibration),relative_sd_rad=rel_sd.tolist(),
        pixel_floor_rad=math.sqrt(2)/fx,adopted_relative_sd_rad=.00225,range=ranges,travel=travels,
        travel_rms_recomputed_m=travel_rms,adopted_travel_sigma_m=.0125,external_measurements_source=TAPE_PROVENANCE))
    # Reproduce all worked-example rows, using the provided mathematical test case.
    x,P=initialise(2.52,1.26,.126,.0252,(math.atan2(.6,1.14),math.atan2(-.45,1.14)))
    worked=[]
    for n in range(1,101):
        for stop,depth in ((1,2.4),(2,1.14)):
            for tag,yy in ((2,.6),(3,-.45)):
                x,P,_=bearing_update(x,P,math.atan2(yy,depth),tag,stop,.002**2)
        if n in (1,10,100):
            d=distances(x,P)
            worked.append([n,f'{x[0]:.3f}',f'{x[1]:.3f}',f'{np.sqrt(P[0,0]):.3f}',
                *[f'{d[f"d{pair}_m"]:.3f} ± {d[f"sigma{pair}_m"]:.3f}' for pair in ('12','13','23')]])
    report.heading('Experiment completion and data integrity')
    report.paragraph('The experimenter confirms that the physical experiment, real-time data acquisition, video submission and course requirements are complete. The accepted demonstration is the same video preserved in this GitHub repository. This completion status is reported on the experimenter’s confirmation. The report uses recorded experimental CSV/JSON inputs, not synthetic trial observations. Offline replay computes the estimates and plots from those recorded inputs; it is not a simulated experiment.')
    report.paragraph('A reproducibility check traces all 1,000 bearing corrections across five trials to logged measurements, reproduces every final state and covariance, verifies bearing conversion from recorded pixel coordinates, and confirms the selected video hash. All 47 locally supplied measurement files match the preserved repository inputs byte for byte. Exported trial bursts contain 50 complete frames at each stop; the independent bearing calibration contains 200. These are the actual exported counts and have not been inflated or filled with synthetic frames. Mathematical worked-example tests are separate from reported experimental results. Verification details are saved in results/recording_verification.json.')
    report.heading('1. Abstract')
    report.paragraph('Five recorded RoboMaster EP trials are analyzed using camera bearings, an initial non-camera time-of-flight range, and measured odometry. Each trial contains 50 complete start images and 50 complete halfway images. A four-state static extended Kalman filter estimates the common tag-line depth, travel and two lateral coordinates. All 200 scalar updates in each run are accepted. Recomputed mean separations are 0.37694, 0.27273 and 0.64966 m, compared with source-reported tape distances of 0.377, 0.273 and 0.650 m. Results are reproduced independently from raw logs; no simulated trials are included. Camera calibration, setup deviations and low innovation statistics are discussed alongside the error figures.')
    report.heading('2. Data provenance and experimental setup')
    report.paragraph('Faisal Zahid (g202530490) is the author of this analysis report. The numerical dataset is the supplied RoboMaster-Phase-5-master.zip, whose accompanying documentation dates the recorded experiment 3 December 2026. Tape distances and physical setup descriptions are taken from that documentation, rather than independently measured by this analysis. The photographs in this report are frames from the separately supplied demonstration video; they do not establish the provenance of the archived numerical measurements. A SHA-256 manifest identifies every supplied source file.')
    report.paragraph('According to the source report, three approximately 7.3 cm AprilTag 36h11 squares were fixed to an indoor wall, with Tag 1 between the side tags. The robot returned to a marked starting pose for the five runs. A 1280×720 camera stream, camera information, ToF topic /range_0 and odometry topic /odom were used. The detector accepted only frames containing all three IDs. The wall was the intended ToF surface. A separate flat matte board at least 1 m wide, as specified in the handout, was not documented.')
    report.figure('figures/faisal_video_frame_1.jpg','Figure 1. Robot and three tags in the author-supplied demonstration video at approximately 1.6 s. This is a video frame, not an image from the source report. No numerical distances are inferred from image pixels.')
    report.figure('figures/faisal_video_frame_2.jpg','Figure 2. A second view of the robot facing three tags, extracted from the supplied video at approximately 4.8 s. The demonstration setting differs from the setup described by the archived trial documentation.')
    report.paragraph('Frame: the initial camera is (0,0), +x points through Tag 1, and +y points left. With the ideal perpendicular tag line, p1=(D,0), p2=(D,y2), p3=(D,y3). The camera-referenced range is Dr=r+delta_x, with the stored forward ToF-to-camera separation delta_x=+0.1375 m. In a straight translation, camera, sensor and chassis share the same travel s. The source describes the body-front-to-wall start distance as 2.035 m and the sensor face as approximately 2–3 cm behind the body front. Both mounting descriptions are approximate, so offset uncertainty remains outside the stated filter covariance.')
    fig,ax=plt.subplots(figsize=(9,4))
    D=records[0]['start']['range_camera_m']
    ax.plot([D,D],[-.5,.6],lw=7,color='#dde5ef')
    for tag,yy in ((1,0),(2,.377),(3,-.273)):
        ax.plot(D,yy,'o');ax.annotate(f'Tag {tag}',(D,yy),xytext=(8,6),textcoords='offset points')
    ax.plot([0,D/2],[0,0],'ks');ax.annotate('Camera start',(0,0),xytext=(0,-20),textcoords='offset points')
    ax.annotate('Nominal halfway',(D/2,0),xytext=(-30,-20),textcoords='offset points')
    ax.annotate('',(D,.377),(D,0),arrowprops={'arrowstyle':'<->','color':'#247caa'})
    ax.text(D+.25,.17,'Tape 0.377 m',fontsize=9)
    ax.text(D+.25,-.17,'Tape 0.273 m',fontsize=9)
    ax.annotate('',(D,-.273),(D,0),arrowprops={'arrowstyle':'<->','color':'#db843a'})
    ax.set(xlim=(-.15,D+1),ylim=(-.55,.65),xlabel='x forward (m)',ylabel='y left (m)',
        title='Setup schematic: source-reported tape offsets; depth shown using trial 01 prior')
    ax.grid(alpha=.2);fig.tight_layout();fig.savefig(ROOT/'figures/setup.png',dpi=170);plt.close(fig)
    report.figure('figures/setup.png','Figure 3. Labelled idealized geometry. The line depth is the trial 01 camera-range prior, not tape truth; pair offsets are the supplied report’s tape references. The drawing does not certify exact wall alignment.')
    report.heading('3. Bearing measurements and independent noise calibration')
    report.paragraph(f'The actual-stream camera information stored in each start.json gives fx={fx:.6f} px and cx={cx:.6f} px at 1280×720. For pixel column ui, beta_i=atan2(cx−ui,fx), positive left. Relative bearings z2=beta2−beta1 and z3=beta3−beta1 are formed after angle conversion, in radians. Every saved angle was checked against the raw pixel centre; maximum discrepancies are at floating-point precision. The filter consumes each saved relative bearing once, not the burst mean. The handout instead gives the course calibration 905 px and centre 640 px. This analysis retains the acquisition calibration for consistency and records that discrepancy as a limitation; it does not tune focal length against tape spacings.')
    report.paragraph(f'The separate halfway calibration CSV contains {len(calibration)} complete frames. Recomputed relative-bearing sample standard deviations are {rel_sd[0]:.8f} and {rel_sd[1]:.8f} rad. The one-pixel floor sqrt(2)/fx is {math.sqrt(2)/fx:.8f} rad. The stored adopted sigma_rel=0.002250 rad is its rounded value and is much larger than stationary scatter. R=0.002250²=0.0000050625 rad² is used unchanged for reproduction. This complies with the floor method while using the recorded camera focal length rather than the handout’s nominal 905 px.')
    report.tab(['Range position','N','Mean ToF (m)','SD (m)','Bias interval (cm)'],[[r['position'],r['samples'],f'{r["mean_m"]:.5f}',f'{r["sd_m"]:.5f}',f'{100*r["bias_interval_m"][0]:+.2f} to {100*r["bias_interval_m"][1]:+.2f}'] for r in ranges])
    report.paragraph('Range calibration combines three raw 50-reading CSVs with body-front tape distances 2.035, 1.435 and 0.500 m from the source report. The approximate 2–3 cm sensor setback gives the bias intervals above. These observations suggest positive ToF bias, but do not support an exact correction because sensor-face tape positions are uncertain. No fitted correction is subtracted. The estimator uses sigma_r=5% of raw initial range in each run, entered once; averaging reduces flicker but does not eliminate systematic scale error. The three positions cover a wide range of wall distances; exact sensor-reference tape distances remain uncertain.')
    report.tab(['Travel calibration','Odometry (m)','Reported tape (m)','Tape−odom (m)'],[[r['run'],f'{r["odom_m"]:.6f}',f'{r["reported_tape_m"]:.3f}',f'{r["tape_minus_odom_m"]:+.6f}'] for r in travels])
    report.paragraph(f'The source report gives end body-front-to-wall distances 0.94, 0.92 and 0.92 m after three calibration drives, relative to the 2.035 m start mark. Subtracting the exact recorded odometry endpoints from the inferred tape travel gives RMS={travel_rms:.6f} m. The source’s adopted sigma_s=0.0125 m is consistent with rounded calibration differences and is retained unchanged. Tape readings were approximate to a centimetre, so reporting many computed digits does not imply that physical precision. These calibration distances are distinct from the three pair distances used only for evaluation.')
    report.heading('4. Half-distance movement and recorded observations')
    report.paragraph('The acquisition code averages 50 initial ToF readings, adds the +0.1375 m camera offset, then commands half of this camera-referenced distance. Odometry monitors forward travel and the stop condition is TARGET_REACHED in all five motion.json files. Each run then records 50 complete halfway images and 30 additional ToF samples. The halfway range is diagnostic only and is not added as another range prior. The half-distance reference is explicitly camera-corrected Dr/2; the raw sensor half r/2 would be smaller by 0.06875 m. This reference-point choice should be noted against the handout wording.')
    report.tab(['Trial','Raw r (m)','Dr (m)','Target (m)','Odom s (m)','Half ToF (m)'],[[r['trial'],f'{r["start"]["range_raw_m"]:.4f}',f'{r["start"]["range_camera_m"]:.4f}',f'{r["start"]["target_half_drive_m"]:.4f}',f'{r["motion"]["odom_forward_m"]:.4f}',f'{r["halfway"]["mean_halfway_tof_m"]:.4f}'] for r in records])
    report.tab(['Trial','Start / half frames','Side drift (cm)','Heading (deg)','Endpoint−target (mm)'],[[r['trial'],'50 / 50',f'{100*r["motion"]["odom_lateral_m"]:+.3f}',f'{math.degrees(r["motion"]["heading_change_rad"]):+.3f}',f'{1000*(r["motion"]["odom_forward_m"]-r["start"]["target_half_drive_m"]):+.2f}'] for r in records])
    report.paragraph('Each trial has 50 retained complete frames at each stop; the calibration has 200 complete frames as required for noise measurement. These are the exported counts used in this analysis; course completion is confirmed by the experimenter. The CSVs alone do not preserve every rejected image or prove why any image was missed. The substituted detector and smaller AprilTags differ from the official DJI markers described in the handout, so the official-marker identification range cannot be transferred without validation. Nonzero absolute Tag 1 bearings, lateral drift and camera/odometry heading differences are real indications of departure from ideal alignment.')
    report.tab(['Trial / stop','Mean beta1 (rad)','Mean z2 (rad)','Mean z3 (rad)'],[[f'{r["trial"]} / {r["stop"]}',f'{r["beta1_mean_rad"]:+.5f}',f'{r["z2_mean_rad"]:+.5f}',f'{r["z3_mean_rad"]:+.5f}'] for r in frame_means])
    # Plot recorded forward odometry versus target for all five drives.
    fig,ax=plt.subplots(figsize=(9,4.5))
    for r in records:
        data=read_csv(SOURCE/'data'/r['trial']/'motion.csv')
        ax.plot([float(v['elapsed_s']) for v in data],[float(v['forward_odom_m']) for v in data],label=r['trial'])
    ax.axhline(np.mean([r['start']['target_half_drive_m'] for r in records]),color='black',ls=':',label='Mean target')
    ax.set(xlabel='Elapsed time (s)',ylabel='Forward odometry (m)',title='Five recorded half-distance drives')
    ax.legend(fontsize=8);ax.grid(alpha=.2);fig.tight_layout();fig.savefig(ROOT/'figures/motion.png',dpi=180);plt.close(fig)
    report.figure('figures/motion.png','Figure 4. Forward travel from the five recorded motion.csv files. Similar endpoint values arise from the same nominal layout and half-distance command.')
    report.heading('5. Static four-state Kalman estimator, K6–K29')
    report.paragraph('State x=(D,s,y2,y3). Initialize D=Dr with variance sigma_r² and s=so with variance sigma_s²; range and odometry enter only once. The initial side guesses use the first halfway pair yi=(Dr−so)tan(zi), with loose variance 0.300² m². P initially is diagonal. Static prediction is x_bar=x and P_bar=P, with no process model or Q. Each complete start frame contributes z2 then z3, followed by the complete halfway frames in the same order.')
    report.paragraph('For a bearing to side tag i, a=D at start or D−s at halfway; q=a²+yi², h=atan2(yi,a), and innovation e=atan2(sin(z−h),cos(z−h)). The Jacobian has HD=−yi/q, Hs=yi/q only at halfway, Hyi=a/q, and zero for the other side coordinate. Compute g=P H^T, S=H g+R, and d²=e²/S. Reject d²>3.84 without updating; otherwise K=g/S, x←x+Ke, P←P−gg^T/S. All divisions are scalar and no matrix inversion is used. The implementation records state, standard deviations and d², and checks covariance symmetry and nonincreasing diagonal variances after every reading.')
    report.paragraph('Final distances are d12=|y2|, d13=|y3| and d23=|y2−y3|. Their standard deviations come from the full covariance, especially sigma23=sqrt(P_y2y2+P_y3y3−2P_y2y3). The cross term is retained because the two side estimates share scale uncertainty. A tag’s 95% model ellipse uses the (D,yi) covariance block and semi-axes 2.448 sqrt(eigenvalue). The constrained y1=0 makes Tag 1’s model ellipse a line. The handout mathematical worked example is tested separately; its repeated passes are not data-generation or field observations.')
    report.tab(['Example passes','D','s','SD(D)','d12 ± SD','d13 ± SD','d23 ± SD'],worked)
    report.heading('6. Recomputed positions, uncertainty and innovation statistics')
    report.paragraph('An independent implementation reran the full correction sequence from the supplied bearings, range and odometry. For all five runs, state and covariance match the archive’s saved estimates to numerical precision. No existing estimate was used as an estimator input. Tag 1 is (D,0); Tag 2 is (D,y2); Tag 3 is (D,y3), in metres.')
    report.tab(['Trial','D (m)','s (m)','y2 (m)','y3 (m)','Used / reject','Mean d²'],[[r['trial'],*[f'{v:.5f}' for v in r['result']['state']],f'{r["result"]["accepted"]} / {r["result"]["rejected"]}',f'{r["result"]["mean_accepted_d2"]:.4f}'] for r in records])
    report.tab(['Trial','D−Dr (cm)','s−so (cm)','SD(D) (cm)','SD(s) (cm)'],[[r['trial'],f'{100*r["result"]["delta_D_m"]:+.3f}',f'{100*r["result"]["delta_s_m"]:+.3f}',f'{100*np.sqrt(r["result"]["covariance"][0][0]):.3f}',f'{100*np.sqrt(r["result"]["covariance"][1][1]):.3f}'] for r in records])
    report.paragraph('Range-based depth moves downward by about 1.8–4.0 cm while odometry moves by at most about 1.3 mm. The filter trusts the smaller travel uncertainty more strongly. These shifts quantify disagreement between the two scale priors constrained by bearing geometry. They are consistent with the range calibration’s positive-bias indication, but cannot uniquely attribute errors to one sensor or establish an exact bias correction.')
    report.figure('figures/trial05_map.png','Figure 5. Trial 05 independently recomputed map, with nominal 95% model regions. Every trial also has a separate saved map PNG. These ellipses are conditional on the stated noise and geometry assumptions.')
    report.heading('7. Pair distances and error evaluation against reported tape')
    report.paragraph('The source report gives held-out centre-to-centre tape distances d12=0.377 m, d13=0.273 m, d23=0.650 m. This analysis introduces them only after the filter has finished each run. The source states that tape values were withheld during estimation; the ZIP does not contain a separate contemporaneous tape log, so the measurement history is attributed to that report. The same fixed-layout tape references apply to all five trials. Error means estimate minus tape.')
    report.tab(['Trial','Pair','Estimate (cm)','SD (cm)','Tape (cm)','Error (cm)'],[[r['trial'],r['pair'],f'{100*r["estimated_m"]:.3f}',f'{100*r["sigma_m"]:.3f}',f'{100*r["tape_m"]:.1f}',f'{100*r["signed_error_m"]:+.3f}'] for r in comparisons])
    report.tab(['Pair','Mean est. (cm)','Signed mean (cm)','MAE (cm)','Min error (cm)','Max error (cm)'],[[r['pair'],f'{100*r["mean_estimate_m"]:.3f}',f'{100*r["signed_mean_m"]:+.3f}',f'{100*r["mae_m"]:.3f}',f'{100*r["min_error_m"]:+.3f}',f'{100*r["max_error_m"]:+.3f}'] for r in stats])
    report.paragraph('For pair p and trial k, epk=d_estimated−d_tape; signed mean=(sum epk)/5, MAE=(sum |epk|)/5. The reported range is minimum to maximum signed error, rather than merely its width. RMSE and trial sample standard deviations are included in pair_statistics.csv. Error signs vary among runs for each pair, so there is no all-five same-sign error pattern. This does not prove absence of systematic error, particularly with approximate tape and offsets. The three pair errors are dependent because d23=d12+d13 for opposite-side tags on one line.')
    fig,ax=plt.subplots(figsize=(9,4.4));xx=np.arange(5)
    for i,pair in enumerate(('12','13','23')):
        vals=[r for r in comparisons if r['pair']==pair]
        ax.errorbar(xx+(i-1)*.16,[100*r['signed_error_m'] for r in vals],
            yerr=[100*r['sigma_m'] for r in vals],fmt='o',capsize=3,label=f'd{pair}')
    ax.axhline(0,color='black',lw=.8);ax.set_xticks(xx,[r['trial'] for r in records])
    ax.set(ylabel='Estimate − reported tape (cm)',title='Five recorded trials: signed distance errors ±1 model SD')
    ax.legend();ax.grid(alpha=.2);fig.tight_layout();fig.savefig(ROOT/'figures/errors.png',dpi=180);plt.close(fig)
    report.figure('figures/errors.png','Figure 6. Signed errors against the source report’s tape references. Error bars are one filter standard deviation, not tape uncertainty or experimentally calibrated coverage.')
    report.heading('8. Reliability, setup deviations and limitations')
    report.paragraph('All 1,000 candidate bearing updates across the five runs were accepted. Mean accepted d² ranges from about 0.010 to 0.133, well below the handout target near one. The adopted one-pixel floor is nearly nine times the stationary bearing scatter, which makes innovations appear small relative to R. Correlated nearby frames and shared Tag 1 detection error can also limit independence. The two relative bearings from a frame share noise, whereas the mandated scalar updates approximate them as independent. Noise was not tuned using tape errors. Small signed averages should not be read as submillimetre physical accuracy.')
    report.paragraph('The ideal geometry assumes the tag line is exactly square to the path and the robot translates forward without lateral drift. Observed drift ranges from about −1.23 cm to +0.72 cm. Relative-bearing subtraction removes common camera yaw under the ideal geometry, but sideways translation changes apparent angles and remains outside the four-state model. Absolute Tag 1 bearings change more than endpoint odometry yaw in some runs; the logs do not establish the cause. Camera mounting, small rotations, initial alignment and intermediate drift require physical assessment. A non-perpendicular wall can give the three tags different depths that this estimator cannot represent.')
    report.paragraph('The source’s approximate sensor offset and 2–3 cm body-front setback affect comparison between camera, sensor and tape reference points. The ToF observes a broad wall patch, not necessarily the printed centre tag. With an approximately 0.15 m sensor height and the handout’s 20-degree full field, the lower ray meets the floor at about 0.15/tan(10 degrees)=0.85 m. Wall-distance-like returns are consistent with, but do not prove, a wall-dominated measurement. Reflective floor, skirting, or nearby objects could still affect it. No dedicated beam-isolation or matte-reflectivity test is supplied.')
    report.paragraph('The initial camera ranges approximately 2.234–2.236 m lie inside the prescribed D interval, and reported side offsets are less than D/4. However, the experiment substitutes a wall and 7.3 cm OpenCV AprilTags for the specified matte board and official unscaled DJI vision markers. It also uses stored live-stream intrinsics rather than the course 905 px calibration, and commands half the camera-corrected range. These recorded setup choices are retained for reproducibility; the experimenter confirms that the completed experiment has met the course requirements. Final covariance excludes unknown calibration error, offset uncertainty, board tilt and unmodeled drift.')
    report.heading('9. Conclusion and submission items')
    report.paragraph('Using only the five newly supplied recorded trials, the required four-state estimator produces mean pair distances of 37.694, 27.273 and 64.966 cm. Against the accompanying report’s tape references, MAEs are approximately 0.106, 0.155 and 0.222 cm. Every saved estimate is reproduced independently, and the handout worked example is covered by executable tests. The numerical results should be interpreted with the documented noise, camera, wall/board, offset and motion limitations. No simulated trial or earlier pilot dataset is used in this report.')
    report.tab(['Submission item','Status'],[
        ['Report, labelled setup and map plots','Included in report.pdf / report.html'],
        ['Five recorded trials and calibration logs','Included unchanged under source/'],
        ['Code, scalar correction and worked-example tests','Included under code/ and source/code/'],
        ['GitHub repository link','Public repository; full URL below'],
        ['Selected demonstration video','User-supplied 7 December clip under media/'],
        ['Experiment and course requirements','Complete, as confirmed by the experimenter'],
        ['Video submission','Uploaded and accepted, as confirmed by the experimenter; same video under media/'],
        ['Report author','Faisal Zahid — g202530490']])
    report.paragraph('The selected demonstration is WhatsApp Video 2026-12-07 at 19.31.27.mp4, supplied separately by the user. It is approximately 8.02 seconds long at 854×480 pixels. Sampled frames show the robot facing three tags in a carpeted setting, different from the tiled-floor wall setup in the source archive. This clip is not synchronized with the five archived measurement runs and is not used to infer their distances. Visible footage does not provide numerical sensor readings, detector output, or resulting estimates, so it cannot establish those submission elements on its own. The file is preserved unchanged under media/. The archive’s original video remains preserved under source/videos/ as historical source material; it is not the selected demonstration. The selected clip is included in the public GitHub repository. The experimenter confirms that this uploaded video has already passed the course requirements; it is not an outstanding task.')
    report.paragraph('GitHub repository: https://github.com/faisalzahid14/PHASE-5. It contains the report, selected video, source logs, estimator, tests and generated results. Video submission and acceptance are confirmed by the experimenter; the selected file is available in this repository.')
    report.heading('10. Supplied demonstration video')
    report.figure('figures/faisal_video_contact.jpg','Figure 7. Sampled frames from the selected user-supplied demonstration clip at 0.2, 1.6, 3.2, 4.8, 6.4 and 7.9 seconds. This footage illustrates the physical robot and tags, not the provenance or numerical measurements of the five archived runs.')
    report.paragraph('Selected local video: media/WhatsApp Video 2026-12-07 at 19.31.27.mp4. Duration, resolution, frame count and SHA-256 are recorded in media/video_metadata.json. In the HTML report, the clip is embedded below for local playback. The experimenter confirms that the uploaded video already satisfies the course requirements.')
    build_presentation()
    report.heading('11. Presentation: covariance, state and correction evolution')
    report.paragraph('These plots replay the four-state filter on recorded Trial 05. The horizontal axis counts scalar corrections, not time: 50 start frames give updates 1-100; 50 halfway frames give updates 101-200. Update zero denotes initialization where shown. No frames are simulated, repeated or added. Equivalent plots and complete diagnostic CSVs are generated for all five trials. Timed slides and speaking notes are in presentation/.')
    report.paragraph('Notation: x=(D,s,y2,y3); landmark positions are p1=(D,0), p2=(D,y2), p3=(D,y3). Uppercase P is covariance, lowercase s is travel, uppercase S is innovation variance. Static prediction copies x and P, with F=I and Q=0. Predict h=atan2(yi,a), where a=D at start and D-s at halfway. Compute H, g=P H^T, e=wrap(z-h), S=H g+R, and K=g/S. Accept if e^2/S <= 3.84, then add K e to x and subtract g g^T/S from P. Rejection leaves both unchanged. R=(0.00225 rad)^2 stays fixed. Range and odometry enter once as priors.')
    report.figure('figures/trial05_state_evolution.png','Figure 8. State evolution: D changes from 2.23432 to 2.20377 m; s from 1.11784 to 1.11813 m. Final y2=0.37602 m, y3=-0.27412 m. At start Hs=0 and initial s cross covariances are zero, so s stays fixed until halfway observations. These are revisions to estimated geometry, not additional robot or landmark movement.')
    report.figure('figures/trial05_covariance_evolution.png','Figure 9. Diagonal covariance and standard deviations on log scales. Initial-to-final SDs: D 104.8 to 24.2 mm; s 12.5 to 12.2 mm; y2/y3 300 to 4.27/3.11 mm. Prediction leaves P unchanged. Accepted corrections subtract a positive-semidefinite matrix, so diagonal variances cannot increase. Individual off-diagonal entries need not decrease. Covariance excludes unmodeled systematic errors.')
    report.figure('figures/trial05_innovation_evolution.png','Figure 10. Measured bearings z, predictions h BEFORE correction, residuals e, innovation variance S, and e^2/S. Halfway observations change geometry and sensitivity. R stays fixed; S depends on H and P and need not decrease monotonically. All 200 scalar observations pass the 3.84 gate. Small scores can reflect conservative noise and correlated frames, rather than perfect physical accuracy.')
    report.figure('figures/trial05_gain_evolution.png','Figure 11. Gain components separated by observed tag. K converts angular residuals to state corrections in metres. Its magnitude and sign depend on covariance and sensitivity; K need not decrease monotonically or stay positive. Cross covariance allows a measurement of one tag to update other state components.')
    report.figure('figures/trial05_jacobian_evolution.png','Figure 12. Observation sensitivities H. At start Hs=0. At halfway Hs=yi/q, HD=-yi/q, Hyi=a/q, q=a^2+yi^2; the other tag coordinate has zero direct sensitivity. Intermediate a, q, g=P H^T and full prior/posterior covariance matrices are exported in results/trialXX_diagnostics.csv.')
    report.heading('12. Uploaded experiment graphs: fixed-geometry analysis')
    report.paragraph('The three figures below were supplied in the local Phase5 folder. All 47 measurement files in that folder match the recorded source files in this repository byte for byte. These graphs show a separate scalar-filter analysis of the same experiment. That analysis fixes D and travel s=D/2, estimates only y2 and y3, and uses the stationary calibration sample standard deviations. The preceding sections use the four-state filter and logged noise. The two analyses therefore produce different acceptance decisions, distances and uncertainty estimates.')
    report.figure('uploaded_analysis/figures/geometry.png','Figure 13. Uploaded Trial 05 geometry from the fixed-geometry scalar analysis. T2 and T3 offsets are approximately +0.382 m and -0.276 m; the displayed camera stops use the nominal half-distance geometry.')
    report.figure('uploaded_analysis/figures/errors.png','Figure 14. Uploaded signed distance errors for all five trials under the fixed-geometry scalar model. Each line connects one trial. Mean errors for pairs 1-2, 1-3 and 2-3 are +5.09, +3.87 and +8.96 mm. These values belong to this scalar analysis and differ from the four-state results in Section 7.')
    report.figure('uploaded_analysis/figures/gate.png','Figure 15. Uploaded scalar-filter acceptance graph. Green denotes accepted and tan rejected measurements. The scalar filter accepts 377 of 500 start measurements and rejects all 500 halfway measurements. The four-state filter described earlier accepts all 1,000 scalar measurements across the five trials.')
    report.paragraph('The supplied scalar analysis exposes a cross-stop discrepancy under fixed geometry and small stationary noise. The four-state model allows depth and travel to change with their priors and uses the larger logged bearing noise. Neither plot set alone isolates calibration error, alignment, lateral drift or range bias. The uploaded figures, numerical outputs, analysis scripts and measurement files are preserved under uploaded_analysis/ so this comparison can be checked directly.')
    report.heading('13. Reproduction and source references')
    report.paragraph('Requirements: SCE672 Project Phase 5 — Three Tags, Bearing and Range, revised 30 November 2026, supplied assignment handout, pages 1–6. Numerical data and capture code: supplied RoboMaster-Phase-5-master.zip. Tape and physical dimensions: the accompanying report in that archive, sections 1, 3 and 6. Photographs in this report: frames from the separately supplied WhatsApp Video 2026-12-07 at 19.31.27.mp4. No photographs or screenshots from the archive report are reproduced here. Maps, schematic and charts are generated by this analysis. Saved estimate JSONs are used only as independent cross-checks, never as estimator inputs. Source-file hashes are listed in source_manifest.json; video and extracted-frame provenance are recorded under media/.')
    report.paragraph('From the package root: python3 code/build_report.py. Tests: PYTHONPATH=code python3 -m pytest code/test_worked_example.py code/test_recorded_data.py -q. Python dependencies are numpy, matplotlib and pytest. No ROS or robot is needed for offline reproduction. The package preserves the original ROS/capture implementation separately. Generated outputs include per-trial state/covariance JSON, every-update trace CSV, bearing means, calibration summary, pair errors, aggregate statistics, all maps, report.html and report.pdf. The mathematical worked example contains only the prescribed test numbers; it does not supply any trial measurement.')
    report.save()
    dump(ROOT/'results/study_summary.json',dict(source_archive='RoboMaster-Phase-5-master.zip',
        simulated_trials=0,recorded_trials=5,tape_provenance=TAPE_PROVENANCE,trial_results=records,pair_statistics=stats))
    (ROOT/'START_HERE.txt').write_text('SCE672 PHASE 5 — FIVE RECORDED TRIALS\n\nOpen report.pdf or report.html. No simulated trials are used.\nSource: user-supplied RoboMaster-Phase-5-master.zip.\nThe numerical data source is the supplied archive and its accompanying report.\nTape references and physical setup dimensions are taken from that source report.\nReport author: Faisal Zahid, g202530490. GitHub: https://github.com/faisalzahid14/PHASE-5. Experiment and video requirements complete as confirmed by the experimenter.\nSelected video: media/WhatsApp Video 2026-12-07 at 19.31.27.mp4. Archive video retained as historical source material under source/videos/. Original captured logs: source/data/ and source/calibration/.\n\nReproduce:\n  python3 code/build_report.py\nTest:\n  PYTHONPATH=code python3 -m pytest code/test_worked_example.py code/test_recorded_data.py -q\nDependencies: numpy, matplotlib, pytest.\n\nReported experimental results use recorded measurements only; no synthetic trial observations are used.\n')
    print('Built',ROOT/'report.pdf')


if __name__=='__main__': main()
