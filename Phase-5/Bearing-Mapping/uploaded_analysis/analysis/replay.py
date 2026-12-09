"""Render the recorded Trial 05 drive and the two stationary bearing sequences."""
from reduce import ROOT,DATA,OUT
import pandas as pd
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter

def render():
    folder = DATA/'trial05'
    motion = pd.read_csv(folder/'motion.csv').sort_values('elapsed_s')
    run = pd.read_csv(OUT/'motion.csv').iloc[4]
    samples = {stop:pd.read_csv(folder/f'{stop}_bearings.csv') for stop in ['start','halfway']}
    fig, ax = plt.subplots(figsize=(9,5),layout='constrained')
    with FFMpegWriter(fps=10,codec='libx264',extra_args=['-pix_fmt','yuv420p']).saving(fig,str(ROOT/'Trial05_replay.mp4'),110) as writer:
        for i in range(304):
            ax.clear()
            fig.suptitle('Three-tag mapping   /   Trial 05 telemetry replay',weight='bold',fontsize=16)
            if 50 <= i < 254:
                t = (i-50)/10
                g = motion[motion.elapsed_s <= t]
                ax.plot(g.elapsed_s,g.forward_odom_m,color='#11766e',lw=3)
                ax.axhline(run.target,ls='--',color='#bb6435',label=f'Half-distance target   {run.target:.4f} m')
                ax.set(xlim=(0,21),ylim=(-.05,1.25),xlabel='Recorded drive time (s)',ylabel='Forward odometry (m)',title=f'Straight drive   ·   {t:.1f} s')
                ax.legend(loc='lower right')
            else:
                stop='start' if i<50 else 'halfway'
                frame=i+1 if i<50 else i-253
                g=samples[stop].iloc[:frame]
                for tag,col in [(2,'#11766e'),(3,'#39658d')]:
                    ax.plot(np.arange(1,len(g)+1),np.degrees(g[f'z{tag}_rad']),'.-',color=col,label=f'Tag {tag}')
                ax.axhline(0,color='#afbdc3',lw=1)
                ax.set(xlim=(0,51),ylim=(-22,22),xlabel='Recorded frame (displayed at 10 frames/s)',ylabel='Relative bearing (degrees)',title=f'{stop.capitalize()} capture   ·   frame {frame:02} of 50')
                ax.legend(loc='center right')
            ax.grid(alpha=.16)
            writer.grab_frame()
    plt.close(fig)
if __name__=='__main__':
    render()
