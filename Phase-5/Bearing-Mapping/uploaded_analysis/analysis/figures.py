"""Build the three figures from the measured inputs and scalar-filter outputs."""
from reduce import ROOT, DATA, OUT
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

def build():
    dst = ROOT / 'figures'
    dst.mkdir(exist_ok=True)
    plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                         'axes.labelcolor':'#233950','text.color':'#233950'})
    teal,blue,gold = '#11766e','#39658d','#bb6435'
    m = pd.read_csv(OUT/'motion.csv').iloc[-1]
    table = pd.read_csv(OUT/'distances.csv')
    trace = pd.read_csv(OUT/'updates.csv')
    final = trace[trace.trial==5].groupby('tag').tail(1)
    fig,ax=plt.subplots(figsize=(7.8,3.5),layout='constrained')
    ax.axvline(m.D,color='#718293',lw=3)
    for tag,y in [(1,0),*zip(final.tag,final.y)]:
        for x,c in [(0,blue),(m.target,teal)]:
            ax.plot([x,m.D],[0,y],color=c,lw=1.3,alpha=.7)
        ax.scatter(m.D,y,color=gold,s=48,zorder=4)
        ax.text(m.D+.05,y,f'T{tag}   {y:+.3f} m',va='center',fontsize=9)
    for x,c,name in [(0,blue,'Start'),(m.target,teal,'Halfway')]:
        ax.scatter(x,0,s=45,color=c,zorder=4)
        ax.text(x,-.12,name,ha='center',weight='bold')
    ax.set(xlabel='Forward distance x (m)',ylabel='Left offset y (m)',ylim=(-.46,.5),xlim=(-.17,2.83),aspect='equal')
    ax.grid(axis='y',alpha=.15)
    fig.savefig(dst/'geometry.png',dpi=220);plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(8,3.6),layout='constrained',sharey=True)
    for ax,stop,title in zip(axes,['start','halfway'],['Start','Halfway']):
        part=trace[trace.stop==stop]
        arr=part.pivot(index=['trial','tag'],columns='frame',values='accepted')
        ax.imshow(arr,aspect='auto',interpolation='nearest',cmap=ListedColormap(['#e8c6a9',teal]),vmin=0,vmax=1,extent=(.5,50.5,9.5,-.5))
        ax.set(yticks=range(10),yticklabels=[f'{i:02d} · T{t}' for i,t in arr.index],xlabel='Frame within stop',title=title,xticks=[1,10,20,30,40,50])
        for y in [1.5,3.5,5.5,7.5]:ax.axhline(y,color='white',lw=1.5)
    axes[0].set_ylabel('Trial · side tag')
    fig.savefig(dst/'gate.png',dpi=220);plt.close(fig)
    fig,ax=plt.subplots(figsize=(7.8,2.9),layout='constrained')
    for trial,g in table.groupby('trial'):
        ax.plot(g.error_mm,[0,1,2],alpha=.34,lw=1,color=blue)
        ax.scatter(g.error_mm,[0,1,2],s=30,color=teal)
    ax.axvline(0,color='#37434b',ls='--')
    ax.set(yticks=[0,1,2],yticklabels=['T1–T2','T1–T3','T2–T3'],ylim=(2.5,-.5),xlim=(-.5,11),xlabel='Estimated separation minus tape (mm)')
    ax.grid(axis='x',alpha=.17)
    fig.savefig(dst/'errors.png',dpi=220);plt.close(fig)

if __name__=='__main__':
    build()
