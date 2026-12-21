"""Plot wrist-image residuals and signed FK pitch using simulation time."""
import os,sys,json
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLCONFIGDIR',str(Path('tmp/mpl_cache').resolve()))
os.environ.setdefault('XDG_CACHE_HOME',str(Path('tmp/mpl_cache').resolve()))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

font=FontProperties(fname='/System/Library/Fonts/Hiragino Sans GB.ttc')
navy='#102b41'
gray='#506579'
teal='#007b72'
red='#b74725'
out=Path(sys.argv[1])
fig,axes=plt.subplots(2,2,figsize=(13,6.5))
fig.subplots_adjust(top=.757,left=.08,right=.97,bottom=.175,wspace=.17,hspace=.32)
def label(x,y,s,sz=12,col=navy):
    fig.text(x,y,s,size=sz,color=col,fontproperties=font)
label(.055,.927,'原四槽架  /  G1       水平姿态与 Tag 居中误差',19)
label(.055,.868,'竖线表示第二段重新锁定 Tag 1。横轴与各轮录像对齐。未完成的试验只显示实际记录。',12,gray)
assert len(sys.argv)==4
for col,arg in enumerate(sys.argv[2:]):
    root=Path(arg)
    report=json.loads((root/'audit.json').read_text())
    raw=np.loadtxt(root/'horizontal.csv',skiprows=1,delimiter=',')
    images=json.loads((root/'pixels.json').read_text())
    meta=json.loads((root/'video.json').read_text())
    t0=meta['first_ns']
    end=(meta['last_ns']-t0)/1e9
    mark=None
    if report.get('segments'):
        mark=(report['segments']['perpendicular']['lock_ns']-t0)/1e9
        status=f'第二段锁定于 {mark:.1f} s'
    else:
        status='对准超时' if report['failure']=='alignment: execution timed out' else '未取得完整报告'
    label([.08,.56][col],.795,f"{root.name}     {status}",12)
    time=(raw[:,0]-t0)/1e9
    for ax in axes[:,col]:
        ax.spines[:].set_visible(False)
        ax.grid(axis='y',color='#d0dfe7',lw=.7)
        ax.set_axisbelow(True)
        ax.set_xlim(0,end)
        if mark is not None:
            ax.axvspan(mark,end,color='#edf5f6',zorder=-5)
            ax.axvline(mark,color=gray,ls='--',lw=1)
        ax.tick_params(axis='both',length=0,colors=gray,pad=6,labelsize=10)
    a,b=axes[:,col]
    a.plot(time,raw[:,-1],lw=1.8,color=teal)
    a.set_ylim(min(-5.1,raw[:,-1].min()-.2),max(1.1,raw[:,-1].max()+.2))
    a.axhline(0,color=gray,lw=.9)
    a.set_xticklabels([])
    rows=[((int(k)-t0)/1e9,p['radial_px']) for k,p in images.items()
          if t0<=int(k)<=meta['last_ns'] and 'radial_px' in p]
    b.set_ylim(0,max(65,max(v for _,v in rows)+3))
    b.scatter(*zip(*rows),s=4,color=red)
    b.set_xlabel('录像时间 (s)',fontproperties=font,color=gray)
for row in axes:
    bounds=[ax.get_ylim() for ax in row]
    for ax in row:
        ax.set_ylim(min(lo for lo,_ in bounds),max(hi for _,hi in bounds))
axes[0,0].set_ylabel('伸出轴俯仰角 (°)',fontproperties=font,color=teal)
axes[1,0].set_ylabel('距画面中心 (px)',fontproperties=font,color=red)
label(.055,.038,'Gazebo 关节反馈与腕部 RGB 离线复测   /   0° 表示水平，负值向下   /   两次独立初始化，未夹取',10,gray)
fig.savefig(out,dpi=145)
