"""Plot the nominal side projections of the unchanged meshes, not motion."""
from pathlib import Path
import os
import numpy as np
from level_clearance import ROOT,OUT,SECTION,evaluate,models
os.environ.setdefault('XDG_CACHE_HOME',str(ROOT/'tmp/mpl_cache'))
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'tmp/mpl_cache'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Rectangle
from matplotlib.font_manager import FontProperties

font=FontProperties(fname='/System/Library/Fonts/Hiragino Sans GB.ttc')
navy='#102d44'
mid='#495f73'
teal='#007c72'
danger='#bd3e24'
rack='#b57a36'
blue='#377fba'
ink='#284d69'
muted='#718b9d'
def label(x,y,s,sz=12,color=navy,ha='left'):
    fig.text(x,y,s,fontproperties=font,size=sz,va='center',ha=ha,color=color)
def box(ax,x,y,w,h,color,**kw):
    ax.add_patch(Rectangle((x,y),w,h,facecolor=color,**kw))
def axes_for(y):
    ax=fig.add_axes([.035,y,.55,.22])
    ax.set_xlim(-185,135)
    ax.set_ylim(-43,139)
    ax.set_aspect('equal')
    ax.axis('off')
    return ax
def plot_case(ax,case,first):
    r=case['rack']
    d=r['depth']
    off=d-SECTION
    # Orthographic projection of unmodified CAD triangles, parallel to jaw travel.
    for n,c in [('flange_adapter',muted),('base',ink),('camera_bracket','#826598'),
                ('left_finger',muted),('right_finger',muted)]:
        tris=meshes[n][:,:,[2,1]]+[off,0]
        ax.add_collection(PolyCollection(tris,facecolors=c,edgecolors='none',antialiaseds=False,rasterized=True))
    body=off+origin[2]-size[2]/2
    box(ax,body,-size[1]/2,size[2],size[1],blue)
    ax.plot([body+size[2],0],[0,0],color=blue,lw=1.6,ls=':')
    if first:
        box(ax,body-60,-size[1]/2,size[2],size[1],'none',edgecolor=teal,lw=1.6,ls='--')
        ax.annotate('',xy=(body-50,-20),xytext=(body+10,-20),arrowprops=dict(arrowstyle='->',color=teal,lw=1.4))
        ax.text(body-43,-31,'60 mm',ha='center',va='center',color=teal,size=10)
    x=r['rail_start']
    box(ax,x,r['rail_bottom'],r['rail_thick'],r['rail_top']-r['rail_bottom'],rack)
    ax.plot([0,0],[-20,20],lw=2,color=navy)
    ax.plot([0,0],[20,130],lw=.7,ls='--',color='#aebfcc')
    box(ax, r['guide_front'] if not first else 7,r['seat']-(18 if first else 3),
        (r['guide_end']-r['guide_front']) if not first else 125,18 if first else 3,rack)
    box(ax,r['guide_front'],r['guide_top']-r['guide_thick'],r['guide_end']-r['guide_front'],
        r['guide_thick'],rack)
    box(ax,d-r['diameter']/2,r['seat'],r['diameter'],r['tube_top']-r['seat'],
        '#9ce2d7',edgecolor=teal,lw=1.1,alpha=.83)
    ax.plot([d,d],[r['tube_top'],130],lw=.7,ls='--',color=teal)
    ax.annotate('',xy=(0,122),xytext=(d,122),arrowprops=dict(arrowstyle='<->',color=navy,lw=1.1))
    ax.text(d/2,129,f"{d:g} mm",size=10.5,ha='center',color=navy)
    if first:
        ax.scatter([3],[25],s=110,facecolors='none',edgecolors=danger,lw=2,zorder=8)
        ax.plot([0,body+size[2]],[0,0],color=danger,ls=':',lw=1.8)
    else:
        h=r['guide_top']
        f=case['finger_lowest_swept']
        color=danger if f<h else teal
        ax.plot([d+12,95],[f,f],ls=':',lw=1,color=mid)
        ax.plot([r['guide_end'],95],[h,h],ls=':',lw=1,color=mid)
        ax.plot([92,92],[h,f],color=color,lw=2)
        ax.text(96,(h+f)/2,f'{f-h:+.2f}',va='center',ha='left',size=10,color=color)
if __name__=='__main__':
    result=evaluate()
    origin,size,_,meshes=models()
    OUT.mkdir(exist_ok=True,parents=True)
    fig=plt.figure(figsize=(13,12),facecolor='white')
    label(.05,.959,'ATOM    /    TOOLING REVIEW                                      2026.12.14',11,teal)
    label(.05,.914,'水平直进时，三种架体的干涉位置',24)
    label(.05,.872,'夹爪水平   /   相机对准正面 Tag   /   从法兰量到候选夹持截面 210 mm   /   单位 mm',12,mid)
    for i,(s,c) in enumerate([('夹爪基座',ink),('手指',muted),('V3 支架','#826598'),('相机',blue),('架体',rack),('容器',teal)]):
        x=.05+i*.144
        fig.add_artist(Rectangle((x,.828),.012,.013,transform=fig.transFigure,facecolor=c))
        label(x+.02,.834,s,11,mid)
    rows=[
        ('gazebo4','01   原 Gazebo 四槽架','相机后移仍有干涉',danger,
         ['机身前缘越过 Tag 平面 51.55 mm。','虚线为仅后移机身 60 mm 的对照。','原支架和基座仍会经过前挡板。']),
        ('small','02   五孔小架   /   15 × 50 mm','优先验证中间三个位置',teal,
         ['现支架下，机身离前板 8.95 mm。','指底高于导向板 3.95 mm。','两端另有侧板干涉，先用 ID 1、2、3。']),
        ('large','03   五孔大架   /   25 × 75 mm','手指进入导向板高度范围',danger,
         ['相机前方同样留有 8.95 mm。','指底低于导向板顶面 11.05 mm。','沿进给方向后移相机无法改变高度。'])]
    for i,(key,title,verdict,col,lines) in enumerate(rows):
        y=.58-i*.233
        fig.add_artist(plt.Line2D([.05,.95],[y+.225]*2,color='#d9e2e9',lw=1,transform=fig.transFigure))
        plot_case(axes_for(y),result['cases'][key],i==0)
        label(.606,y+.183,title,13,mid)
        label(.606,y+.14,verdict,16,col)
        for j,s in enumerate(lines):label(.606,y+.101-j*.03,s,11.4,navy)
    label(.05,.077,'侧向投影用于比较尺寸。重叠处需核对横向位置，导向板按连续投影绘制。',11,mid)
    label(.05,.049,'依据 156d28b 与 7877811 的名义几何。实测 0 次，未含线缆、公差和实际光心偏移。',11,mid)
    fig.savefig(OUT/'level_review.png',dpi=150)
