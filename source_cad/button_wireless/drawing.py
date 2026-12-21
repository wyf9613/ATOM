"""Render the exported geometry as an assembly and section sheet."""
from build import OUT,display,print_parts,cq
import numpy as np
import ctypes as ct
from PIL import Image,ImageDraw,ImageFont
from pathlib import Path
import os

font=os.getenv('ATOM_CJK_FONT','/System/Library/Fonts/Hiragino Sans GB.ttc')
navy='#122f43'
green='#007e70'
muted='#476375'
white='#f6f9fb'


def render(parts,cam,center,width,height,span):
    lib=ct.CDLL(str(OUT.parents[1]/'tmp/button_ble/raster.so'))
    lib.paint.argtypes=[ct.c_void_p]*3+[ct.c_int]*3+[ct.c_void_p]
    lib.paint.restype=None
    view=np.subtract(cam,center,dtype=float)
    view/=np.linalg.norm(view)
    right=np.cross([0,0,1],view)
    right/=np.linalg.norm(right)
    proj=np.array([right,np.cross(right,view),view]).T*(2*width/span)
    rgb=np.empty((height*2,width*2,3),dtype='uint8')
    rgb[:]=[246,249,251]
    depth=np.full(rgb.shape[:2],-1e6,dtype='float32')
    for shape,color in parts:
        vv,tt=shape.tessellate(.08,.14)
        v=np.array([a.toTuple() for a in vv])
        pts=(v-center)@proj+[width,height,0]
        verts=np.ascontiguousarray(pts[np.asarray(tt)],dtype='float32')
        col=np.asarray(color,dtype='float32')
        lib.paint(rgb.ctypes.data,depth.ctypes.data,verts.ctypes.data,len(tt),
                  width*2,height*2,col.ctypes.data)
    return Image.fromarray(rgb).resize((width,height),Image.Resampling.LANCZOS)


def write(draw,x,y,copy,size,color=navy,anchor='lm',bold=False):
    f=ImageFont.truetype(font,size,index=1 if bold else 0)
    draw.text((x,y),copy,font=f,anchor=anchor,fill=color)


def sheet():
    img=Image.new('RGB',(1680,1310),white)
    draw=ImageDraw.Draw(img)
    parts=display(print_parts(),8)
    img.paste(render(parts.values(),(-10,-165,112),(47,0,5),1680,470,207),(0,170))
    section=[]
    cutter=cq.Solid.makeBox(230,40,80,(-50,-40,-30))
    for name,(s,c) in parts.items():
        if name in ('body','cover','tail'): s=s.cut(cutter)
        if name.startswith(('post','switch_pin','hood_pin')): continue
        section.append((s,c))
    img.paste(render(section,(47.5,-200,5),(47.5,0,5),1680,380,192),(0,740))
    draw.rectangle((0,0,1680,118),fill=navy)
    write(draw,55,59,'ATOM    /    W1     无线按压笔',47,'white',bold=True)
    write(draw,1620,60,'试配设计     ·     2026.12.14',26,'#bcebe4','rm')
    write(draw,60,148,'01    整机    /    Ø8 mm 一体压杆',30,green,bold=True)
    write(draw,1620,148,'全长 173 mm     ·     夹持面间距 22 mm',25,muted,'rm')
    draw.line((60,630,1620,630),fill='#bfd3dc',width=2)
    write(draw,60,662,'02    纵向剖视    /    卸载位置',30,green,bold=True)
    write(draw,1620,662,'微动开关杠杆按名义动作位置示意',23,muted,'rm')
    def leader(x,z,tx,ty,label):
        u=840+(x-47.5)*8.75
        v=930-(z-5)*8.75
        end=ty+(23 if ty<930 else -23)
        draw.line([(u,v),(tx,(v+end)*.5),(tx,end)],fill=muted,width=2)
        draw.ellipse((u-6,v-6,u+6,v+6),fill=green,outline='white',width=2)
        write(draw,tx,ty,label,25,navy,'mm',True)
    leader(-33,2,162,723,'一体压杆')
    leader(27,13,596,723,'D2F-01FL 微动开关')
    leader(62,13,968,723,'三线通道')
    leader(98,2,1330,723,'电池插头')
    leader(21,6.5,488,1127,'触发斜面')
    leader(36,-3,763,1127,'回位压簧')
    leader(77,-3,1050,1127,'后塞穿栓')
    leader(98,-6,1280,1127,'CR2032')
    leader(121,-7.5,1510,1127,'JDY-23')
    draw.rectangle((0,1194,1680,1310),fill='#e0efef')
    write(draw,60,1231,'压杆回缩 → 杠杆切换触点 → 蓝牙模块上报 → 电脑复核触点状态',27,green,bold=True)
    write(draw,60,1273,'电子件按外形占位。线束、螺母、垫圈和固定胶带未画出。实际触发力与通信延迟待测。',22,muted)
    img.save(OUT/'W1_overview.png')



def wiring():
    page=Image.new('RGB',(1680,1120),white)
    d=ImageDraw.Draw(page)
    d.rectangle((0,0,1680,120),fill=navy)
    write(d,54,59,'ATOM    /    W1     接线与信号',46,'white',bold=True)
    write(d,1620,60,'JDY-23  V2.1     ·     3 V 试验电路',26,'#bcebe4','rm')
    def line(pts,color,width=5):
        d.line(pts,fill=color,width=width,joint='curve')
    def card(x,y,x2,y2,title):
        d.rounded_rectangle((x,y,x2,y2),radius=18,outline='#a5bcc6',fill='white',width=3)
        write(d,(x+x2)//2,y+50,title,30,navy,'mm',True)
    red='#bd4729'
    blue='#2566b4'
    card(55,192,382,328,'CR2032   电池')
    write(d,217,284,'PH2.0  /  2P',24,muted,'mm')
    card(55,432,382,778,'D2F-01FL')
    card(1100,192,1615,778,'JDY-23    BLE')
    write(d,1358,701,'针脚按编号识别',22,muted,'mm')
    write(d,1358,738,'图中排列不代表焊盘位置',22,muted,'mm')
    for y,t,n,c in [(558,'NC','21     EINT1',green),(638,'NO','16     EINT2',blue)]:
        write(d,340,y,t,26,c,'rm',True)
        line([(382,y),(1100,y)],c)
        write(d,1142,y,n,26,c,bold=True)
    write(d,340,716,'COM',26,navy,'rm',True)
    write(d,354,246,'+',24,red)
    line([(350,302),(367,302)],navy,4)
    line([(382,246),(1100,246)],red)
    write(d,1142,300,'1       VCC',26,red,bold=True)
    line([(1100,246),(1115,246),(1115,300),(1130,300)],red)
    line([(382,302),(465,302),(465,836),(1045,836),(1045,374),(1100,374)],navy)
    write(d,1142,374,'24     GND',26,navy,bold=True)
    line([(382,716),(465,716)],navy)
    d.ellipse((456,707,474,725),fill=navy)
    for x,y in [(600,558),(786,638)]:
        line([(x,246),(x,356)],red)
        d.rectangle((x-13,356,x+13,442),fill='white',outline=navy,width=4)
        write(d,x+24,400,'47 kΩ',23,navy)
        line([(x,442),(x,y)],green if y==558 else blue)
        for h,c in [(246,red),(y,green if y==558 else blue)]:
            d.ellipse((x-9,h-9,x+9,h+9),fill=c)
    for x,y0,y1,label in [(987,325,340,'100 nF')]:
        line([(x,246),(x,y0)],red)
        line([(x-21,y0),(x+21,y0)],navy)
        line([(x-21,y1),(x+21,y1)],navy)
        line([(x,y1),(x,374),(1045,374)],navy)
        write(d,x-33,332,label,22,muted,'rm')
        d.ellipse((x-8,238,x+8,254),fill=red)
    write(d,690,791,'●  实心点相连，交叉无点不接',22,muted,'mm')
    d.line((54,882,1624,882),fill='#b4c8d2',width=2)
    write(d,56,934,'释放    NC 低  /  NO 高',28,green,bold=True)
    write(d,568,934,'触发    NC 高  /  NO 低',28,blue,bold=True)
    write(d,1100,934,'同高或同低    记录故障',28,red,bold=True)
    write(d,56,1000,'先核实插头极性和三个触点。断电接线。直接用电池供电，不接 USB、5 V 或充电器。',25,navy)
    write(d,56,1053,'47 kΩ 为试验上拉。低电流触点可靠性、引脚电平和发射时电压波动均需实测。',24,muted)
    page.save(OUT/'W1_wiring.png')


if __name__=='__main__':
    wiring()
    sheet()
