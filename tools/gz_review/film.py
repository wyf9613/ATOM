"""Join three captured views by simulation timestamp. Never invent a missing frame."""
import sys,json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
import imageio_ffmpeg as ff

root,dst=map(Path,sys.argv[1:])
if dst.exists():raise FileExistsError(dst)
audit=json.loads((root/'audit.json').read_text())
pixels=json.loads((root/'pixels.json').read_text())
optical_path=root/'optical.json'
projections=json.loads(optical_path.read_text())['frames'] if optical_path.exists() else {}
views=['global','detail','wrist']
stamps=set.intersection(*({int(p.stem) for p in (root/'native'/k).glob('*.jpg')} for k in views))
segments=audit.get('segments',{})
fixes={s['lock_ns']:k for k,s in segments.items()}
lo=min(fixes,default=audit.get('pre_ns',min(stamps)))
hi=max(stamps)
ns=sorted(t for t in stamps if lo<=t<=hi)
if not ns or ns[0]!=lo or any(b-a!=100000000 for a,b in zip(ns,ns[1:])):
    raise ValueError('native camera gap, review before encoding')
if not set(fixes).issubset(ns):raise ValueError('missing control image')
phases={'alignment':'第一段    对准目标','perpendicular':'第二段    沿架面法线接近'}
fonts={size:ImageFont.truetype('/System/Library/Fonts/Hiragino Sans GB.ttc',size)
       for size in (13,14,15,16,17,18,19,20,21,23,24)}
cyan='#62e5cc'
white='#f1f6fb'
blue='#a6c0d2'
orange='#ffbf6b'
def render(t):
    canvas=Image.new('RGB',(1280,720),'#0d1928')
    draw=ImageDraw.Draw(canvas)
    def label(x,y,s,sz=17,color=white):
        draw.text((x,y),s,fill=color,font=fonts[sz],anchor='lm')
    def pic(k,x,y,w,h):
        with Image.open(root/'native'/k/f'{t}.jpg') as im:
            assert im.size in {'global':[(800,600),(512,384)],'detail':[(480,360),(320,240)],'wrist':[(640,480)]}[k]
            canvas.paste(im.resize((w,h),Image.Resampling.LANCZOS),(x,y))
    pic('global',16,61,800,600)
    pic('detail',836,37,428,321)
    pic('wrist',836,391,428,321)
    label(18,30,'ATOM   /   G1',23,cyan)
    label(210,30,'Gazebo    四槽架    ·    第 2 位（ID 1）',18)
    label(650,30,f'仿真  {t/1e9:05.1f} s',18,blue)
    label(839,18,'02     固定特写',16,cyan)
    label(1132,18,'仅用于录像',15,blue)
    label(839,374,'03     腕部 RGB',16,cyan)
    label(1080,374,'原图方向  /  离线标注',15,blue)
    draw.rectangle((28,74,384,113),fill='#152638')
    phase=max((u for u in fixes if u<=t),default=None)
    phase_name=fixes.get(phase,'')
    label(40,94,'01    全局    /    '+phases.get(phase_name,'接近试验'),17,white)
    if projections:
        draw.rectangle((493,74,802,113),fill='#152638')
        sample=projections.get(str(t))
        if sample:
            label(506,94,f"俯仰  {sample['elevation_deg']:+.2f}°    竖向偏差  {sample['observed_px'][1]:+.1f} px",16,orange)
        else:
            label(506,94,'本帧无同步测量',16,blue)
    info=pixels[str(t)]
    if 'uv' in info:
        points=[(836+x*428/640,391+y*321/480) for x,y in info['uv']]
        draw.line(points+[points[0]],fill='#03d4aa',width=3)
    draw.line((1041,551,1057,551),fill='#fa7126',width=2)
    draw.line((1049,543,1049,559),fill='#fa7126',width=2)
    label(20,690,'目标帧' if phase else '无完整阶段报告',17,blue)
    if phase:
        label(100,690,f'{phase/1e9:.1f} s',19,cyan)
        label(202,690,'本段目标已固定',16,blue)
    if 'uv' in info:label(381,690,f"Tag 中心偏差  {info['radial_px']:.1f} px",16)
    else:label(381,690,'离线图像未检出目标',15,orange)
    label(645,690,'接近测试 · 未夹取',16,orange)
    if t>=hi-700000000:
        draw.rectangle((29,597,551,645),fill='#13283a')
        if phase_name=='perpendicular' and audit['task_state']=='SUCCEEDED':
            seg=segments[phase_name]
            label(45,621,f"本次终点    前端距架面 {seg['distance_mm']:.1f} mm     俯仰 {seg['pitch_deg']:+.2f}°",18)
        elif audit.get('failure')=='alignment: execution timed out':
            label(45,621,'对准阶段超时    /    未进入第二段',18,orange)
        else:label(45,621,'本次接近未通过，见执行日志',18,orange)
    draw.rectangle((16,661,16+int(799*(t-lo)/max(hi-lo,1)),663),fill=cyan)
    return canvas

writer=ff.write_frames(str(dst),(1280,720),fps=10,codec='libx264',pix_fmt_out='yuv420p',
                       output_params=['-movflags','+faststart','-threads','3','-crf','17'])
writer.send(None)
try:
    for t in ns:
        canvas=render(t)
        if t in fixes or t==hi:canvas.save(root/f'view_{t}.jpg',quality=94)
        writer.send(canvas.tobytes())
finally:writer.close()
reader=ff.read_frames(str(dst))
meta=next(reader)
assert meta['codec']=='h264' and meta['size']==(1280,720) and meta['fps']==10
thumb=[]
for i,data in enumerate(reader):
    if i%5==0:
        a=np.frombuffer(data,np.uint8).reshape(720,1280,3)
        thumb.append([v.astype(float) for v in (a[128:587:6,32:810:6],a[47:351:6,840:1258:6],a[402:708:6,844:1257:6])])
assert i+1==len(ns)
motion=[float(np.std(p,axis=0).mean()) for p in zip(*thumb)]
assert min(motion)>1,motion
summary=dict(video=dst.name,frames=len(ns),first_ns=lo,last_ns=hi,max_camera_skew_ns=0,
             decoded=i+1,view_std=motion,**meta)
(root/'video.json').write_text(json.dumps(summary,indent=2))
print(summary)
