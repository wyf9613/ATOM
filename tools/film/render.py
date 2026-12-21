from functools import lru_cache
import ctypes as ct,sys,re
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
import imageio_ffmpeg as ff
root=Path(sys.argv[1])
paint=ct.CDLL('tmp/film/raster.dylib').paint
paint.argtypes=[ct.c_void_p]*3+[ct.c_int]*2
paint.restype=None
params=np.array(re.findall(r': ([-.0-9]+)',(root/'uf850_default_kinematics.yaml').read_text()),float).reshape(6,6)
def rot(i,t):
    a=np.eye(3)
    j,k=(i+1)%3,(i+2)%3
    a[j,j]=a[k,k]=np.cos(t)
    a[k,j],a[j,k]=np.sin(t),-np.sin(t)
    return a
def fk(q):
    R=np.eye(3)
    o=np.zeros(3)
    yield R,o
    for (x,y,z,r,p,h),angle in zip(params,q):
        o=o+R@[x,y,z]
        R=R@rot(2,h)@rot(1,p)@rot(0,r)@rot(2,angle)
        yield R,o
meshes=[]
for i in ['_base',1,2,3,4,5,6]:
    data=np.fromfile(root/f'visual/link{i}.stl',dtype='(12,)f4,u2',offset=84)
    meshes.append(data['f0'][:,3:].reshape(-1,3).copy())
raw=np.loadtxt(root/'joints.csv',delimiter=',')
assert np.all(np.diff(raw[:,0])>=0)
raw=raw[np.r_[np.diff(raw[:,0])>0,True]]
moving=np.where(abs(np.diff(raw[:,1]))>0.00001)[0]
start=max(raw[0,0],raw[moving[0],0]-.6)
stop=min(raw[-1,0],raw[moving[-1]+1,0]+.6)
ts=np.arange(start,stop,1/24)
qs=np.stack([np.interp(ts,raw[:,0],c) for c in raw.T[1:]],axis=1)
print(len(raw),len(ts),start,stop,qs[-1],flush=True)
cam=rot(0,.34)@rot(2,-.18)
# camera on the negative Y side, looking down
cam=np.stack([cam[0],-cam[2],-cam[1]])*620
center=np.array([355,632,0])
def proj(v):
    return tuple((center+cam@v)[:2])
bg=Image.new('RGB',(1280,720),'#0d1929')
d=ImageDraw.Draw(bg)
for v in np.arange(-1.6,1.61,.1):
    for i in range(2):
        d.line([proj([v,u,0] if i else [u,v,0]) for u in (-2,2)],'#1a3146')
d.rounded_rectangle((908,42,1240,675),22,'#13263b')
cyan='#5ce6d3'
font_for=lru_cache(None)(ImageFont.truetype)
def label(d,x,y,s,size,col='white'):
    d.text((x,y),s,font=font_for('/System/Library/Fonts/Supplemental/Arial Bold.ttf',size),fill=col)
label(d,44,35,'ATOM   /   UF850',30)
label(d,45,78,'GAZEBO    +    MOVEIT      /      JOINT STATE REPLAY',15,cyan)
label(d,943,79,'ARM ONLY',27)
label(d,944,126,'JOINT ANGLES    /    DEG',16,cyan)
path=[]
writer=ff.write_frames(sys.argv[2],(1280,720),fps=24,codec='libx264',output_params=['-movflags','+faststart','-threads','3'])
writer.send(None)
for n,q in enumerate(qs):
    img=bg.copy()
    d=ImageDraw.Draw(img)
    transforms=list(fk(q))
    path.append(proj(transforms[-1][1]))
    if n:d.line(path,cyan,4)
    for j,a in enumerate(np.degrees(q)):
        y=185+j*62
        label(d,944,y,'J%d'%(j+1),20,'#99bad3')
        label(d,1120,y,f'{a:+05.1f}°',21)
        d.line((945,y+34,1200,y+34),'#355269',4)
        d.line((1072,y+34,1072+2.7*a,y+34),cyan,5)
    label(d,944,585,f'SIM   +{ts[n]-start:05.2f} s',25)
    label(d,944,626,'1x    /    OFFLINE RENDER',15,'#99bad3')
    d.line((45,677,858,677),'#355269',5)
    d.line((45,677,45+813*n/(len(ts)-1),677),cyan,5)
    rgb=np.array(img).copy()
    depth=np.full((720,1280),-1e5,'f')
    for j,((R,o),mesh) in enumerate(zip(transforms,meshes)):
        pts=np.ascontiguousarray(mesh@(cam@R).T+(cam@o+center),dtype='f')
        paint(rgb.ctypes.data,depth.ctypes.data,pts.ctypes.data,len(pts)//3,int(j in (0,4,6)))
    writer.send(rgb.tobytes())
    if n==np.argmax(qs[:,0]):Image.fromarray(rgb).resize((640,360)).save(root/'peak.png')
writer.close()
