"""Synchronized replay of one physics trial. No visual camera contributes to control."""
import sys,json,csv
from pathlib import Path
import mujoco as mj
import cv2
import numpy as np

cv2.setNumThreads(1)
root=Path(sys.argv[1])
report=json.loads((root/'report.json').read_text())
pickup=report.get("pickup",1)
drop=report.get("drop",2)
frames=np.load(root/'frames.npy')
trace=list(csv.DictReader((root/'trace.csv').open()))
# Fixed reverse angle shows both pads. Used only during replay.
if report.get("approach") or report.get("tool")=="v2":
    from scene import look
    import xml.etree.ElementTree as ET
    xml=ET.parse(root/'scene.xml')
    close=xml.find(".//camera[@name='close']")
    close.attrib.update(ET.fromstring(look('close',[1.035,-.605,.38],[.728,-.46,.231],35)).attrib)
    if report.get('tool')=='v2':
        close.attrib.update(ET.fromstring(look('close',[1.095,-.628,.397],[.685,-.46,.255],42)).attrib)
    m=mj.MjModel.from_xml_string(ET.tostring(xml.getroot(),encoding='unicode'))
else:
    m=mj.MjModel.from_xml_path(str(root/'scene.xml'))
d=mj.MjData(m)
rack=np.load(root/'rack.npy') if (root/'rack.npy').exists() else None
vision=report.get('vision',[])
fast='--fast' in sys.argv
if fast:
    m.vis.quality.offsamples=1
r=mj.Renderer(m,480,640) if fast else mj.Renderer(m,600,800)
cyan=(216,218,63)
white=(240,242,240)
def text(x,y,s,size=.55,color=white):
    cv2.putText(canvas,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,color,1,cv2.LINE_AA)
def view(name,w,h):
    r.update_scene(d,camera=name)
    if fast:
        r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
    rgb=r.render()
    return cv2.resize(rgb[:,:,::-1],(w,h),interpolation=cv2.INTER_AREA)
sample='--sample' in sys.argv
for i in (([0,120,161,248,290] if len(frames)>290 else [0,len(frames)-1]) if sample else range(len(frames))):
    row=trace[i*40]
    d.qpos[:]=frames[i]
    if rack is not None:d.mocap_pos[0]=rack[i]
    if report['case'] in ('occluded','late_hidden') and row['phase'] in ((f'Find Tag {drop}',) if report['case']=='occluded' else (f'Check Tag {drop}',)):
        for g in range(m.ngeom):
            if m.geom(g).name.startswith(f'tag_{drop}_'):m.geom_rgba[g,3]=0
    mj.mj_forward(m,d)
    canvas=np.full((720,1280,3),[32,23,14],np.uint8)
    canvas[64:664,12:812]=view('parked' if report.get('parked') else 'global',800,600)
    canvas[47:374,830:1266]=view('close',436,327)
    canvas[403:715,840:1256]=view('wrist',416,312)
    text(16,36,f'ATOM V2   /   PARKED    {pickup} to {drop}' if report.get('parked') else f'ATOM  /  UF850    SLOT {pickup} to {drop}',.73)
    text(491,36,'CONTACT SIM  /  MuJoCo',.58,cyan)
    text(830,31,'02    RACK    /    FIXED',.53,cyan)
    t=float(row['t_s'])
    # The actual detector frame is held for one second. Never track stale boxes on live views.
    level=report.get('mode')=='horizontal_tag'
    match=next((a for a in reversed(vision) if 0<=t+.00001-a['stamp_s']<1.0),None)
    if level and row['phase']=='Approach':
        # Live replay shows the tag getting clipped. No stored image here.
        match=None
        cv2.drawMarker(canvas,(1048,559),(62,212,255),cv2.MARKER_CROSS,18,1)
        text(26,127,'LEVEL   /   TAG FIX HELD   /   NO VISUAL UPDATE',.51,cyan)
        if report['result'].startswith('unintended contact') and i>=len(frames)-20:
            text(26,157,'Run ends at model contact: gripper base / front rail'
                 if 'gripper_base' in report['result'] and 'front_rail' in report['result']
                 else 'Run ends at model contact',.49,(70,155,255))
    guide=report.get('guide')
    inspection=report.get('inspection')
    if inspection and t+.00001>=inspection['stamp_s'] and (
            t-inspection['stamp_s']<1 or row['phase'].startswith('Reject ')):
        snap=cv2.imread(str(root/'inspection_check.png'))
        canvas[403:715,840:1256]=cv2.resize(snap,(416,312),interpolation=cv2.INTER_AREA)
        text(830,395,f"03   SLOT {drop}   /   WRIST   {inspection['stamp_s']:.2f} s",.50,cyan)
        if row['phase'].startswith('Reject '):
            cv2.rectangle(canvas,(20,111),(545,154),(41,30,22),-1)
            text(32,140,f"SLOT {drop}   /   HOLD GRIP   /   NO DESCENT",.64,(70,155,255))
    elif guide and 0<=t-guide['stamp_s']<1.0:
        snap=cv2.imread(str(root/'guide_check.png'))
        canvas[403:715,840:1256]=cv2.resize(snap,(416,312),interpolation=cv2.INTER_AREA)
        text(830,395,f"03   GUIDE CHECK   /   {guide['stamp_s']:.2f} s",.50,cyan)
    elif match:
        snap=cv2.imread(str(root/(match['label']+'.png')))
        if match['valid']:
            pts=np.rint(match['corner_px']).astype('int32')
            cv2.polylines(snap,[pts],True,(40,255,110),4)
            cv2.putText(snap,'ID '+str(match['target']),(int(pts[0,0]),max(24,int(pts[0,1])-10)),cv2.FONT_HERSHEY_SIMPLEX,.76,(40,255,110),2)
        canvas[403:715,840:1256]=cv2.resize(snap,(416,312),interpolation=cv2.INTER_AREA)
        text(830,395,f"03   WRIST    /    SNAPSHOT   {match['stamp_s']:.2f} s",.5,cyan)
    else:text(830,395,'03    WRIST    /    RGB',.5,cyan)
    if report['case']=='shift':
        delta=(d.mocap_pos[0,1]+.46)*1000
        text(26,128,f'Rack offset   {delta:+.1f} mm   (test input)',.54)
    if vision and row['phase'] in ('Reapproach','Lower','Release'):
        text(26,162,'Final motion from last wrist fix',.55,cyan)
    text(26,94,'01   GLOBAL     /     '+row['phase'].upper(),.62,cyan)
    text(665,94,f'{float(row["t_s"]):05.2f} s',.6)
    text(22,699,f'Gap   {float(row["gap_m"])*1000:4.1f} mm',.58)
    text(260,699,'Pads   '+row['pad_count']+' / 2',.58,cyan)
    text(510,699,f'Tube lift   {(float(row["tube_z"])-.1945)*1000:+5.1f} mm',.58)
    cv2.line(canvas,(12,664),(12+int(800*(i+1)/len(frames)),664),cyan,3)
    if sample:cv2.imwrite(str(root/f'view{i}.jpg'),cv2.resize(canvas,(896,504)))
    else:cv2.imwrite(str(root/f'frame{i:04}.jpg'),canvas,[cv2.IMWRITE_JPEG_QUALITY,95])
    if sample or i%25==0:print(i,flush=True)
r.close()
