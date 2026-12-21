"""Screen a destination from an elevated offset pose using wrist RGB only.

The parked fixture has a white shelf edge visible through the opening at
this pose. Require positive evidence of that background across the bore.
This is a scene-specific test and does not certify transparent labware.
"""
import cv2
import numpy as np
from aperture import locate


def classify(rgb, camera, axes, fovy, goal):
    # No case, object list, depth map or simulator contact input.
    outline, uv = locate(rgb, camera, axes, fovy, goal)
    mark = rgb.copy()
    # Project the central 12 mm strip inside the 20 mm square opening.
    # Use the predicted location even if the outline match is ambiguous.
    samples = goal + np.array([[x,y,-.029] for x,y in
                               [(-.006,-.006),(-.006,.006),(.006,.006),(.006,-.006)]])
    local = (samples-camera) @ axes
    f = 240 / np.tan(np.deg2rad(fovy/2))
    box = local[:,:2]*[-f,f]/local[:,2:] + [319.5,239.5]
    dst = np.float32([[0,0],[31,0],[31,31],[0,31]])
    transform = cv2.getPerspectiveTransform(np.float32(box),dst)
    patch = cv2.warpPerspective(rgb,transform,(32,32))
    # Require an unbroken stripe across the patch. Reject both a partial
    # occlusion and a uniformly bright image. Check the model's cyan tube
    # separately so a missing edge is not reported as an identified tube.
    bright = patch.min(axis=2) > 215
    stripe = int(np.count_nonzero(bright.mean(axis=1) >= .90))
    red,green,blue = cv2.split(patch.astype(np.int16))
    cyan = float(np.mean((green-red > 65) & (blue-red > 95)))
    if cyan > .12:
        status = 'occupied'
    elif outline['aligned'] and 2 <= stripe <= 12 and bright.mean() < .38:
        status = 'clear'
    else:
        status = 'unknown'
    color = (50,255,145) if status=='clear' else (255,85,55)
    for line in uv:
        cv2.polylines(mark,[np.rint(line).astype('int32')],False,(255,192,35),1)
    cv2.polylines(mark,[np.rint(box).astype('int32')],True,color,2)
    cv2.putText(mark,status.upper(),(18,46),cv2.FONT_HERSHEY_SIMPLEX,.9,color,2,cv2.LINE_AA)
    return dict(status=status, stripe_rows=stripe, cyan_fraction=cyan,
                outline=outline, patch_px=box.tolist()), mark


def inspect_slot(m,d,goal,out,blind=False):
    import mujoco as mj
    from vision import estimated_camera
    mj.mj_forward(m,d)
    with mj.Renderer(m,480,640) as renderer:
        renderer.update_scene(d,camera='wrist')
        rgb=renderer.render()
    if blind:
        rgb.fill(0)
    camera,axes=estimated_camera(d)
    fovy=float(m.cam_fovy[m.camera('wrist').id])
    cv2.imwrite(str(out/'inspection.png'),rgb[:,:,::-1])
    row,mark=classify(rgb,camera,axes,fovy,goal)
    row.update(stamp_s=float(d.time),camera_m=camera.tolist(),
               axes=axes.tolist(),fovy_deg=fovy)
    cv2.imwrite(str(out/'inspection_check.png'),mark[:,:,::-1])
    return row
