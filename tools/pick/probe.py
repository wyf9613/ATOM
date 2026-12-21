import cv2,sys
from pathlib import Path
for folder in sys.argv[1:]:
    for path in Path(folder).glob('*.png'):
        im=cv2.imread(str(path),0)
        _,bw=cv2.threshold(im,75,255,cv2.THRESH_BINARY)
        for rate in [.01,.02,.03,.04]:
            p=cv2.aruco.DetectorParameters_create()
            p.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
            p.minMarkerDistanceRate=rate
            p.minCornerDistanceRate=.01
            corners,ids,_=cv2.aruco.detectMarkers(bw,cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11),parameters=p)
            print(path,rate,ids.flatten() if ids is not None else None)
            if rate==.02 and "confirm" in str(path): print(corners)
