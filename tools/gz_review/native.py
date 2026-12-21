"""Read Gazebo Transport directly. Keep camera stamp, not arrival time."""
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from pathlib import Path
import time
import cv2
import numpy as np

def save(name):
    folder=Path('/out/native')/name
    folder.mkdir(parents=True)
    def callback(msg):
        t=msg.header.stamp
        ns=t.sec*1000000000+t.nsec
        fmt=msg.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type.values_by_number[msg.pixel_format_type].name
        if fmt not in ('RGB_INT8','BGR_INT8'):raise ValueError(fmt)
        data=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)
        pic=data[:,:msg.width*3].reshape(msg.height,msg.width,3)
        if fmt=='RGB_INT8':pic=cv2.cvtColor(pic,cv2.COLOR_RGB2BGR)
        if not cv2.imwrite(str(folder/f'{ns}.jpg'),pic,[cv2.IMWRITE_JPEG_QUALITY,95]):raise IOError(folder)
    return callback

cv2.setNumThreads(1)
node=Node()
callbacks=[]
for name,topic in [('global','/review/global'),('detail','/review/detail'),('wrist','/atom/wrist_camera')]:
    callbacks.append(save(name))
    if not node.subscribe(Image,topic,callbacks[-1]):raise RuntimeError(topic)
print('Native recorder ready',flush=True)
while True:time.sleep(1)
