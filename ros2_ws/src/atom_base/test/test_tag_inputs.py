"""Invoke only the passive Tag callbacks. All outputs are captured in memory."""
from copy import deepcopy
from unittest.mock import Mock, patch

import cv2
import numpy as np
import pytest
import rclpy
from cv_bridge import CvBridge
from rclpy.clock import ClockType
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo

from atom_base.geom import mat_to_transform_stamped
from atom_base.tag_goal_publisher import TagGoalPublisher, TagDetector, camera_parameters

FAMILY = 'DICT_APRILTAG_36h11'
K = np.array([[600.,0.,320.],[0.,600.,240.],[0.,0.,1.]])
T = 5000000000


def at(ts):
    return Time(nanoseconds=ts,clock_type=ClockType.ROS_TIME)


def image_pair(*,ts=T):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco,FAMILY))
    gray = np.full((480,640),255,np.uint8)
    marker = getattr(cv2.aruco,'generateImageMarker',None) or cv2.aruco.drawMarker
    gray[185:265,350:430] = marker(d,0,80)
    image = CvBridge().cv2_to_imgmsg(gray,encoding='mono8')
    image.header.frame_id = 'fixture_rgb_optical'
    image.header.stamp = at(ts).to_msg()
    info = CameraInfo()
    info.header = deepcopy(image.header)
    info.width,info.height = image.width,image.height
    info.k = K.ravel().tolist()
    info.distortion_model='plumb_bob'
    info.d=[0.]*5
    return image,info


def transform(ts=T):
    m=np.eye(4)
    m[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
    return mat_to_transform_stamped(m,'base_link','fixture_rgb_optical',at(ts).to_msg())


@pytest.fixture(scope='module')
def context():
    rclpy.init(args=[])
    yield
    rclpy.try_shutdown()


@pytest.fixture
def receiver(context):
    node=TagGoalPublisher()
    try:
        with (patch.object(node,'get_clock') as clock, patch.object(node,'pub_cam',Mock()),
              patch.object(node,'pub_base',Mock()), patch.object(node,'pub_goal',Mock())):
            clock.return_value.now.return_value=at(T+10000000)
            yield node
    finally:
        node.destroy_node()


@pytest.mark.parametrize('reverse',[False,True])
def test_exact_pair_and_duplicate(receiver,reverse):
    receiver.tf_buffer.set_transform(transform(),'fixture')
    image,info=image_pair()
    inputs=[(receiver.info_sub,info),(receiver.image_sub,image)]
    if reverse:
        inputs.reverse()
    for sub,msg in inputs:
        sub.signalMessage(msg)
    for pub in (receiver.pub_cam,receiver.pub_base,receiver.pub_goal):
        pub.publish.assert_called_once()
        assert pub.publish.call_args.args[0].header.stamp==image.header.stamp
    assert receiver.pub_goal.publish.call_args.args[0].header.frame_id=='base_link'
    for sub,msg in inputs:
        sub.signalMessage(msg)
    receiver.pub_goal.publish.assert_called_once()


def test_latest_tf_never_substitutes_for_capture(receiver):
    image,info=image_pair()
    receiver.tf_buffer.set_transform(transform(T+1),'fixture')
    with patch.object(receiver.tf_buffer,'lookup_transform',wraps=receiver.tf_buffer.lookup_transform) as tf:
        receiver.on_image(image,info)
        tf.assert_called_once()
        assert tf.call_args.args[2].nanoseconds==T
    receiver.pub_cam.publish.assert_called_once()
    receiver.pub_base.publish.assert_not_called()
    receiver.pub_goal.publish.assert_not_called()


def test_invalid_tf_and_unknown_origin(receiver):
    image,info=image_pair()
    ts=transform()
    ts.transform.rotation.w=float('nan')
    with patch.object(receiver.tf_buffer,'lookup_transform',return_value=ts):
        receiver.on_image(image,info)
    receiver.pub_goal.publish.assert_not_called()


def test_capture_expires_during_tf_lookup(receiver):
    image,info=image_pair()
    receiver.get_clock().now.side_effect = [at(T+1000000),at(T+2000000),at(T+500000000)]
    with patch.object(receiver.tf_buffer,'lookup_transform',return_value=transform()):
        receiver.on_image(image,info)
    receiver.pub_goal.publish.assert_not_called()


def test_mismatched_stamps_not_paired(receiver):
    image,info=image_pair()
    info.header.stamp=at(T-1).to_msg()
    receiver.info_sub.signalMessage(info)
    receiver.image_sub.signalMessage(image)
    assert receiver.n_img == 0
    receiver.pub_cam.publish.assert_not_called()


@pytest.mark.parametrize('stamp',[0,T-490000000,T+10000001])
def test_zero_stale_future(receiver,stamp):
    receiver.on_image(*image_pair(ts=stamp))
    receiver.pub_cam.publish.assert_not_called()


@pytest.mark.parametrize('fault',('frame','zero','nan','resolution','distortion','roi','binning'))
def test_unknown_camera(fault):
    img,info=image_pair()
    if fault=='frame':
        info.header.frame_id='another_camera'
    elif fault=='zero':
        info.k[0]=0.
    elif fault=='nan':
        info.d[0]=float('nan')
    elif fault=='resolution':
        info.width+=1
    elif fault=='distortion':
        info.distortion_model='equidistant'
    elif fault=='roi':
        info.roi.x_offset=1
    else:
        info.binning_y=2
    assert camera_parameters(img,info) is None


def quad(x):
    return np.float32([[[x,30],[x+80,30],[x+80,110],[x,110]]])


@pytest.mark.parametrize('primary,secondary',[
    ([quad(20),quad(150)],[quad(20)]),([quad(20)],[quad(20),quad(150)]),
    ([quad(150)],[quad(20)]),([quad(20)],[]),([],[quad(20)])])
def test_conflicting_tag_never_enters_pnp(primary,secondary):
    det=TagDetector(FAMILY,0,.04)
    def response(q):
        return q,np.zeros((len(q),1),np.int32),[]
    det._detect=Mock(return_value=response(primary))
    det._audit=Mock(return_value=response(secondary))
    with patch.object(cv2,'solvePnP') as pnp:
        assert det(None,K,np.zeros(5)) is None
        pnp.assert_not_called()


@pytest.mark.parametrize('fault', ['short_data', 'short_step', 'encoding', 'invalid_distortion',
                                   'negative_time', 'nsec_overflow', 'future_queue'])
def test_bad_pair_cannot_block_recovery(receiver, fault):
    image, info = image_pair(ts=T-1)
    if fault == 'short_data':
        image.data.pop()
    elif fault == 'short_step':
        image.step -= 1
    elif fault == 'encoding':
        image.encoding = 'invalid'
    elif fault == 'invalid_distortion':
        info.distortion_model = 'rational_polynomial'
    elif fault == 'negative_time':
        image.header.stamp.sec = info.header.stamp.sec = -1
    elif fault == 'nsec_overflow':
        image.header.stamp.nanosec = info.header.stamp.nanosec = 1_000_000_000
    elif fault == 'future_queue':
        for i in range(6):
            bad, _ = image_pair(ts=T+2_000_000_000+i)
            receiver.image_sub.signalMessage(bad)
        image.header.stamp.sec = info.header.stamp.sec = 100
    receiver.image_sub.signalMessage(image)
    receiver.info_sub.signalMessage(info)
    receiver.pub_cam.publish.assert_not_called()
    assert not receiver.pairs.lock.locked()
    receiver.tf_buffer.set_transform_static(transform(), 'fixture')
    image, info = image_pair()
    receiver.image_sub.signalMessage(image)
    receiver.info_sub.signalMessage(info)
    receiver.pub_goal.publish.assert_called_once()


def test_wrong_tf_timestamp_rejected(receiver):
    with patch.object(receiver.tf_buffer, 'lookup_transform', return_value=transform(T-1)):
        receiver.on_image(*image_pair())
    receiver.pub_cam.publish.assert_called_once()
    receiver.pub_goal.publish.assert_not_called()


def test_detection_outlives_capture(receiver):
    receiver.get_clock().now.side_effect = [at(T), at(T+500_000_000)]
    receiver.on_image(*image_pair())
    receiver.pub_cam.publish.assert_not_called()
    receiver.pub_goal.publish.assert_not_called()


def test_mono_scale_ambiguity():
    image, _ = image_pair()
    gray = CvBridge().imgmsg_to_cv2(image, desired_encoding='mono8')
    p40 = TagDetector(FAMILY, 0, .04)(gray, K, np.zeros(5))
    p80 = TagDetector(FAMILY, 0, .08)(gray, K, np.zeros(5))
    # An isolated ID 0 still cannot certify its physical size from the pixels.
    assert p40 is not None and p80 is not None
    np.testing.assert_allclose(p40[:3, 3]*2, p80[:3, 3], rtol=1e-6)
