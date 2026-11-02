"""Stand-in camera for development: webcam, video file, image, or a folder of
images -> Image + CameraInfo on the same topics the RealSense uses.

    ros2 run turret_perception image_source_node --ros-args -p source:=0
    ros2 run turret_perception image_source_node --ros-args -p source:=/path/to/pics/
"""

import os

import cv2
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from turret_common.node_utils import Params, run_node
from turret_perception.camera_info import guess_intrinsics, load_intrinsics

IMAGE_EXTENSIONS = ('.png', '.jpg', '.jpeg', '.bmp')

DEFAULTS = {
    'source': '0',              # webcam index, or path to a video / image / folder
    'rate': 15.0,               # Hz
    'frame_id': 'camera_color_optical_frame',
    'image_topic': '/camera/camera/color/image_raw',
    'camera_info_topic': '/camera/camera/color/camera_info',
    'camera_info_file': '',     # YAML from calibrate_camera; '' = guess from hfov
    'hfov_deg': 60.0,           # typical laptop webcam
}


class ImageSourceNode(Node):

    def __init__(self):
        super().__init__('image_source')
        self.params = Params(self, DEFAULTS)
        p = self.params.values
        self.bridge = CvBridge()
        self.capture = None
        self.images = []
        self.index = 0

        source = p.source
        if source.isdigit():
            self.capture = cv2.VideoCapture(int(source))
        elif os.path.isdir(source):
            self.images = sorted(os.path.join(source, f) for f in os.listdir(source)
                                 if f.lower().endswith(IMAGE_EXTENSIONS))
        elif source.lower().endswith(IMAGE_EXTENSIONS):
            self.images = [source]
        else:
            self.capture = cv2.VideoCapture(source)
        if self.capture is not None and not self.capture.isOpened():
            raise RuntimeError(f'cannot open video source {source!r}')
        if self.capture is None and not self.images:
            raise RuntimeError(f'no images found at {source!r}')

        self.calibration = load_intrinsics(p.camera_info_file) if p.camera_info_file else None
        self.image_pub = self.create_publisher(Image, p.image_topic, 10)
        self.info_pub = self.create_publisher(CameraInfo, p.camera_info_topic, 10)
        self.create_timer(1.0 / p.rate, self.tick)
        self.get_logger().info(f'publishing {source!r} on {p.image_topic}')

    def next_frame(self):
        if self.capture is not None:
            ok, frame = self.capture.read()
            if not ok and self.capture.get(cv2.CAP_PROP_FRAME_COUNT) > 0:
                self.capture.set(cv2.CAP_PROP_POS_FRAMES, 0)   # loop video files
                ok, frame = self.capture.read()
            return frame if ok else None
        frame = cv2.imread(self.images[self.index])
        self.index = (self.index + 1) % len(self.images)
        return frame

    def camera_info(self, width, height) -> CameraInfo:
        info = CameraInfo(width=width, height=height, distortion_model='plumb_bob')
        if self.calibration is not None:
            _, _, K, D = self.calibration
        else:
            K, D = guess_intrinsics(width, height, self.params.values.hfov_deg), [0.0] * 5
        info.k = [float(v) for v in K]
        info.d = [float(v) for v in D]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [info.k[0], 0.0, info.k[2], 0.0, 0.0, info.k[4], info.k[5], 0.0,
                  0.0, 0.0, 1.0, 0.0]
        return info

    def tick(self):
        frame = self.next_frame()
        if frame is None:
            self.get_logger().warn('no frame', throttle_duration_sec=5.0)
            return
        stamp = self.get_clock().now().to_msg()
        msg = self.bridge.cv2_to_imgmsg(frame, 'bgr8')
        msg.header.stamp = stamp
        msg.header.frame_id = self.params.values.frame_id
        info = self.camera_info(frame.shape[1], frame.shape[0])
        info.header = msg.header
        self.image_pub.publish(msg)
        self.info_pub.publish(info)

    def shutdown(self):
        if self.capture is not None:
            self.capture.release()


def main(args=None):
    run_node(ImageSourceNode, args)
