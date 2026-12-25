#!/usr/bin/env python3
"""Explicit azimuth-based timing estimate for UrbanNav's untimed HDL-32 clouds.

No exact firing times are recoverable from this bag. Inputs must be full scans
in firing order. Geometry/intensity/rings and the scan header are preserved;
points are reordered by estimated relative time. All three algorithms consume
this same estimate, in their respective expected units.
"""
from array import array
import math
import signal

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2, PointField


CODES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def adapt_cloud(msg, scan_period):
    if msg.height != 1:
        raise ValueError('This UrbanNav adapter expects an unorganized scan (height=1)')
    names = [f.name for f in msg.fields]
    if any(n in names for n in ('time', 't', 'timestamp', 'offset_time')):
        raise ValueError('Input already has point times; refusing to replace measured timing')
    if not {'x', 'y', 'z', 'intensity', 'ring'}.issubset(names):
        raise ValueError('Expected x/y/z/intensity/ring fields')
    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names': names,
                      'formats': [endian + CODES[f.datatype] for f in msg.fields],
                      'offsets': [f.offset for f in msg.fields], 'itemsize': msg.point_step})
    points = np.frombuffer(bytes(msg.data), dtype=dtype, count=msg.width)
    relative = np.zeros(msg.width, dtype=np.float64)
    for ring in np.unique(points['ring']):
        indices = np.flatnonzero((points['ring'] == ring) & np.isfinite(points['x']) &
                                 np.isfinite(points['y']) &
                                 (np.hypot(points['x'], points['y']) > 1e-6))
        if not len(indices):
            continue
        # HDL-32 azimuth decreases through each recorded revolution. Unwrap
        # avoids an artificial 100 ms jump at the -pi/pi boundary.
        yaw = np.unwrap(np.arctan2(points['y'][indices].astype(float),
                                  points['x'][indices].astype(float)))
        phase = np.maximum.accumulate(np.maximum(0.0, yaw[0] - yaw))
        if phase[-1] > 2.1 * math.pi:
            raise ValueError('More than one revolution: not a supported ordered UrbanNav scan')
        relative[indices] = phase / (2.0 * math.pi) * scan_period
    order = np.argsort(relative, kind='stable')
    relative = relative[order]
    # Add new fields after all original bytes. Preserve every original field,
    # including unexposed padding, rather than interpreting padding as timing.
    new_step = msg.point_step + 8
    storage = np.zeros((msg.width, new_step), dtype=np.uint8)
    original = np.frombuffer(bytes(msg.data), dtype=np.uint8,
                             count=msg.width * msg.point_step).reshape(msg.width, msg.point_step)
    storage[:, :msg.point_step] = original[order]
    extra = np.ndarray(msg.width, dtype=np.dtype({
        'names': ['t', 'time'], 'formats': [endian + 'u4', endian + 'f4'],
        'offsets': [msg.point_step, msg.point_step + 4], 'itemsize': new_step}), buffer=storage)
    extra['t'] = np.rint(relative * 1e6).astype(np.uint32)  # FAST-LIVO2: microseconds
    extra['time'] = relative.astype(np.float32)            # POINT/Super: seconds
    out = PointCloud2()
    out.header = msg.header
    out.height = 1; out.width = msg.width
    # Super-LIO chooses the last recognized timing field: float seconds.
    out.fields = list(msg.fields) + [
        PointField(name='t', offset=msg.point_step, datatype=PointField.UINT32, count=1),
        PointField(name='time', offset=msg.point_step + 4, datatype=PointField.FLOAT32, count=1)]
    out.is_bigendian = msg.is_bigendian; out.is_dense = msg.is_dense
    out.point_step = new_step; out.row_step = new_step * msg.width
    out.data = array('B', storage.tobytes())
    return out


class UrbanNavAdapter(Node):
    def __init__(self):
        super().__init__('urbannav_adapter')
        self.period = self.declare_parameter('scan_period', 0.1).value
        self.scale = self.declare_parameter('image_scale', 0.5).value
        if self.period <= 0 or not 0 < self.scale <= 1:
            raise ValueError('scan_period must be positive; image_scale must be in (0,1]')
        self.cloud_pub = self.create_publisher(PointCloud2, '/urbannav/points', QoSProfile(depth=5))
        self.image_pub = self.create_publisher(Image, '/urbannav/image', QoSProfile(depth=5))
        self.cloud_sub = self.create_subscription(PointCloud2, '/velodyne_points', self.cloud,
                                                   qos_profile_sensor_data)
        self.image_sub = self.create_subscription(Image, '/camera/image_color', self.image,
                                                   qos_profile_sensor_data)
        self.cloud_count = 0
        self.get_logger().warning('UrbanNav point times are ESTIMATED from azimuth, not hardware firing times')

    def cloud(self, msg):
        try:
            out = adapt_cloud(msg, self.period)
        except (ValueError, TypeError, KeyError) as error:
            self.get_logger().error(str(error))
            return
        self.cloud_pub.publish(out)
        self.cloud_count += 1
        if self.cloud_count == 1:
            self.get_logger().info(f'Adapted {out.width} points; t=uint32 microseconds, time=float32 seconds')

    def image(self, msg):
        if msg.encoding not in ('bgr8', 'rgb8', 'mono8'):
            self.get_logger().error(f'Unsupported image encoding: {msg.encoding}')
            return
        channels = 1 if msg.encoding == 'mono8' else 3
        image = np.ndarray((msg.height, msg.width, channels), dtype=np.uint8,
                           buffer=bytes(msg.data), strides=(msg.step, channels, 1))
        if msg.encoding == 'rgb8':
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        elif msg.encoding == 'mono8':
            image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        if self.scale != 1.0:
            image = cv2.resize(image, None, fx=self.scale, fy=self.scale, interpolation=cv2.INTER_AREA)
        image = np.ascontiguousarray(image)
        out = Image()
        out.height, out.width = image.shape[:2]
        out.encoding = 'bgr8'; out.is_bigendian = 0
        out.step = out.width * 3
        out.data = array('B', image.tobytes())
        out.header = msg.header
        self.image_pub.publish(out)


def main():
    rclpy.init()
    node = UrbanNavAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # ROS launch can forward SIGINT after the process group already received it.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
