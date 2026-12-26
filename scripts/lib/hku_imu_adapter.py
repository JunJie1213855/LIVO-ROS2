#!/usr/bin/env python3
"""LVI-SAM six-axis adapter: gravity initializes roll/pitch, gyro integrates attitude.

No magnetometer heading is supplied. Initial yaw is zero. Acceleration stays in SI.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu


class ImuAdapter(Node):
    def __init__(self):
        super().__init__('hku_imu_adapter')
        self.attitude = None
        self.previous_time = None
        self.publisher = self.create_publisher(Imu, '/benchmark/imu_si', 100)
        self.create_subscription(Imu, '/livox/imu', self.on_imu, qos_profile_sensor_data)

    def on_imu(self, message):
        timestamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if self.attitude is None:
            acceleration = message.linear_acceleration
            roll = math.atan2(acceleration.y, acceleration.z)
            pitch = math.atan2(-acceleration.x, math.hypot(acceleration.y, acceleration.z))
            self.attitude = Rotation.from_euler('xyz', [roll, pitch, 0])
        elif self.previous_time is not None:
            dt = timestamp - self.previous_time
            if 0 < dt < 0.1:
                gyro = message.angular_velocity
                increment = np.array([gyro.x, gyro.y, gyro.z]) * dt
                self.attitude = self.attitude * Rotation.from_rotvec(increment)
        quaternion = self.attitude.as_quat()
        orientation = message.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = quaternion
        message.orientation_covariance = [0.01, 0., 0., 0., 0.01, 0., 0., 0., 1000.]
        self.previous_time = timestamp
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = ImuAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
