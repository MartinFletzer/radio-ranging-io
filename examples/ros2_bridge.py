"""Example: radio_ranging_io measurements as ROS 2 messages (example only, not maintained).

This script only shows the mapping: ImuSample -> sensor_msgs/Imu, Baro ->
sensor_msgs/FluidPressure, Range -> a custom message in a real application (here
sensor_msgs/Range as a stand-in), lever arms as /tf_static.

    python3 ros2_bridge.py box.yaml
"""
import math
import sys

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import FluidPressure, Imu
from sensor_msgs.msg import Range as RangeMsg
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from radio_ranging_io import Baro, Box, ImuSample, Range


def stamp(msg, t_utc_ns):
    msg.header.stamp.sec = t_utc_ns // 1_000_000_000
    msg.header.stamp.nanosec = t_utc_ns % 1_000_000_000


def quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class Bridge(Node):
    def __init__(self, box):
        super().__init__("radio_ranging_io_bridge")
        self.imu = self.create_publisher(Imu, "imu/data_raw", 50)
        self.baro = self.create_publisher(FluidPressure, "baro", 10)
        self.rng = self.create_publisher(RangeMsg, "ranges", 50)
        self.tf = StaticTransformBroadcaster(self)
        tfs = []
        for name, pose in box.lever_arms().items():
            if pose.parent is None:
                continue
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = pose.parent, name
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = pose.xyz
            q = quat(*pose.rpy)
            (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
             t.transform.rotation.w) = q
            tfs.append(t)
        self.tf.sendTransform(tfs)

    def on_imu(self, m: ImuSample):
        if m.t_utc_ns is None:
            return
        msg = Imu()
        stamp(msg, m.t_utc_ns)
        msg.header.frame_id = "imu_link"
        msg.orientation_covariance[0] = -1.0
        (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z) = m.acc
        (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z) = m.gyro
        self.imu.publish(msg)

    def on_baro(self, m: Baro):
        if m.pressure_pa is None or m.t_utc_ns is None:
            return
        msg = FluidPressure()
        stamp(msg, m.t_utc_ns)
        msg.header.frame_id = "base_link"
        msg.fluid_pressure = m.pressure_pa
        self.baro.publish(msg)

    def on_range(self, m: Range):
        if m.range_m is None or m.t_utc_ns is None:
            return
        msg = RangeMsg()
        stamp(msg, m.t_utc_ns)
        msg.header.frame_id = m.anchor_id
        msg.range = m.range_m
        self.rng.publish(msg)


def main():
    rclpy.init()
    box = Box.from_config(sys.argv[1])
    node = Bridge(box)
    box.on(ImuSample, node.on_imu)
    box.on(Baro, node.on_baro)
    box.on(Range, node.on_range)
    box.start()
    try:
        rclpy.spin(node)
    finally:
        box.stop()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
