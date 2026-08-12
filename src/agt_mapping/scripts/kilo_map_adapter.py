#!/usr/bin/env python3
"""Adapter that converts kilo-map (legkilo) ROS2 outputs to agt_navigation_v2 interfaces.

kilo-map publishes:
  /Odometry          — camera_init -> base (frame names configurable via YAML)
  /cloud_registered  — world-frame registered point cloud
  /cloud_registered_body — body-frame registered point cloud
  /path              — trajectory path

This adapter mirrors fast_livo2_adapter.py:
  /Odometry   -> /agt/mapping/odometry   (odom -> base_footprint)
  TF           -> odom -> base_footprint  (kilo-map is configured to NOT publish TF)
  /cloud_registered -> /agt/mapping/registered_points      (frame: odom)
  /cloud_registered_body -> /agt/mapping/registered_points_lidar  (frame: lidar_link)

Body-frame cloud is in base_footprint frame; we apply the static base_footprint->lidar_link
transform to produce the lidar-frame cloud OctoMap needs.
"""

import math
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


_Quat = Tuple[float, float, float, float]
_Vec3 = Tuple[float, float, float]


def quaternion_multiply(a: _Quat, b: _Quat) -> _Quat:
    return (
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    )


def rotate_vector(vector: _Vec3, quaternion: _Quat) -> _Vec3:
    inverse = (-quaternion[0], -quaternion[1], -quaternion[2], quaternion[3])
    rotated = quaternion_multiply(
        quaternion_multiply(quaternion, (*vector, 0.0)), inverse
    )
    return rotated[:3]


def sensor_pose_to_base_pose(
    position: _Vec3,
    orientation: _Quat,
    base_to_sensor: Tuple[_Vec3, _Quat],
) -> Tuple[_Vec3, _Quat]:
    norm = math.sqrt(sum(v * v for v in orientation))
    if norm == 0.0:
        raise ValueError("orientation quaternion must not be zero")
    q_odom_sensor = tuple(v / norm for v in orientation)
    translation, q_base_sensor = base_to_sensor
    q_sensor_base = (-q_base_sensor[0], -q_base_sensor[1], -q_base_sensor[2], q_base_sensor[3])
    q_odom_base = quaternion_multiply(q_odom_sensor, q_sensor_base)
    sensor_to_base = rotate_vector(tuple(-v for v in translation), q_sensor_base)
    offset = rotate_vector(sensor_to_base, q_odom_sensor)
    return (
        tuple(position[i] + offset[i] for i in range(3)),
        q_odom_base,
    )


def sensor_twist_to_base_twist(
    linear: _Vec3,
    angular: _Vec3,
    base_to_sensor: Tuple[_Vec3, _Quat],
) -> Tuple[_Vec3, _Vec3]:
    translation_vector, q_base_sensor = base_to_sensor
    linear_base_at_sensor = rotate_vector(linear, q_base_sensor)
    angular_base = rotate_vector(angular, q_base_sensor)
    lever_velocity = (
        angular_base[1] * translation_vector[2] - angular_base[2] * translation_vector[1],
        angular_base[2] * translation_vector[0] - angular_base[0] * translation_vector[2],
        angular_base[0] * translation_vector[1] - angular_base[1] * translation_vector[0],
    )
    linear_base = tuple(
        linear_base_at_sensor[i] - lever_velocity[i] for i in range(3)
    )
    return linear_base, angular_base


class KiloMapAdapter(Node):
    """Adapt kilo-map outputs to agt_navigation_v2 interface contract."""

    def __init__(self):
        super().__init__("agt_mapping_kilo_adapter")
        defaults = {
            "input_odometry": "/Odometry",
            "output_odometry": "/agt/mapping/odometry",
            "input_registered_points": "/cloud_registered",
            "output_registered_points": "/agt/mapping/registered_points",
            "input_registered_points_body": "/cloud_registered_body",
            "output_registered_points_lidar": "/agt/mapping/registered_points_lidar",
            "registered_points_frame": "odom",
            "odom_frame": "odom",
            "backend_body_frame": "base_footprint",
            "base_frame": "base_footprint",
            "lidar_frame": "lidar_link",
            "publish_tf": True,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.odom_frame = self.get_parameter("odom_frame").value
        self.sensor_frame = self.get_parameter("backend_body_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.lidar_frame = self.get_parameter("lidar_frame").value
        self.publish_tf = self.get_parameter("publish_tf").value
        # When the backend already outputs base_frame poses, the transform is identity.
        self._identity_transform = (self.sensor_frame == self.base_frame)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Odometry: /Odometry -> /agt/mapping/odometry
        self.odom_pub = self.create_publisher(
            Odometry, self.get_parameter("output_odometry").value, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.get_parameter("input_odometry").value, self.convert_odom, 10
        )

        # World-frame registered points: /cloud_registered -> /agt/mapping/registered_points
        self.register_frame = self.get_parameter("registered_points_frame").value
        self.points_pub = self.create_publisher(
            PointCloud2, self.get_parameter("output_registered_points").value, 100
        )
        self.points_sub = self.create_subscription(
            PointCloud2,
            self.get_parameter("input_registered_points").value,
            self._publish_with_frame(self.points_pub, self.register_frame),
            100,
        )

        # Body-frame registered points: /cloud_registered_body -> /agt/mapping/registered_points_lidar
        # kilo-map body cloud is in base_footprint frame; we transform to lidar_link for OctoMap
        self.lidar_points_pub = self.create_publisher(
            PointCloud2, self.get_parameter("output_registered_points_lidar").value, 100
        )
        self.lidar_points_sub = self.create_subscription(
            PointCloud2,
            self.get_parameter("input_registered_points_body").value,
            self._publish_body_to_lidar,
            100,
        )

        self.warned_missing_tf: Optional[str] = None

    def _publish_with_frame(self, publisher, frame_id: str):
        """Return a callback that rewrites the frame_id of a PointCloud2."""
        def callback(message: PointCloud2):
            message.header.frame_id = frame_id
            publisher.publish(message)
        return callback

    def _publish_body_to_lidar(self, message: PointCloud2):
        """Rewrite body-frame cloud to lidar_link frame."""
        message.header.frame_id = self.lidar_frame
        self.lidar_points_pub.publish(message)

    def _get_base_to_sensor(self) -> Optional[Tuple[_Vec3, _Quat]]:
        """Look up static base_footprint -> backend_body_frame transform.

        Returns identity when backend_body_frame == base_frame (kilo-map already
        publishes base_frame poses).
        """
        if self._identity_transform:
            return ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        try:
            static_tf = self.tf_buffer.lookup_transform(
                self.base_frame, self.sensor_frame, rclpy.time.Time()
            ).transform
            return (
                (static_tf.translation.x, static_tf.translation.y, static_tf.translation.z),
                (
                    static_tf.rotation.x, static_tf.rotation.y,
                    static_tf.rotation.z, static_tf.rotation.w,
                ),
            )
        except Exception as error:
            key = str(error)[:80]
            if self.warned_missing_tf != key:
                self.get_logger().warning(
                    f"Waiting for {self.base_frame} -> {self.sensor_frame}: {error}"
                )
                self.warned_missing_tf = key
            return None

    def convert_odom(self, message: Odometry):
        """Convert kilo-map Odometry to V2 /agt/mapping/odometry.

        kilo-map with our config publishes odom_frame=odom, child=base_footprint.
        When backend_body_frame == base_frame, the transform is identity and the
        adapter simply rewrites frame IDs and republishes TF.
        """
        base_to_sensor = self._get_base_to_sensor()
        if base_to_sensor is None:
            return
        if not self._identity_transform:
            self.warned_missing_tf = None

        pose = message.pose.pose
        position, orientation = sensor_pose_to_base_pose(
            (pose.position.x, pose.position.y, pose.position.z),
            (
                pose.orientation.x, pose.orientation.y,
                pose.orientation.z, pose.orientation.w,
            ),
            base_to_sensor,
        )
        twist = message.twist.twist
        linear, angular = sensor_twist_to_base_twist(
            (twist.linear.x, twist.linear.y, twist.linear.z),
            (twist.angular.x, twist.angular.y, twist.angular.z),
            base_to_sensor,
        )

        output = Odometry()
        output.header = message.header
        output.header.frame_id = self.odom_frame
        output.child_frame_id = self.base_frame
        output.pose.pose.position.x = position[0]
        output.pose.pose.position.y = position[1]
        output.pose.pose.position.z = position[2]
        output.pose.pose.orientation.x = orientation[0]
        output.pose.pose.orientation.y = orientation[1]
        output.pose.pose.orientation.z = orientation[2]
        output.pose.pose.orientation.w = orientation[3]
        output.twist.twist.linear.x = linear[0]
        output.twist.twist.linear.y = linear[1]
        output.twist.twist.linear.z = linear[2]
        output.twist.twist.angular.x = angular[0]
        output.twist.twist.angular.y = angular[1]
        output.twist.twist.angular.z = angular[2]
        self.odom_pub.publish(output)

        if self.publish_tf:
            transform = TransformStamped()
            transform.header = output.header
            transform.child_frame_id = self.base_frame
            transform.transform.translation.x = position[0]
            transform.transform.translation.y = position[1]
            transform.transform.translation.z = position[2]
            transform.transform.rotation.x = orientation[0]
            transform.transform.rotation.y = orientation[1]
            transform.transform.rotation.z = orientation[2]
            transform.transform.rotation.w = orientation[3]
            self.tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = KiloMapAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
