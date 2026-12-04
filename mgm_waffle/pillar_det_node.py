#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time

from geometry_msgs.msg import PointStamped, Pose, PoseArray
from sensor_msgs.msg import LaserScan, Image, CameraInfo
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_geometry_msgs import do_transform_point
from visualization_msgs.msg import Marker, MarkerArray


class PillarDetector(Node):
    def __init__(self):
        super().__init__('pillar_det_node')

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.publishers = {
            'red': self.create_publisher(PoseArray, '/pillars/red', qos),
            'green': self.create_publisher(PoseArray, '/pillars/green', qos),
            'gray': self.create_publisher(PoseArray, '/pillars/gray', qos),
        }
        self.marker_pub = self.create_publisher(MarkerArray, '/pillar_markers', 10)

        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.image_callback, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.info_callback,
                                 qos_profile_sensor_data)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.poses = []
        self.colors = []
        self.hits = []
        self.votes = []

        self.scan = None
        self.image = None
        self.camera_info = None
        self.last_image_stamp = None

        self.radius = 0.075
        self.cluster_gap = 0.13
        self.merge_distance = 0.20

        self.create_timer(0.1, self.timer_callback)

    def scan_callback(self, msg):
        self.scan = msg

    def image_callback(self, msg):
        self.image = msg

    def info_callback(self, msg):
        self.camera_info = msg

    def cluster_points(self, scan):
        clusters = []
        current = []

        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or not scan.range_min < r < scan.range_max:
                if current:
                    clusters.append(current)
                    current = []
                continue

            angle = scan.angle_min + i * scan.angle_increment
            point = (r * math.cos(angle), r * math.sin(angle))

            if current and math.dist(current[-1], point) > self.cluster_gap:
                clusters.append(current)
                current = []
            current.append(point)

        if current:
            clusters.append(current)

        full_scan = len(scan.ranges) * abs(scan.angle_increment) >= 2 * math.pi - 0.05
        if (full_scan and len(clusters) > 1
                and math.isfinite(scan.ranges[0]) and math.isfinite(scan.ranges[-1])
                and scan.range_min < scan.ranges[0] < scan.range_max
                and scan.range_min < scan.ranges[-1] < scan.range_max
                and math.dist(clusters[-1][-1], clusters[0][0]) <= self.cluster_gap):
            clusters[0] = clusters.pop() + clusters[0]

        return clusters

    def detect_pillars(self, scan):
        centers = []
        for points in self.cluster_points(scan):
            if len(points) < 3:
                continue

            xs, ys = zip(*points)
            width = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
            if not 0.045 <= width <= 0.18:
                continue

            angle = math.atan2(sum(ys), sum(xs))
            distance = min(math.hypot(x, y) for x, y in points) + self.radius
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)

            error = sum(abs(math.hypot(px - x, py - y) - self.radius)
                        for px, py in points) / len(points)
            if error <= 0.025:
                centers.append((x, y))
        return centers

    def color_at_point(self, point_map, image, camera_tf):
        info = self.camera_info
        if info is None or image.encoding.lower() not in ('rgb8', 'bgr8'):
            return 'unknown'
        if info.k[0] <= 0 or info.k[4] <= 0:
            return 'unknown'

        point = PointStamped()
        point.header = point_map.header
        point.point.x = point_map.point.x
        point.point.y = point_map.point.y
        point.point.z = 0.30
        camera_point = do_transform_point(point, camera_tf).point

        if camera_point.z <= 0:
            return 'unknown'

        u = round(info.k[0] * camera_point.x / camera_point.z + info.k[2])
        v = round(info.k[4] * camera_point.y / camera_point.z + info.k[5])
        if not (2 <= u < image.width - 2 and 2 <= v < image.height - 2):
            return 'unknown'

        counts = {'red': 0, 'green': 0, 'gray': 0}
        bgr = image.encoding.lower() == 'bgr8'
        for row in range(v - 2, v + 3):
            for col in range(u - 2, u + 3):
                i = row * image.step + col * 3
                r, g, b = image.data[i:i + 3]
                if bgr:
                    r, b = b, r

                if r >= 50 and r > 1.8 * g and r > 1.8 * b:
                    counts['red'] += 1
                elif g >= 50 and g > 1.8 * r and g > 1.8 * b:
                    counts['green'] += 1
                elif 30 <= min(r, g, b) and max(r, g, b) - min(r, g, b) <= 35:
                    counts['gray'] += 1

        color = max(counts, key=counts.get)
        return color if counts[color] >= 13 else 'unknown'

    def update_pillar(self, x, y, color):
        closest = None
        best = self.merge_distance
        for i, pose in enumerate(self.poses):
            d = math.hypot(x - pose.position.x, y - pose.position.y)
            if d < best:
                best = d
                closest = i

        if closest is None:
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.orientation.w = 1.0
            self.poses.append(pose)
            self.colors.append('unknown')
            self.hits.append(1)
            self.votes.append({'red': 0, 'green': 0, 'gray': 0})
            closest = len(self.poses) - 1
        else:
            pose = self.poses[closest]
            pose.position.x = 0.75 * pose.position.x + 0.25 * x
            pose.position.y = 0.75 * pose.position.y + 0.25 * y
            self.hits[closest] += 1

        if color != 'unknown':
            self.votes[closest][color] += 1
            if self.votes[closest][color] >= 2:
                self.colors[closest] = max(self.votes[closest], key=self.votes[closest].get)

    def publish_pillars(self, stamp):
        messages = {color: PoseArray() for color in self.publishers}
        for msg in messages.values():
            msg.header.frame_id = 'map'
            msg.header.stamp = stamp

        for i, pose in enumerate(self.poses):
            color = self.colors[i]
            if self.hits[i] >= 2 and color in messages:
                messages[color].poses.append(pose)

        for color, publisher in self.publishers.items():
            publisher.publish(messages[color])

    def publish_markers(self, stamp):
        colors = {'red': (1.0, 0.0, 0.0), 'green': (0.0, 1.0, 0.0),
                  'gray': (0.6, 0.6, 0.6), 'unknown': (1.0, 1.0, 0.0)}
        result = MarkerArray()
        for i, pose in enumerate(self.poses):
            if self.hits[i] < 2:
                continue
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = stamp
            marker.ns = 'pillars'
            marker.id = i   # RViz markerazonosító, nem a ROS oszlopadat része.
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose = Pose()
            marker.pose.position.x = pose.position.x
            marker.pose.position.y = pose.position.y
            marker.pose.position.z = 0.30
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = 2 * self.radius
            marker.scale.z = 0.60
            marker.color.r, marker.color.g, marker.color.b = colors[self.colors[i]]
            marker.color.a = 0.9
            result.markers.append(marker)
        self.marker_pub.publish(result)

    def timer_callback(self):
        if self.scan is None:
            return

        scan = self.scan
        try:
            scan_tf = self.tf_buffer.lookup_transform(
                'map', scan.header.frame_id, Time.from_msg(scan.header.stamp))
        except TransformException:
            return
        self.scan = None

        image = self.image
        camera_tf = None
        if image is not None and self.camera_info is not None:
            stamp = (image.header.stamp.sec, image.header.stamp.nanosec)
            image_time = Time.from_msg(image.header.stamp)
            scan_time = Time.from_msg(scan.header.stamp)
            if (stamp != self.last_image_stamp
                    and abs((scan_time - image_time).nanoseconds) <= 250_000_000):
                image_frame = image.header.frame_id
                info_frame = self.camera_info.header.frame_id
                if image_frame and info_frame and image_frame != info_frame:
                    image_frame = ''
                if not image_frame:
                    image_frame = info_frame if not image.header.frame_id else ''
                if image_frame:
                    try:
                        camera_tf = self.tf_buffer.lookup_transform(image_frame, 'map', image_time)
                        self.last_image_stamp = stamp
                    except TransformException:
                        pass

        for x, y in self.detect_pillars(scan):
            point = PointStamped()
            point.header = scan.header
            point.point.x = x
            point.point.y = y
            map_point = do_transform_point(point, scan_tf)
            color = (self.color_at_point(map_point, image, camera_tf)
                     if camera_tf is not None else 'unknown')
            self.update_pillar(map_point.point.x, map_point.point.y, color)

        stamp = self.get_clock().now().to_msg()
        self.publish_pillars(stamp)
        self.publish_markers(stamp)


def main(args=None):
    rclpy.init(args=args)
    node = PillarDetector()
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
