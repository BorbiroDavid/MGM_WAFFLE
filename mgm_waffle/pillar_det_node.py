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
        self.pillar_pubs = {
            'red': self.create_publisher(PoseArray, '/pillars/red', qos),
            'green': self.create_publisher(PoseArray, '/pillars/green', qos),
            'gray': self.create_publisher(PoseArray, '/pillars/gray', qos),
            'unknown': self.create_publisher(PoseArray, '/pillars/unknown', qos),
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

        self.dbg_scans = 0
        self.dbg_imgs = 0
        self.dbg_scan_tf_ok = 0
        self.dbg_scan_tf_fail = 0
        self.dbg_cam_tf_ok = 0
        self.dbg_cam_tf_fail = 0
        self.dbg_last_det = 0

        self.create_timer(0.1, self.timer_callback)
        self.create_timer(2.0, self.debug_callback)

    def scan_callback(self, msg):
        self.scan = msg
        self.dbg_scans += 1

    def image_callback(self, msg):
        self.image = msg
        self.dbg_imgs += 1

    def info_callback(self, msg):
        self.camera_info = msg

    def debug_callback(self):
        confirmed = [self.colors[i] for i in range(len(self.poses)) if self.hits[i] >= 2]
        r = confirmed.count('red')
        g = confirmed.count('green')
        gr = confirmed.count('gray')
        u = confirmed.count('unknown')
        self.get_logger().info(
            f'rx(scan={self.dbg_scans}, img={self.dbg_imgs}, info={self.camera_info is not None}) | '
            f'tf(scan={self.dbg_scan_tf_ok}/{self.dbg_scan_tf_fail}, cam={self.dbg_cam_tf_ok}/{self.dbg_cam_tf_fail}) | '
            f'last_det={self.dbg_last_det} | tracked={len(self.poses)}(ok={len(confirmed)}) [R={r} G={g} Gr={gr} U={u}]'
        )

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

    def lookup_recent_tf(self, target, source, stamp):
        # Pontos ido, majd 0.2 masodpercnel frissebb meresnel legutolso TF.
        t = Time.from_msg(stamp)
        try:
            return self.tf_buffer.lookup_transform(target, source, t)
        except TransformException:
            age = (self.get_clock().now() - t).nanoseconds / 1e9
            if -0.05 <= age <= 0.2:
                try:
                    return self.tf_buffer.lookup_transform(target, source, Time())
                except TransformException:
                    pass
        return None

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

        # Az oszlopsugar kamera-kepre vetitett szelessege (pixel).
        width_px = max(2, min(40, math.ceil(info.k[0] * self.radius / camera_point.z)))
        x0, x1 = max(0, u - width_px), min(image.width - 1, u + width_px)
        y0, y1 = max(0, v - 2), min(image.height - 1, v + 2)

        red = green = 0
        bgr = image.encoding.lower() == 'bgr8'
        for row in range(y0, y1 + 1):
            for col in range(x0, x1 + 1):
                i = row * image.step + col * 3
                r, g, b = image.data[i:i + 3]
                if bgr:
                    r, b = b, r
                if r >= 50 and r > 1.8 * g and r > 1.8 * b:
                    red += 1
                elif g >= 50 and g > 1.8 * r and g > 1.8 * b:
                    green += 1

        # A piros/zold oszlopok egyediek a palyan: a szines pixel elonyt kap.
        min_color = max(4, math.ceil(0.08 * (x1 - x0 + 1) * (y1 - y0 + 1)))
        if red >= min_color and red > green:
            return 'red'
        if green >= min_color and green > red:
            return 'green'

        # A szurke a kozeppont kozeleben, csak kozeli oszlopnal szamitson.
        if camera_point.z > 2.2:
            return 'unknown'
        gray = 0
        for row in range(max(0, v - 2), min(image.height - 1, v + 2) + 1):
            for col in range(max(0, u - 2), min(image.width - 1, u + 2) + 1):
                i = row * image.step + col * 3
                r, g, b = image.data[i:i + 3]
                if 30 <= min(r, g, b) and max(r, g, b) - min(r, g, b) <= 35:
                    gray += 1
        return 'gray' if gray >= 13 else 'unknown'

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
        messages = {color: PoseArray() for color in self.pillar_pubs}
        for msg in messages.values():
            msg.header.frame_id = 'map'
            msg.header.stamp = stamp

        for i, pose in enumerate(self.poses):
            color = self.colors[i]
            if self.hits[i] >= 2 and color in messages:
                messages[color].poses.append(pose)

        for color, publisher in self.pillar_pubs.items():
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
        scan_tf = self.lookup_recent_tf('map', scan.header.frame_id, scan.header.stamp)
        if scan_tf is None:
            self.dbg_scan_tf_fail += 1
            return
        self.dbg_scan_tf_ok += 1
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
                    camera_tf = self.lookup_recent_tf(image_frame, 'map', image.header.stamp)
                    if camera_tf is not None:
                        self.last_image_stamp = stamp
                        self.dbg_cam_tf_ok += 1
                    else:
                        self.dbg_cam_tf_fail += 1

        detected = self.detect_pillars(scan)
        self.dbg_last_det = len(detected)
        for x, y in detected:
            point = PointStamped()
            point.header = scan.header
            point.point.x = x
            point.point.y = y
            map_point = do_transform_point(point, scan_tf)
            # Falak: +/-3.05 m; a fal melletti hamis oszlopok eldobasa.
            if abs(map_point.point.x) > 2.85 or abs(map_point.point.y) > 2.85:
                continue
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
