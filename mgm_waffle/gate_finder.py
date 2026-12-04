#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Pose, PoseArray


def distance(a, b):
    return math.hypot(a.position.x - b.position.x,
                      a.position.y - b.position.y)


def segments_cross(a, b, c, d):
    def side(p, q, r):
        return ((q.position.x - p.position.x) * (r.position.y - p.position.y)
                - (q.position.y - p.position.y) * (r.position.x - p.position.x))

    return (side(a, b, c) * side(a, b, d) < 0
            and side(c, d, a) * side(c, d, b) < 0)


def pair_gray(pillars):
    if len(pillars) % 2 or len(pillars) > 12:
        return None

    def search(remaining, chosen):
        if not remaining:
            return chosen[:], sum(abs(distance(a, b) - 1.0) for a, b in chosen)

        a = remaining[0]
        best = None
        for i in range(1, len(remaining)):
            b = remaining[i]
            if not 0.7 <= distance(a, b) <= 1.3:
                continue
            if any(segments_cross(a, b, c, d) for c, d in chosen):
                continue

            chosen.append((a, b))
            result = search(remaining[1:i] + remaining[i + 1:], chosen)
            chosen.pop()

            if result is not None and (best is None or result[1] < best[1]):
                best = result

        return best

    result = search(pillars, [])
    return result[0] if result is not None else None


def make_gate(a, b):
    gate = Pose()
    gate.position.x = (a.position.x + b.position.x) / 2.0
    gate.position.y = (a.position.y + b.position.y) / 2.0

    angle = math.atan2(b.position.y - a.position.y,
                       b.position.x - a.position.x) + math.pi / 2.0
    gate.orientation.z = math.sin(angle / 2.0)
    gate.orientation.w = math.cos(angle / 2.0)
    return gate


class GateFinder(Node):
    def __init__(self):
        super().__init__('gate_finder')

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.publisher = self.create_publisher(PoseArray, '/gates', qos)
        self.pillars = {}
        self.create_subscription(PoseArray, '/pillars/red',
                                 lambda msg: self.update_pillars('red', msg), qos)
        self.create_subscription(PoseArray, '/pillars/green',
                                 lambda msg: self.update_pillars('green', msg), qos)
        self.create_subscription(PoseArray, '/pillars/gray',
                                 lambda msg: self.update_pillars('gray', msg), qos)

    def update_pillars(self, color, msg):
        if msg.header.frame_id != 'map':
            return
        self.pillars[color] = msg

        if len(self.pillars) != 3:
            return

        # Csak egyazon oszlopdetektálási ciklusból érkező listákkal dolgozunk.
        stamps = {(m.header.stamp.sec, m.header.stamp.nanosec)
                  for m in self.pillars.values()}
        if len(stamps) != 1:
            return

        red = self.pillars['red'].poses
        green = self.pillars['green'].poses
        gray = self.pillars['gray'].poses

        result = PoseArray()
        result.header = msg.header

        if (len(red) == 2 and len(green) == 2
                and 0.7 <= distance(red[0], red[1]) <= 1.3
                and 0.7 <= distance(green[0], green[1]) <= 1.3):
            pairs = pair_gray(gray)
            if pairs is not None:
                # A sorrend jelentése: START, köztes kapuk, CÉL.
                result.poses.append(make_gate(red[0], red[1]))
                for a, b in pairs:
                    result.poses.append(make_gate(a, b))
                result.poses.append(make_gate(green[0], green[1]))

        self.publisher.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = GateFinder()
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
