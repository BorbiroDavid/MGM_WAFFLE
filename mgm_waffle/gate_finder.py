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


def pair_gray(pillars, max_pairs=3):
    # Ha van egy hamis, maganyos oszlop, azt kihagyhatjuk.
    # Elsodlegesen a legtobb par, masodlagosan az 1 m-hez legkozelebbi parok.
    if len(pillars) > 12:
        return []

    def search(remaining, chosen):
        if not remaining or len(chosen) == max_pairs:
            return chosen[:]

        a = remaining[0]
        best = search(remaining[1:], chosen)  # a jelolt kihagyasa

        for i in range(1, len(remaining)):
            b = remaining[i]
            if not 0.7 <= distance(a, b) <= 1.3:
                continue
            if any(segments_cross(a, b, c, d) for c, d in chosen):
                continue
            chosen.append((a, b))
            candidate = search(remaining[1:i] + remaining[i + 1:], chosen)
            chosen.pop()

            error = lambda pairs: sum(abs(distance(x, y) - 1.0) for x, y in pairs)
            if (len(candidate) > len(best)
                    or (len(candidate) == len(best) and error(candidate) < error(best))):
                best = candidate
        return best

    return search(pillars, [])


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
            depth=10,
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
        self.create_subscription(PoseArray, '/pillars/unknown',
                                 lambda msg: self.update_pillars('unknown', msg), qos)

    def update_pillars(self, color, msg):
        if msg.header.frame_id != 'map':
            return
        self.pillars[color] = msg

        if len(self.pillars) != 4:
            return

        # A negy uzenet kulon callbackben jon: kis idobeli elteres elfogadott.
        stamps = [m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
                  for m in self.pillars.values()]
        if max(stamps) - min(stamps) > 350_000_000:
            return

        red = self.pillars['red'].poses
        green = self.pillars['green'].poses
        gray = list(self.pillars['gray'].poses) + list(self.pillars['unknown'].poses)

        result = PoseArray()
        result.header = msg.header

        if (len(red) == 2 and len(green) == 2
                and 0.7 <= distance(red[0], red[1]) <= 1.3
                and 0.7 <= distance(green[0], green[1]) <= 1.3):
            pairs = pair_gray(gray)
            # A jelenlegi palyan 3 koztes kapu van, ne kuldjunk reszleges listat.
            if len(pairs) == 3:
                # A sorrend jelentése: START, köztes kapuk, CÉL.
                result.poses.append(make_gate(red[0], red[1]))
                for a, b in pairs:
                    result.poses.append(make_gate(a, b))
                result.poses.append(make_gate(green[0], green[1]))

        # A korabban megtalalt ervenyes kapulistat nem irjuk felul uressel.
        if result.poses:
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
