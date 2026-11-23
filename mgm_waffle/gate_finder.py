#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

# Szükséges ROS 2 üzenetosztályok importálása
from custom_topics.msg import Gate
from geometry_msgs.msg import Pose


class GateFinder(Node):
    def __init__(self):
        super().__init__('gate_finder_node')
        # Publisher létrehozása a /gates topicra
        self.gates_publisher = self.create_publisher(Gate, '/gates', 10)

        self.timer = self.create_timer(1.0, self.timer_callback)
        self.get_logger().info('GateFinder teszt node elindult!')

    def publish_gates(self, poses_tuple: tuple, colors_tuple: tuple):
        msg = Gate()
        # A Python tuple adatokat listaként rendeljük az üzenet mezőihez
        msg.poses = list(poses_tuple)
        msg.colors = list(colors_tuple)
        self.gates_publisher.publish(msg)
        self.get_logger().info(f'Publikalva a /gates topicra: {len(msg.poses)} kapu, szinek: {msg.colors}')

    def timer_callback(self):
        # Tesztadatok összeállítása
        g1 = Pose()
        g1.position.x, g1.position.y, g1.position.z = 2.5, 1.0, 0.0
        g1.orientation.w = 1.0

        g2 = Pose()
        g2.position.x, g2.position.y, g2.position.z = 4.2, -1.5, 0.0
        g2.orientation.w = 1.0

        poses = (g1, g2)
        colors = ('blue', 'yellow')

        self.publish_gates(poses, colors)


def main(args=None):
    rclpy.init(args=args)
    node = GateFinder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()