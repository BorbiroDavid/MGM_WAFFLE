#!/usr/bin/env python3
from enum import Enum
import itertools
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Quaternion
from nav2_msgs.action import NavigateThroughPoses
from std_msgs.msg import Bool


class MissionState(Enum):
    EXPLORATION = 1      # Felfedezés
    PATH_PLANNING = 2    # Pályatervezés
    PATH_EXECUTION = 3   # Pályateljesítés
    FINISHED = 4         # Program vége


def yaw_from_quaternion(q: Quaternion) -> float:
    """Kvaternióból kiszámítja a Z tengely körüli elfordulást (yaw, radiánban)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Quaternion:
    """Yaw szögből (radián) kvaterniót képez."""
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def euclidean_dist(p1: Pose, p2: Pose) -> float:
    """Két Pose közötti 2D euklideszi távolság."""
    return math.hypot(p1.position.x - p2.position.x, p1.position.y - p2.position.y)


class MissionController(Node):
    def __init__(self):
        super().__init__('Mission_controller')

        # Kezdőállapot: felfedezés
        self.state = MissionState.EXPLORATION
        self.exploration_done = False

        # A /gates topicról érkező legfrissebb PoseArray tárolása
        self.latest_gates_msg = None
        self.planned_waypoints = []
        self.goal_sent = False

        # Távolság a kapu középpontja előtt/mögött az irányított áthaladáshoz (méter)
        self.gate_traversal_offset = 0.35

        # QoS a /gates topichoz (illeszkedve a gate_finder TRANSIENT_LOCAL profiljához)
        gates_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        # Feliratkozás a felderítés befejezésére (/exploration_complete)
        self.exploration_sub = self.create_subscription(
            Bool,
            '/exploration_complete',
            self.exploration_callback,
            10
        )

        # Feliratkozás a kapuk adataira (/gates -> PoseArray)
        self.gates_sub = self.create_subscription(
            PoseArray,
            '/gates',
            self.gates_callback,
            gates_qos
        )

        # Nav2 akciókliens a többpontos útvonalkövetéshez (NavigateThroughPoses)
        self.nav_through_poses_client = ActionClient(
            self,
            NavigateThroughPoses,
            'navigate_through_poses'
        )

        # Állapotgép kiértékelése 2 Hz-cel (0.5 mp)
        self.timer = self.create_timer(0.5, self.state_machine_loop)
        self.get_logger().info('Mission_controller elindult -> Allapot: FELFEDEZES')

    def exploration_callback(self, msg: Bool):
        if msg.data and not self.exploration_done:
            self.exploration_done = True
            self.get_logger().info('Jelzes erkezett: a terkep felfedezese befejezodott!')

    def gates_callback(self, msg: PoseArray):
        if msg.header.frame_id and msg.header.frame_id != 'map':
            self.get_logger().warn(
                f'Nem map frame-ben erkezett a /gates uzenet ({msg.header.frame_id}), figyelmen kivul hagyva.'
            )
            return

        # Felfedezés közben folyamatosan eltároljuk a legfrissebb kapu-listát
        if self.state == MissionState.EXPLORATION:
            self.latest_gates_msg = msg

    def _build_directed_gate_poses(self, gate_pose: Pose, reverse_direction: bool) -> tuple:
        """
        Létrehoz egy (belépési, középső, kilépési) Pose hármast a kapu orientációja alapján,
        figyelembe véve az áthaladási irányt (előre vagy ellenkező irányból).
        """
        base_yaw = yaw_from_quaternion(gate_pose.orientation)
        travel_yaw = base_yaw + math.pi if reverse_direction else base_yaw
        q_travel = quaternion_from_yaw(travel_yaw)

        dx = self.gate_traversal_offset * math.cos(travel_yaw)
        dy = self.gate_traversal_offset * math.sin(travel_yaw)

        # Belépési pont a kapu előtt
        entry_pose = Pose()
        entry_pose.position.x = gate_pose.position.x - dx
        entry_pose.position.y = gate_pose.position.y - dy
        entry_pose.position.z = gate_pose.position.z
        entry_pose.orientation = q_travel

        # Kapu középpontja az áthaladási iránnyal
        center_pose = Pose()
        center_pose.position.x = gate_pose.position.x
        center_pose.position.y = gate_pose.position.y
        center_pose.position.z = gate_pose.position.z
        center_pose.orientation = q_travel

        # Kilépési pont a kapu mögött
        exit_pose = Pose()
        exit_pose.position.x = gate_pose.position.x + dx
        exit_pose.position.y = gate_pose.position.y + dy
        exit_pose.position.z = gate_pose.position.z
        exit_pose.orientation = q_travel

        return entry_pose, center_pose, exit_pose

    def plan_path(self) -> list:
        """
        A gate_finder PoseArray struktúrája alapján:
        - poses[0]: START kapu (red) -> fix első
        - poses[1:-1]: köztes kapuk (gray) -> legrövidebb bejárási sorrend + irányoptimalizálás
        - poses[-1]: CÉL kapu (green) -> fix utolsó
        """
        if self.latest_gates_msg is None or len(self.latest_gates_msg.poses) < 2:
            count = 0 if self.latest_gates_msg is None else len(self.latest_gates_msg.poses)
            self.get_logger().error(
                f'HIBA: Ervenytelen kapulista a /gates topic-on (kapuk szama: {count}, minimum 2 szukseges)!'
            )
            return []

        all_poses = list(self.latest_gates_msg.poses)
        start_pose = all_poses[0]
        gray_gates = all_poses[1:-1]
        end_pose = all_poses[-1]

        best_total_dist = float('inf')
        best_sequence = []

        # Csak a köztes szürke kapukat permutáljuk, a START és a CÉL fix helyen marad
        for perm in itertools.permutations(gray_gates):
            ordered_gates = (
                [(start_pose, 'START (red)')]
                + [(g, f'gray_{i + 1}') for i, g in enumerate(perm)]
                + [(end_pose, 'CEL (green)')]
            )

            # Minden kapuhoz kipróbáljuk mindkét áthaladási irányt (False = +, True = -)
            for directions in itertools.product([False, True], repeat=len(ordered_gates)):
                directed_triples = [
                    self._build_directed_gate_poses(pose, rev_dir)
                    for (pose, _), rev_dir in zip(ordered_gates, directions)
                ]

                total_dist = sum(
                    euclidean_dist(directed_triples[i][2], directed_triples[i + 1][0])
                    for i in range(len(directed_triples) - 1)
                )

                if total_dist < best_total_dist:
                    best_total_dist = total_dist
                    best_sequence = list(zip(ordered_gates, directions, directed_triples))

        waypoints = []
        now = self.get_clock().now().to_msg()

        self.get_logger().info(
            f'Optimalis utvonal megtalalva (becsult tavolsag: {best_total_dist:.2f} m):'
        )

        for (raw_pose, label), rev_dir, (entry_p, center_p, exit_p) in best_sequence:
            dir_str = 'forditott (-)' if rev_dir else 'eredeti (+)'
            self.get_logger().info(
                f'  -> Kapu [{label}] | irany: {dir_str} | '
                f'kozeppont: ({raw_pose.position.x:.2f}, {raw_pose.position.y:.2f})'
            )

            for sub_pose in (entry_p, center_p, exit_p):
                ps = PoseStamped()
                ps.header.frame_id = 'map'
                ps.header.stamp = now
                ps.pose = sub_pose
                waypoints.append(ps)

        return waypoints

    def send_navigation_goal(self, waypoints: list):
        if not self.nav_through_poses_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('A NavigateThroughPoses akcioszerver nem elerheto!')
            return

        goal_msg = NavigateThroughPoses.Goal()
        goal_msg.poses = waypoints

        self.get_logger().info(
            f'Utvonal kuldese a NAV2-nek ({len(waypoints)} utpont)...'
        )
        send_goal_future = self.nav_through_poses_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)
        self.goal_sent = True

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('A NAV2 elutasitotta az utvonaltervet!')
            self.state = MissionState.FINISHED
            return

        self.get_logger().info('NAV2 elfogadta a celpontokat, vegrehajtas folyamatban...')
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        self.get_logger().info('Minden kapun sikeresen athaladt a robot!')
        self.state = MissionState.FINISHED

    def state_machine_loop(self):
        # 1. ÁLLAPOT: FELFEDEZÉS
        if self.state == MissionState.EXPLORATION:
            if self.exploration_done:
                self.get_logger().info('Allapotvaltas: FELFEDEZES -> PALYATERVEZES')
                self.state = MissionState.PATH_PLANNING

        # 2. ÁLLAPOT: PÁLYATERVEZÉS
        elif self.state == MissionState.PATH_PLANNING:
            self.planned_waypoints = self.plan_path()
            if not self.planned_waypoints:
                self.get_logger().error('Palyatervezes sikertelen, kuldetes leallitasa.')
                self.state = MissionState.FINISHED
                return

            self.get_logger().info('Allapotvaltas: PALYATERVEZES -> PALYATELJESITES')
            self.state = MissionState.PATH_EXECUTION

        # 3. ÁLLAPOT: PÁLYATELJESÍTÉS
        elif self.state == MissionState.PATH_EXECUTION:
            if not self.goal_sent:
                self.send_navigation_goal(self.planned_waypoints)

        # 4. ÁLLAPOT: PROGRAM VÉGE
        elif self.state == MissionState.FINISHED:
            self.get_logger().info('Allapot: PROGRAM VEGE. Kuldetes lezarva.')
            self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = MissionController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()