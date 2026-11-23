#!/usr/bin/env python3
from enum import Enum
import itertools
import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_msgs.msg import Bool
from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from nav2_msgs.action import NavigateThroughPoses
from custom_topics.msg import Gate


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
        self.latest_gates = []  # [(Pose, color_code), ...]
        self.planned_waypoints = []
        self.goal_sent = False

        # Távolság a kapu középpontja előtt/mögött az irányított áthaladáshoz (méter)
        self.gate_traversal_offset = 0.35

        # Feliratkozás a felderítés befejezésére (/exploration_complete)
        self.exploration_sub = self.create_subscription(
            Bool,
            '/exploration_complete',
            self.exploration_callback,
            10
        )

        # Feliratkozás a kapuk adataira (/gates)
        self.gates_sub = self.create_subscription(
            Gate,
            '/gates',
            self.gates_callback,
            10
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

    def gates_callback(self, msg: Gate):
        # Felfedezés közben folyamatosan frissítjük a talált kapuk listáját
        if self.state == MissionState.EXPLORATION:
            gates = []
            for i, pose in enumerate(msg.poses):
                color = msg.colors[i].strip().lower() if i < len(msg.colors) else 'o'
                gates.append((pose, color))
            self.latest_gates = gates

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
        Kapuk sorba rendezése:
        1. 'g' (green) kezdő kapu
        2. 'x' (szürke) kapuk a legrövidebb úton, az áthaladási irányt figyelembe véve
        3. 'r' (red) befejező kapu
        ('o' hibás kapuk kiszűrve)
        """
        start_gates = []
        grey_gates = []
        end_gates = []

        for pose, code in self.latest_gates:
            if code == 'g':
                start_gates.append(pose)
            elif code == 'x':
                grey_gates.append(pose)
            elif code == 'r':
                end_gates.append(pose)
            elif code == 'o':
                self.get_logger().warn(
                    f'Hibas kapu ("o") figyelmen kivul hagyva: x={pose.position.x:.2f}, y={pose.position.y:.2f}'
                )
            else:
                self.get_logger().warn(f'Ismeretlen kapu kod ("{code}") figyelmen kivul hagyva.')

        if not start_gates:
            self.get_logger().error('Hianyzik a kezdo ("g") kapu!')
        if not end_gates:
            self.get_logger().error('Hianyzik a befejezo ("r") kapu!')

        start_pose = start_gates[0] if start_gates else None
        end_pose = end_gates[0] if end_gates else None

        # Minden kapuhoz két lehetséges áthaladási irány (False = alap irány, True = +180 fok)
        start_options = [False, True] if start_pose else [None]
        end_options = [False, True] if end_pose else [None]
        grey_indices = list(range(len(grey_gates)))

        best_total_dist = float('inf')
        best_sequence = []  # [(Pose, reverse_dir, label), ...]

        # Összes sorrend (permutáció) és iránykombináció kiértékelése a legrövidebb úthoz
        for s_dir in start_options:
            for e_dir in end_options:
                for perm in itertools.permutations(grey_indices):
                    for g_dirs in itertools.product([False, True], repeat=len(perm)):
                        seq = []
                        if start_pose is not None:
                            seq.append((start_pose, s_dir, 'g (START)'))
                        for idx, d in zip(perm, g_dirs):
                            seq.append((grey_gates[idx], d, f'x_{idx + 1}'))
                        if end_pose is not None:
                            seq.append((end_pose, e_dir, 'r (CEL)'))

                        if not seq:
                            continue

                        # Teljes útvonalhossz számítása (kilépési pont -> következő belépési pont)
                        total_dist = 0.0
                        directed_triples = [
                            self._build_directed_gate_poses(p, d) for p, d, _ in seq
                        ]

                        for i in range(len(directed_triples) - 1):
                            exit_curr = directed_triples[i][2]
                            entry_next = directed_triples[i + 1][0]
                            total_dist += euclidean_dist(exit_curr, entry_next)

                        if total_dist < best_total_dist:
                            best_total_dist = total_dist
                            best_sequence = list(zip(seq, directed_triples))

        # Végső PoseStamped lista összeállítása a Nav2 NavigateThroughPoses számára
        waypoints = []
        now = self.get_clock().now().to_msg()

        self.get_logger().info(
            f'Optimalis utvonal megtalalva (becsult tavolsag: {best_total_dist:.2f} m):'
        )

        for (raw_pose, rev_dir, label), (entry_p, center_p, exit_p) in best_sequence:
            dir_str = 'forditott (-)' if rev_dir else 'eredeti (+)'
            self.get_logger().info(
                f'  -> Kapu [{label}] | irany: {dir_str} | '
                f'kozeppont: ({raw_pose.position.x:.2f}, {raw_pose.position.y:.2f})'
            )

            # Belépési, középső és kilépési pontok hozzáadása a garantált irányhelyes áthaladáshoz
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
            if not self.latest_gates:
                self.get_logger().warn('Nem talalhato kapu a /gates topic-on, kuldetes lezarasa.')
                self.state = MissionState.FINISHED
                return

            self.planned_waypoints = self.plan_path()
            if not self.planned_waypoints:
                self.get_logger().error('Nem sikerult ervenyes utvonalat tervezni, kuldetes lezarasa.')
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
            self.get_logger().info('Allapot: PROGRAM VEGE. Kuldetes sikeresen lezarva.')
            self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = MissionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()